//! Flies planned far-field transfers in nyx and checks where the deputy ends up.
//!
//! nyx shares no code with the in-tree J2 integrator used to aim the transfer.

use std::sync::Arc;

use anise::constants::frames::{EARTH_J2000, IAU_EARTH_FRAME};
use anise::prelude::{Almanac, Frame};
use nyx_space::dynamics::Harmonics;
use nyx_space::io::gravity::HarmonicsMem;
use nyx_space::md::prelude::{OrbitalDynamics, SpacecraftDynamics};

use rpo_core::elements::eci_ric_dcm::eci_to_ric_relative;
use rpo_core::mission::config::ProximityConfig;
use rpo_core::mission::types::PerchGeometry;
use rpo_core::pipeline::{compute_transfer, TransferComputationInput, TransferResult};
use rpo_core::propagation::lambert::{LambertConfig, TransferDirection};
use rpo_core::test_helpers::{far_field_chief, far_field_deputy};
use rpo_core::types::{SpacecraftConfig, StateVector};
use rpo_nyx::nyx_bridge::{build_full_physics_dynamics, load_full_almanac, nyx_propagate_segment};

/// Largest arrival miss when nyx applies J2 about the same axis as the planner,
/// the J2000 pole (km). Both then solve the same problem, so 1 m covers only the
/// two integrators and the rounding of the gravity constants.
const SAME_POLE_MISS_TOL_KM: f64 = 1e-3;

/// Largest arrival miss when nyx applies J2 about the real pole of date (km).
/// Precession puts it about 0.13 deg from the J2000 pole in 2024, which moves a
/// kilometers-sized J2 effect by 20 to 260 m over these transfers, growing with
/// time of flight.
const POLE_OF_DATE_MISS_TOL_KM: f64 = 0.5;

/// Largest along-track drift per orbit of a deputy holding at the 5 km perch
/// (km). Placed on osculating instead of mean elements it drifts 20 to 80 m,
/// depending on where in the orbit it arrives.
const HOLD_DRIFT_TOL_KM: f64 = 0.002;
/// Orbits flown at the perch.
const HOLD_ORBITS: u32 = 3;

fn sample_input(tof_s: f64, direction: TransferDirection, revolutions: u8) -> TransferComputationInput {
    TransferComputationInput {
        chief: far_field_chief(),
        deputy: far_field_deputy(),
        perch: PerchGeometry::VBar { along_track_km: 5.0 },
        proximity: ProximityConfig::default(),
        lambert_tof_s: tof_s,
        lambert_config: LambertConfig { direction, revolutions },
    }
}

/// Two-body gravity plus J2, symmetric about the `+Z` axis of `frame`.
fn j2_dynamics(almanac: &Arc<Almanac>, frame: Frame) -> SpacecraftDynamics {
    let earth = almanac.frame_info(frame).expect("Earth frame");
    SpacecraftDynamics::new(OrbitalDynamics::new(vec![Harmonics::from_stor(
        earth,
        HarmonicsMem::j2_jgm3(),
    )]))
}

fn fly(state: &StateVector, tof_s: f64, dynamics: &SpacecraftDynamics, almanac: &Arc<Almanac>) -> StateVector {
    nyx_propagate_segment(state, tof_s, 0, &SpacecraftConfig::SERVICER_500KG, dynamics.clone(), almanac)
        .expect("nyx propagation")
        .last()
        .expect("final state")
        .state
}

/// Distance between the planned and flown arrival positions relative to the chief (km).
fn arrival_miss_km(
    input: &TransferComputationInput,
    result: &TransferResult,
    dynamics: &SpacecraftDynamics,
    almanac: &Arc<Almanac>,
) -> f64 {
    let transfer = result.plan.transfer.as_ref().expect("far-field transfer");
    let chief = fly(&input.chief, transfer.tof_s, dynamics, almanac);
    let deputy = fly(&transfer.departure_state, transfer.tof_s, dynamics, almanac);
    let flown = eci_to_ric_relative(&chief, &deputy).expect("flown RIC").position_ric_km;
    let planned = eci_to_ric_relative(&result.perch_chief, &result.perch_deputy)
        .expect("planned RIC")
        .position_ric_km;
    (flown - planned).norm()
}

#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn transfer_reaches_perch_under_nyx_j2() {
    let almanac = load_full_almanac().expect("almanac");
    let models = [
        ("J2000 pole", j2_dynamics(&almanac, EARTH_J2000), SAME_POLE_MISS_TOL_KM),
        ("pole of date", j2_dynamics(&almanac, IAU_EARTH_FRAME), POLE_OF_DATE_MISS_TOL_KM),
    ];
    for (tof_s, direction, revolutions) in [
        (1800.0, TransferDirection::Auto, 0),
        (3600.0, TransferDirection::Auto, 0),
        (5400.0, TransferDirection::Auto, 0),
        (3600.0, TransferDirection::ShortWay, 0),
        (3600.0, TransferDirection::LongWay, 0),
        (10_000.0, TransferDirection::LongWay, 1),
    ] {
        let input = sample_input(tof_s, direction, revolutions);
        let result = compute_transfer(&input).expect("transfer");
        for (pole, dynamics, tol_km) in &models {
            let miss_km = arrival_miss_km(&input, &result, dynamics, &almanac);
            eprintln!("{tof_s} s, {direction}, {revolutions} rev, {pole}: {miss_km:.6} km");
            assert!(miss_km < *tol_km, "{tof_s} s, {direction}, {pole}: {miss_km} km");
        }
    }
}

/// The arrival state must be a hold: once the arrival burn is done, the deputy
/// keeps its distance without further burns.
#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn deputy_holds_at_the_perch() {
    let almanac = load_full_almanac().expect("almanac");
    let models = [
        ("J2, pole of date", j2_dynamics(&almanac, IAU_EARTH_FRAME)),
        ("full physics", build_full_physics_dynamics(&almanac).expect("dynamics")),
    ];
    for tof_s in [1800.0, 2700.0, 3600.0, 4500.0, 5400.0] {
        let result = compute_transfer(&sample_input(tof_s, TransferDirection::Auto, 0))
            .expect("transfer");
        let period_s = result.plan.chief_at_arrival.period().expect("period");
        for (model, dynamics) in &models {
            let in_track_km = |chief: &StateVector, deputy: &StateVector| {
                eci_to_ric_relative(chief, deputy).expect("RIC").position_ric_km.y
            };
            let fly = |state| fly(state, f64::from(HOLD_ORBITS) * period_s, dynamics, &almanac);
            let (chief, deputy) = (&result.perch_chief, &result.perch_deputy);
            let moved_km = in_track_km(&fly(chief), &fly(deputy)) - in_track_km(chief, deputy);
            let drift_km = moved_km / f64::from(HOLD_ORBITS);
            eprintln!("{tof_s} s, {model}: {:.2} m per orbit", drift_km * 1e3);
            assert!(drift_km.abs() < HOLD_DRIFT_TOL_KM, "{tof_s} s, {model}: {drift_km} km");
        }
    }
}
