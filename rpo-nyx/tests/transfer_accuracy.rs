//! Flies planned far-field transfers in nyx and checks where the deputy ends up.
//!
//! nyx shares no code with the in-tree J2 integrator used to aim the transfer.

use std::sync::Arc;

use anise::constants::frames::IAU_EARTH_FRAME;
use anise::prelude::Almanac;
use nyx_space::md::prelude::{OrbitalDynamics, SpacecraftDynamics};

use rpo_core::elements::eci_ric_dcm::eci_to_ric_relative;
use rpo_core::elements::mean_osculating::mean_to_state;
use rpo_core::elements::roe::deputy_from_roe;
use rpo_core::mission::config::{ProximityConfig, ROE_THRESHOLD_DEFAULT};
use rpo_core::mission::types::PerchGeometry;
use rpo_core::pipeline::{compute_transfer, TransferComputationInput, TransferResult};
use rpo_core::propagation::lambert::{LambertConfig, TransferDirection};
use rpo_core::test_helpers::{far_field_chief, far_field_deputy};
use rpo_core::types::{MeanElements, QuasiNonsingularROE, SpacecraftConfig, StateVector};
use rpo_nyx::nyx_bridge::{build_full_physics_dynamics, j2_gravity, nyx_propagate_segment, shared_almanac_for_tests};

/// Largest arrival miss under two-body gravity plus J2 (km). nyx and the planner
/// then solve the same problem, each with its own model of where Earth's axis
/// points. The two differ by 0.3 arcsec. With J2 about the J2000 axis instead,
/// the planner misses by 20 to 260 m.
const J2_MISS_TOL_KM: f64 = 1e-3;

/// Largest along-track drift per orbit of a deputy holding at the 5 km perch
/// (km). Placed on osculating instead of mean elements it drifts 20 to 80 m,
/// depending on where in the orbit it arrives.
const HOLD_DRIFT_TOL_KM: f64 = 0.002;
/// The same at the proximity limit, 34 km ahead (km). First-order mean elements
/// leave up to 1 m. J2 about the J2000 axis instead drifts up to 3.3 m.
const LIMIT_HOLD_DRIFT_TOL_KM: f64 = 0.0015;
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

/// Two-body gravity plus J2 about Earth's axis of date.
fn j2_dynamics(almanac: &Arc<Almanac>) -> SpacecraftDynamics {
    let earth = almanac.frame_info(IAU_EARTH_FRAME).expect("Earth frame");
    SpacecraftDynamics::new(OrbitalDynamics::new(vec![j2_gravity(earth)]))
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
    let almanac = shared_almanac_for_tests();
    let dynamics = j2_dynamics(&almanac);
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
        let miss_km = arrival_miss_km(&input, &result, &dynamics, &almanac);
        eprintln!("{tof_s} s, {direction}, {revolutions} rev: {miss_km:.6} km");
        assert!(miss_km < J2_MISS_TOL_KM, "{tof_s} s, {direction}: {miss_km} km");
    }
}

/// The arrival state must be a hold: once the arrival burn is done, the deputy
/// keeps its distance without further burns.
#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn deputy_holds_at_the_perch() {
    let almanac = shared_almanac_for_tests();
    let models = [
        ("J2", j2_dynamics(&almanac)),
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

/// Two identical spacecraft on one mean orbit, as far apart along it as the
/// proximity limit, keep their distance. The orbits are the ones on which a
/// wrong direction of Earth's axis shows most.
#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn deputy_holds_at_the_proximity_limit() {
    let almanac = shared_almanac_for_tests();
    let dynamics = build_full_physics_dynamics(&almanac).expect("dynamics");
    let epoch = far_field_chief().epoch;
    let hold = QuasiNonsingularROE { dlambda: ROE_THRESHOLD_DEFAULT, ..Default::default() };
    for (i_deg, raan_deg, mean_anomaly_rad) in
        [(51.6_f64, 90.0_f64, 0.2), (97.0, 180.0, 0.2), (97.0, 180.0, 1.8)]
    {
        let chief = MeanElements {
            a_km: 6778.0,
            e: 0.001,
            i_rad: i_deg.to_radians(),
            raan_rad: raan_deg.to_radians(),
            aop_rad: 0.3,
            mean_anomaly_rad,
        };
        let period_s = chief.period().expect("period");
        let deputy = deputy_from_roe(&chief, &hold).expect("deputy");
        let start = [chief, deputy].map(|mean| mean_to_state(&mean, epoch).expect("state"));
        let end = start.map(|s| fly(&s, f64::from(HOLD_ORBITS) * period_s, &dynamics, &almanac));
        let in_track_km = |[c, d]: &[StateVector; 2]| {
            eci_to_ric_relative(c, d).expect("RIC").position_ric_km.y
        };
        let drift_km = (in_track_km(&end) - in_track_km(&start)) / f64::from(HOLD_ORBITS);
        eprintln!("i {i_deg}, node {raan_deg}, M {mean_anomaly_rad}: {:.2} m per orbit", drift_km * 1e3);
        assert!(drift_km.abs() < LIMIT_HOLD_DRIFT_TOL_KM, "i {i_deg}, M {mean_anomaly_rad}: {drift_km} km");
    }
}
