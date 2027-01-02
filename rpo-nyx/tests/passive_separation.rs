//! Formations designed by `rpo-core`, flown without burns in full physics.
//!
//! The design promises a distance from the flight path of the chief. This is
//! measured here as the distance to the orbit of the chief where the deputy is
//! abreast of it, so neither the curvature of the orbit nor its eccentricity
//! enters, however far ahead or behind the deputy is.

use std::sync::atomic::AtomicBool;
use std::sync::Arc;

use anise::prelude::Almanac;
use nalgebra::Vector3;

use rpo_core::constants::SECONDS_PER_DAY;
use rpo_core::elements::eci_ric_dcm::eci_to_ric_relative;
use rpo_core::elements::keplerian_conversions::{keplerian_to_state, state_to_keplerian};
use rpo_core::elements::mean_osculating::mean_to_state;
use rpo_core::elements::roe::deputy_from_roe;
use rpo_core::mission::formation::perch::design_passively_safe_perch;
use rpo_core::mission::formation::waypoint::design_passively_safe_arrival;
use rpo_core::mission::formation::{EiAlignment, SafetyRequirements, DEFAULT_COAST_S};
use rpo_core::mission::types::PerchGeometry;
use rpo_core::propagation::propagator::PropagationModel;
use rpo_core::test_helpers::test_epoch;
use rpo_core::types::{MeanElements, SpacecraftConfig, StateVector};
use rpo_nyx::nyx_bridge::{
    build_full_physics_dynamics, extract_drag_rates, load_full_almanac, nyx_propagate_segment,
};

/// Separation that the formations are designed for (km).
const REQUIRED_KM: f64 = 0.2;

/// What the analytic model may miss in a day (km). Density that rises with the
/// decay and higher harmonics of the gravity field are not in it.
const MODEL_TOL_KM: f64 = 0.002;

/// Samples of the day flown. Every two minutes, 45 per orbit.
const SAMPLES: u32 = 720;

fn chief_at_altitude(altitude_km: f64) -> MeanElements {
    MeanElements {
        a_km: 6378.137 + altitude_km,
        e: 0.001,
        i_rad: 51.6_f64.to_radians(),
        raan_rad: 0.5,
        aop_rad: 0.3,
        mean_anomaly_rad: 0.2,
    }
}

/// Distance between the deputy and the flight path of the chief (km).
fn distance_from_path_km(chief: &StateVector, deputy: &StateVector) -> f64 {
    /// The distance along the path shrinks by orders of magnitude in each pass.
    const PASSES: usize = 4;
    let orbit = state_to_keplerian(chief).unwrap();
    let mean_motion = orbit.mean_motion().unwrap();
    let speed_km_s = chief.velocity_eci_km_s.norm();
    let mut lead_s = 0.0;
    let mut offset = Vector3::zeros();
    for _ in 0..PASSES {
        let mut abreast = orbit;
        abreast.mean_anomaly_rad += mean_motion * lead_s;
        let chief_abreast = keplerian_to_state(&abreast, chief.epoch).unwrap();
        offset = eci_to_ric_relative(&chief_abreast, deputy).unwrap().position_ric_km;
        lead_s += offset.y / speed_km_s;
    }
    offset.x.hypot(offset.z)
}

/// A day of full physics without burns.
fn fly(elements: &MeanElements, config: &SpacecraftConfig, almanac: &Arc<Almanac>) -> Vec<StateVector> {
    let start = mean_to_state(elements, test_epoch()).unwrap();
    let dynamics = build_full_physics_dynamics(almanac).unwrap();
    nyx_propagate_segment(&start, SECONDS_PER_DAY, SAMPLES, config, dynamics, almanac)
        .unwrap()
        .into_iter()
        .map(|sample| sample.state)
        .collect()
}

/// Smallest distance from the flight path over the day (km).
fn separation_km(chief: &[StateVector], deputy: &[StateVector]) -> f64 {
    chief
        .iter()
        .zip(deputy)
        .map(|(c, d)| distance_from_path_km(c, d))
        .fold(f64::INFINITY, f64::min)
}

/// A 6U cubesat next to a 500 kg servicer keeps the separation for a day, at the
/// perch and after passing the waypoint. The same perch designed without drag
/// loses more than `j2_loss_km` of it.
fn check_designs(altitude_km: f64, waypoint_ric_km: [f64; 3], j2_loss_km: f64) {
    let servicer = SpacecraftConfig::SERVICER_500KG;
    let cubesat = SpacecraftConfig::CUBESAT_6U;
    let almanac = load_full_almanac().unwrap();
    let chief = chief_at_altitude(altitude_km);
    let state = mean_to_state(&chief, test_epoch()).unwrap();
    let drag =
        extract_drag_rates(&state, &servicer, &cubesat, &almanac, &AtomicBool::new(false)).unwrap();
    let with_drag = PropagationModel::J2DragStm { drag };
    let requirements = SafetyRequirements {
        min_separation_km: REQUIRED_KM,
        coast_s: DEFAULT_COAST_S,
        alignment: EiAlignment::Parallel,
    };
    let perch = |model| {
        let geometry = PerchGeometry::VBar { along_track_km: 5.0 };
        design_passively_safe_perch(&geometry, &chief, &requirements, model).unwrap().roe
    };
    let position = Vector3::from(waypoint_ric_km);
    let arrival = design_passively_safe_arrival(&position, None, &chief, &requirements, &with_drag).unwrap().roe;
    let designs = [perch(&with_drag), arrival, perch(&PropagationModel::J2Stm)];

    let [held_at_perch, held_at_waypoint, without_drag] = std::thread::scope(|scope| {
        let deputies = designs.map(|roe| {
            let deputy = deputy_from_roe(&chief, &roe).unwrap();
            let almanac = &almanac;
            scope.spawn(move || fly(&deputy, &cubesat, almanac))
        });
        let chief_flight = fly(&chief, &servicer, &almanac);
        deputies.map(|flight| separation_km(&chief_flight, &flight.join().unwrap()))
    });
    println!("{altitude_km} km: {held_at_perch} {held_at_waypoint}, without drag {without_drag}");
    assert!(held_at_perch > REQUIRED_KM - MODEL_TOL_KM, "perch falls to {held_at_perch} km");
    assert!(held_at_waypoint > REQUIRED_KM - MODEL_TOL_KM, "waypoint: {held_at_waypoint} km");
    assert!(without_drag < REQUIRED_KM - j2_loss_km, "without drag: {without_drag} km");
}

#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn designs_hold_for_a_day_at_400_km() {
    check_designs(400.0, [-0.2, 3.0, 0.15], 0.05);
}

/// The deputy falls by 400 m relative to the chief, twice the separation.
#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn designs_hold_for_a_day_at_300_km() {
    check_designs(300.0, [-0.35, 3.0, 0.3], 0.15);
}
