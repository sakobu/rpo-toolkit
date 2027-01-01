//! Mission-level eclipse data across waypoint legs.
//!
//! Finds the shadow intervals of both spacecraft on the continuous planned path
//! of the whole mission, and the illumination at each trajectory point.

use crate::elements::eclipse::{
    build_celestial_snapshot, compute_eclipse_state, find_eclipse_intervals, sun_position_eci_km,
};
use crate::elements::{mean_to_state, ric_to_eci_position, ric_to_eci_state};
use crate::mission::types::ManeuverLeg;
use crate::propagation::propagator::{PropagatedState, PropagationModel};
use crate::types::{EclipseSummary, LegEclipseData, MissionEclipseData, StateVector};

use super::errors::MissionEclipseError;
use super::query::get_state_on_legs;

/// Compute eclipse data of both spacecraft over a whole mission.
///
/// Entry and exit times are searched on the closed-form propagation model, not
/// read at trajectory points, so they depend neither on the sampling of the
/// trajectories nor on where the path is split into legs. The data per leg is
/// evaluated at the trajectory points, for display.
///
/// # Arguments
/// * `legs`: consecutive legs of a mission
/// * `propagator`: propagation model (must match the one used to plan)
///
/// # Invariants
/// - Legs are contiguous in time and position, as `plan_waypoint_mission`
///   makes them.
///
/// # Errors
/// - [`MissionEclipseError::NoLegs`] if `legs` is empty.
/// - [`MissionEclipseError::Propagation`] if the plan cannot be evaluated.
/// - [`MissionEclipseError::Geometry`] (wrapping `Conversion` or `Dcm`) if a
///   conversion to ECI fails, as for an unbound chief orbit.
pub fn compute_mission_eclipse(
    legs: &[ManeuverLeg],
    propagator: &PropagationModel,
) -> Result<MissionEclipseData, MissionEclipseError> {
    let first = legs.first().ok_or(MissionEclipseError::NoLegs)?;
    let duration_s = legs.iter().map(|leg| leg.tof_s).sum();
    let eclipses_of = |spacecraft: fn(&PropagatedState) -> Result<StateVector, MissionEclipseError>|
     -> Result<EclipseSummary, MissionEclipseError> {
        find_eclipse_intervals(
            first.departure_maneuver.epoch,
            duration_s,
            |elapsed_s| {
                let state = get_state_on_legs(legs, elapsed_s, propagator)?
                    .ok_or(MissionEclipseError::NoLegs)?;
                spacecraft(&state)
            },
            |epoch| Ok(sun_position_eci_km(epoch)),
        )
    };
    Ok(MissionEclipseData {
        summary: eclipses_of(chief_eci)?,
        deputy_summary: eclipses_of(deputy_eci)?,
        legs: legs.iter().map(leg_eclipse).collect::<Result<_, _>>()?,
    })
}

/// Chief ECI state.
fn chief_eci(state: &PropagatedState) -> Result<StateVector, MissionEclipseError> {
    Ok(mean_to_state(&state.chief_mean, state.epoch)?)
}

/// Deputy ECI state.
fn deputy_eci(state: &PropagatedState) -> Result<StateVector, MissionEclipseError> {
    Ok(ric_to_eci_state(&chief_eci(state)?, &state.ric)?)
}

/// Illumination of both spacecraft at the trajectory points of one leg.
fn leg_eclipse(leg: &ManeuverLeg) -> Result<LegEclipseData, MissionEclipseError> {
    let mut chief_celestial = Vec::with_capacity(leg.trajectory.len());
    let mut deputy_eclipse = Vec::with_capacity(leg.trajectory.len());
    for state in &leg.trajectory {
        let chief = chief_eci(state)?;
        let snapshot = build_celestial_snapshot(state.epoch, &chief.position_eci_km);
        let sun_eci_km =
            chief.position_eci_km + snapshot.sun_direction_eci * snapshot.sun_distance_km;
        let deputy_eci_km = ric_to_eci_position(&chief, &state.ric.position_ric_km)?;
        deputy_eclipse.push(compute_eclipse_state(&deputy_eci_km, &sun_eci_km));
        chief_celestial.push(snapshot);
    }
    Ok(LegEclipseData { chief_celestial, deputy_eclipse })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::EclipseState;

    /// Tolerance for f64 duration roundtrip through `hifitime::Epoch` subtraction.
    /// Epoch arithmetic is nanosecond-precise; f64 representation introduces ~1e-14.
    const DURATION_ROUNDTRIP_TOL: f64 = 1e-12;

    #[test]
    fn mission_without_legs_is_an_error() {
        let result = compute_mission_eclipse(&[], &PropagationModel::J2Stm);
        assert!(matches!(result, Err(MissionEclipseError::NoLegs)), "got {result:?}");
    }

    /// Entry and exit match a dense scan of the plan for both spacecraft, and
    /// the deputy, 5 km ahead at most, is not simply given the chief's times.
    #[test]
    fn intervals_match_dense_scan_of_the_plan() {
        let leg = make_test_leg();
        let model = PropagationModel::J2Stm;
        let data = compute_mission_eclipse(std::slice::from_ref(&leg), &model).unwrap();
        for (summary, spacecraft) in [
            (&data.summary, chief_eci as fn(&PropagatedState) -> _),
            (&data.deputy_summary, deputy_eci),
        ] {
            assert!(!summary.intervals.is_empty());
            for k in 0..=5_000 {
                let t = leg.tof_s * f64::from(k) / 5_000.0;
                let state = get_state_on_legs(std::slice::from_ref(&leg), t, &model)
                    .unwrap()
                    .unwrap();
                let position = spacecraft(&state).unwrap().position_eci_km;
                let sampled = compute_eclipse_state(&position, &sun_position_eci_km(state.epoch));
                let in_shadow = summary
                    .intervals
                    .iter()
                    .any(|i| i.start <= state.epoch && state.epoch <= i.end);
                assert_eq!(in_shadow, sampled != EclipseState::Sunlit, "t = {t} s");
            }
        }
        assert!(
            (data.summary.total_shadow_duration_s - data.deputy_summary.total_shadow_duration_s)
                .abs()
                > 1.0e-3
        );
    }

    /// A degenerate `chief_mean` in a trajectory point surfaces as
    /// `MissionEclipseError::Geometry` wrapping an `EclipseGeometryError::Conversion`.
    #[test]
    fn degenerate_chief_mean_returns_geometry_error() {
        use crate::elements::eclipse::EclipseGeometryError;
        use crate::elements::keplerian_conversions::ConversionError;
        use crate::propagation::propagator::PropagatedState;
        use crate::types::{MeanElements, QuasiNonsingularROE, RICState};
        use nalgebra::Vector3;

        let bad_chief = MeanElements {
            a_km: -1.0, // invalid SMA → KeplerError::InvalidSemiMajorAxis
            e: 0.0,
            i_rad: 0.0,
            raan_rad: 0.0,
            aop_rad: 0.0,
            mean_anomaly_rad: 0.0,
        };

        let mut leg = test_leg_stub();
        leg.trajectory = vec![PropagatedState {
            epoch: test_epoch(),
            roe: QuasiNonsingularROE::default(),
            chief_mean: bad_chief,
            ric: RICState {
                position_ric_km: Vector3::zeros(),
                velocity_ric_km_s: Vector3::zeros(),
            },
            elapsed_s: 0.0,
        }];

        let result = compute_mission_eclipse(std::slice::from_ref(&leg), &PropagationModel::J2Stm);
        assert!(
            matches!(
                result,
                Err(MissionEclipseError::Geometry(
                    EclipseGeometryError::Conversion(ConversionError::KeplerFailure(_))
                ))
            ),
            "degenerate chief SMA should surface as Geometry(Conversion(KeplerFailure)), got {result:?}"
        );

        // Lock the flattened Display output — no redundant type-name prefixes.
        let err = result.err().unwrap();
        let msg = err.to_string();
        assert!(
            !msg.contains("MissionEclipseError:"),
            "Display output should not carry the outer type name, got {msg:?}"
        );
        assert!(
            !msg.contains("EclipseGeometryError:"),
            "Display output should not carry the middle type name, got {msg:?}"
        );
    }

    /// Eclipse data for a single non-empty leg has correct structure.
    #[test]
    fn single_leg_eclipse_structure() {
        let legs = vec![make_test_leg()];

        let result = compute_mission_eclipse(&legs, &PropagationModel::J2Stm).expect("should succeed");

        assert_eq!(result.legs.len(), 1, "should have 1 leg of eclipse data");
        assert_eq!(
            result.legs[0].chief_celestial.len(),
            legs[0].trajectory.len(),
            "celestial snapshot count should match trajectory length"
        );
        assert_eq!(
            result.legs[0].deputy_eclipse.len(),
            legs[0].trajectory.len(),
            "deputy eclipse count should match trajectory length"
        );
    }

    /// Aggregate metrics are self-consistent.
    #[test]
    fn aggregate_metrics_consistency() {
        let legs = vec![make_test_leg()];

        let result = compute_mission_eclipse(&legs, &PropagationModel::J2Stm).expect("should succeed");

        // total_shadow_duration_s should equal sum of interval durations
        let sum: f64 = result.summary.intervals.iter().map(|i| i.duration_s).sum();
        assert!(
            (result.summary.total_shadow_duration_s - sum).abs() < DURATION_ROUNDTRIP_TOL,
            "total_shadow_duration_s should equal sum of interval durations"
        );

        // max_shadow_duration_s should equal the longest interval
        let max = result.summary.intervals.iter()
            .map(|i| i.duration_s)
            .fold(0.0_f64, f64::max);
        assert!(
            (result.summary.max_shadow_duration_s - max).abs() < DURATION_ROUNDTRIP_TOL,
            "max_shadow_duration_s should equal longest interval"
        );

        // time_in_shadow_fraction should be in [0, 1]
        assert!(
            (0.0..=1.0).contains(&result.summary.time_in_shadow_fraction),
            "time_in_shadow_fraction should be in [0, 1], got {}",
            result.summary.time_in_shadow_fraction,
        );
    }

    // ===================================================================
    // Test helpers
    // ===================================================================

    use crate::mission::config::MissionConfig;
    use crate::mission::waypoints::plan_waypoint_mission;
    use crate::mission::types::Waypoint;
    use crate::propagation::propagator::PropagationModel;
    use crate::test_helpers::{iss_like_elements, test_epoch};
    use crate::types::{DepartureState, QuasiNonsingularROE};
    use nalgebra::Vector3;

    /// Stub `ManeuverLeg` with empty trajectory for error-path tests.
    fn test_leg_stub() -> ManeuverLeg {
        let epoch = test_epoch();
        ManeuverLeg {
            departure_maneuver: crate::mission::types::Maneuver {
                dv_ric_km_s: Vector3::zeros(),
                epoch,
            },
            arrival_maneuver: crate::mission::types::Maneuver {
                dv_ric_km_s: Vector3::zeros(),
                epoch,
            },
            tof_s: 0.0,
            total_dv_km_s: 0.0,
            pre_departure_roe: QuasiNonsingularROE::default(),
            post_departure_roe: QuasiNonsingularROE::default(),
            departure_chief_mean: iss_like_elements(),
            pre_arrival_roe: QuasiNonsingularROE::default(),
            post_arrival_roe: QuasiNonsingularROE::default(),
            arrival_chief_mean: iss_like_elements(),
            trajectory: Vec::new(),
            from_position_ric_km: Vector3::zeros(),
            to_position_ric_km: Vector3::zeros(),
            target_velocity_ric_km_s: Vector3::zeros(),
            iterations: 0,
            position_error_km: 0.0,
            cola: None,
        }
    }

    /// Build a real single-leg mission via `plan_waypoint_mission` and return its leg.
    fn make_test_leg() -> ManeuverLeg {
        let departure = DepartureState {
            roe: QuasiNonsingularROE::default(),
            chief: iss_like_elements(),
            epoch: test_epoch(),
        };
        let propagator = PropagationModel::J2Stm;
        let config = MissionConfig::default();
        let period = std::f64::consts::TAU / departure.chief.mean_motion().unwrap();

        let waypoints = vec![Waypoint {
            position_ric_km: Vector3::new(0.0, 5.0, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(period),
            cola: None,
        }];

        let mission = plan_waypoint_mission(&departure, &waypoints, &config, &propagator)
            .expect("test mission should succeed");

        mission.legs.into_iter().next().unwrap()
    }
}
