//! COLA assessment: which legs pass too close, and which burns would change that.
//!
//! [`assess_cola`] runs [`apply_cola`] on every leg of a plan and reports the
//! result without changing the plan, so a suggestion is exactly what the plan
//! flies once it is accepted. To accept one, set
//! [`Waypoint::cola`](crate::mission::types::Waypoint::cola) on the waypoint of
//! its leg and plan again.
//!
//! A COLA returns to its leg's waypoint on time, so it does not touch the legs
//! after it, and each leg can be looked at by itself.
//!
//! # References
//! - D'Amico, "Formation Flying" section 4.3.4 (AFC mode logic)
//! - D'Amico Eqs. 2.38-2.56 (inverse GVE, see [`crate::mission::avoidance`])

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::mission::avoidance::{apply_cola, AvoidanceError, ColaConfig};
use crate::mission::config::TargetingConfig;
use crate::mission::types::{LegCola, WaypointMission};
use crate::propagation::propagator::PropagationModel;

/// A COLA that would keep a leg outside the target distance.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ColaSuggestion {
    /// Index of the leg, which is also that of its waypoint.
    pub leg_index: usize,
    /// The burns and what they achieve.
    pub cola: LegCola,
}

/// A leg that passes too close and that no COLA was found for.
///
/// Uses a string error message rather than the full `AvoidanceError` enum,
/// since the error chain (`PropagationError`, `ConversionError`)
/// does not derive `Serialize`/`Deserialize`.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SkippedLeg {
    /// Index of the leg with the unaddressed POCA violation. The first leg can
    /// appear twice, once for its start and once for a later pass.
    pub leg_index: usize,
    /// Human-readable description of why COLA failed for this leg.
    pub error_message: String,
}

/// Result of COLA assessment. Both lists are empty if every leg stays clear.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ColaAssessment {
    /// One COLA for each leg that passes too close, where there is one.
    pub suggestions: Vec<ColaSuggestion>,
    /// Legs that pass too close with no COLA found.
    pub skipped: Vec<SkippedLeg>,
}

/// Assess a planned mission for legs that pass too close, and suggest a COLA for
/// each.
///
/// A leg that ends too close is treated like any other pass. A point between two
/// legs belongs to the earlier one, because only a burn before it can change it.
/// A mission that starts too close is reported as skipped.
///
/// Legs with a COLA that reaches the target distance are clear and get no
/// suggestion. One that was solved for a smaller target is suggested anew.
///
/// # Arguments
/// * `mission`: planned mission
/// * `config`: COLA target distance and delta-v budget
/// * `targeting`: solver settings the mission was planned with
/// * `propagator`: model the mission was planned with
#[must_use]
pub fn assess_cola(
    mission: &WaypointMission,
    config: &ColaConfig,
    targeting: &TargetingConfig,
    propagator: &PropagationModel,
) -> ColaAssessment {
    let mut assessment = ColaAssessment::default();

    // Nothing comes before the start of the mission that could change it.
    let start_km = mission.legs.first().map(|leg| leg.from_position_ric_km.norm());
    if let Some(distance_km) = start_km.filter(|&km| config.is_too_close(km)) {
        assessment.skipped.push(SkippedLeg {
            leg_index: 0,
            error_message: AvoidanceError::StartsTooClose { distance_km }.to_string(),
        });
    }

    for (leg_index, leg) in mission.legs.iter().enumerate() {
        if leg.cola.is_some_and(|cola| !config.is_too_close(cola.poca_km)) {
            continue;
        }
        let next_dv = mission.legs.get(leg_index + 1).map_or_else(Vector3::zeros, |next| {
            next.departure_maneuver.dv_ric_km_s
        });
        match apply_cola(leg, leg_index, &next_dv, config, targeting, propagator) {
            Ok(with_cola) => assessment
                .suggestions
                .extend(with_cola.cola.map(|cola| ColaSuggestion { leg_index, cola })),
            Err(error) => assessment
                .skipped
                .push(SkippedLeg { leg_index, error_message: error.to_string() }),
        }
    }
    assessment
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::config::MissionConfig;
    use crate::mission::types::Waypoint;
    use crate::mission::waypoints::plan_waypoint_mission;
    use crate::test_helpers::{iss_like_elements, test_epoch};
    use crate::types::{DepartureState, QuasiNonsingularROE};

    const MODEL: PropagationModel = PropagationModel::J2Stm;

    /// Burns solved twice from the same leg, in different calls (km/s).
    const SAME_BURN_TOL_KM_S: f64 = 1e-12;

    /// A deputy 1 km behind the chief that visits points on the flight path.
    fn mission(stops_km: &[f64], cola: &[Option<ColaConfig>]) -> WaypointMission {
        let chief = iss_like_elements();
        let departure = DepartureState {
            roe: QuasiNonsingularROE { dlambda: -1.0 / chief.a_km, ..Default::default() },
            chief,
            epoch: test_epoch(),
        };
        let tof_s = 0.8 * chief.period().unwrap();
        let waypoints: Vec<_> = stops_km
            .iter()
            .enumerate()
            .map(|(i, &in_track_km)| Waypoint {
                position_ric_km: Vector3::new(0.0, in_track_km, 0.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof_s),
                cola: cola.get(i).copied().flatten(),
            })
            .collect();
        plan_waypoint_mission(&departure, &waypoints, &MissionConfig::default(), &MODEL).unwrap()
    }

    fn assess(mission: &WaypointMission, config: &ColaConfig) -> ColaAssessment {
        assess_cola(mission, config, &TargetingConfig::default(), &MODEL)
    }

    const CONFIG: ColaConfig = ColaConfig { target_distance_km: 0.25, max_dv_km_s: 0.002 };

    #[test]
    fn mission_that_stays_clear_needs_nothing() {
        let assessment = assess(&mission(&[-2.0, -3.0], &[]), &CONFIG);
        assert!(assessment.suggestions.is_empty() && assessment.skipped.is_empty());
    }

    /// What is suggested is what the plan flies once it is accepted, and then
    /// there is nothing left to suggest.
    #[test]
    fn accepted_suggestion_is_flown_as_suggested() {
        let stops = [-0.35, 0.35, 2.0];
        let suggested = assess(&mission(&stops, &[]), &CONFIG);
        assert!(suggested.skipped.is_empty(), "{:?}", suggested.skipped);
        let [suggestion] = suggested.suggestions[..] else {
            panic!("one leg passes too close: {:?}", suggested.suggestions)
        };
        assert_eq!(suggestion.leg_index, 1);

        let accepted = mission(&stops, &[None, Some(CONFIG)]);
        let flown = accepted.legs[1].cola.unwrap();
        for (a, b) in [
            (suggestion.cola.avoidance, flown.avoidance),
            (suggestion.cola.rejoin, flown.rejoin),
        ] {
            assert!((a.burn.dv_ric_km_s - b.burn.dv_ric_km_s).norm() < SAME_BURN_TOL_KM_S);
            assert_eq!(a.burn.epoch, b.burn.epoch);
        }
        let after = assess(&accepted, &CONFIG);
        assert!(after.suggestions.is_empty() && after.skipped.is_empty(), "{after:?}");
    }

    /// A COLA that was solved for a smaller target is suggested anew.
    #[test]
    fn larger_target_replaces_the_cola_of_a_leg() {
        let stops = [-0.35, 0.35];
        let accepted = mission(&stops, &[None, Some(CONFIG)]);
        let larger = ColaConfig { target_distance_km: 0.3, ..CONFIG };
        let again = assess(&accepted, &larger);
        let [suggestion] = again.suggestions[..] else { panic!("{again:?}") };
        assert!(!larger.is_too_close(suggestion.cola.poca_km));
        let fresh = assess(&mission(&stops, &[]), &larger).suggestions[0];
        let off = suggestion.cola.extra_dv_km_s - fresh.cola.extra_dv_km_s;
        assert!(off.abs() < 1e-3 * fresh.cola.extra_dv_km_s, "off by {off} km/s");
    }

    #[test]
    fn leg_without_a_cola_says_why() {
        let tight = ColaConfig { max_dv_km_s: 1e-6, ..CONFIG };
        let assessment = assess(&mission(&[-0.35, 0.35], &[]), &tight);
        assert!(assessment.suggestions.is_empty());
        assert_eq!(assessment.skipped.len(), 1);
        assert_eq!(assessment.skipped[0].leg_index, 1);
        assert!(assessment.skipped[0].error_message.contains("budget"));
    }

    /// A waypoint inside the target distance is reported on the leg that ends
    /// there and not again on the leg that starts there.
    #[test]
    fn point_between_legs_belongs_to_the_earlier_leg() {
        let assessment = assess(&mission(&[-0.2, -1.0], &[]), &CONFIG);
        assert!(assessment.suggestions.is_empty(), "{assessment:?}");
        let first = &assessment.skipped[0];
        assert_eq!(first.leg_index, 0);
        assert!(first.error_message.contains("waypoint is 200.0 m"), "{first:?}");
        // The next leg has a pass of its own soon after it starts.
        for later in &assessment.skipped[1..] {
            assert!(!later.error_message.contains("200.0 m"), "{later:?}");
        }
    }

    #[test]
    fn mission_that_starts_too_close_is_skipped() {
        let far = ColaConfig { target_distance_km: 1.5, ..CONFIG };
        let assessment = assess(&mission(&[-3.0], &[]), &far);
        assert!(assessment.suggestions.is_empty());
        let first = &assessment.skipped[0];
        assert_eq!(first.leg_index, 0);
        assert!(first.error_message.contains("the leg starts"), "{first:?}");
    }
}
