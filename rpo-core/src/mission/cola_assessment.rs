//! COLA assessment: detect → suggest → verify across all legs.
//!
//! Evaluates a planned mission for POCA violations, computes avoidance
//! maneuvers for violations, and verifies that corrections do not create
//! secondary conjunctions on downstream legs. Returns a structured
//! assessment — the caller decides whether to accept the suggestions.
//!
//! # Assessment model
//!
//! Three outcomes with deterministic transitions:
//!
//! ```text
//! Nominal ──(violation detected)──▶ Avoidance ──(verify downstream)──▶ Recovery
//!                                                                        │
//!                                                              clean ◀───┤
//!                                                                        │
//!                                                  SecondaryConjunction ◀─┘
//! ```
//!
//! - **Nominal**: all POCAs satisfy the alert threshold.
//! - **Avoidance**: avoidance maneuvers computed for violating legs via
//!   [`compute_avoidance`].
//! - **Recovery**: post-maneuver state propagated through ALL remaining legs,
//!   checking for secondary conjunctions created by the avoidance burns.
//!
//! # Design
//!
//! `assess_cola` is a pure function — the caller owns any loop. This
//! enables use from CLI (batch), WebSocket (request/response), or as
//! pre-computed contingency products for flight software interfaces.
//!
//! The multi-leg verification correctly cascades the COLA perturbation through
//! downstream maneuver boundaries: each leg applies the PLANNED Δv (from the
//! targeter) to the PERTURBED ROE (from the COLA cascade). The chief orbit is
//! unaffected by the deputy's avoidance maneuver, so all chief elements remain
//! as planned.
//!
//! # References
//! - D'Amico, "Formation Flying" §4.3.4 (AFC mode logic — assessment pattern)
//! - D'Amico Eqs. 2.38-2.56 (inverse GVE, delegated to `avoidance.rs`)
//! - D'Amico Eq. 2.22 (e/i separation)
//! - D'Amico Eq. 2.23 (minimum distance bound)

use serde::{Deserialize, Serialize};

use crate::elements::gve::apply_maneuver;
use crate::mission::avoidance::{
    compute_avoidance, AvoidanceError, AvoidanceManeuver, ColaConfig,
};
use crate::mission::closest_approach::{find_closest_approaches, ClosestApproach};
use crate::mission::types::{ManeuverLeg, WaypointMission};
use crate::propagation::propagator::{PropagationError, PropagationModel};
use crate::types::{DepartureState, QuasiNonsingularROE};

// ---------------------------------------------------------------------------
// Public types
// ---------------------------------------------------------------------------

/// A downstream POCA violation created by an avoidance maneuver.
///
/// Reports that a COLA maneuver on `original_leg_index` caused a new
/// conjunction risk on `violated_leg_index` after the perturbation cascaded
/// through the intervening maneuver boundaries.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SecondaryViolation {
    /// Leg index where the avoidance maneuver was applied.
    pub original_leg_index: usize,
    /// Downstream leg index where the new violation was detected.
    pub violated_leg_index: usize,
    /// The closest approach on the violated downstream leg.
    pub poca: ClosestApproach,
}

/// A leg where COLA was attempted but failed.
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

/// An avoidance burn whose effect on the later legs is not fully known.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UnverifiedBurn {
    /// Leg index where the avoidance maneuver was applied.
    pub original_leg_index: usize,
    /// First later leg that could not be checked. The legs after it were not
    /// checked either, because each one starts from the one before.
    pub first_unchecked_leg_index: usize,
    /// Human-readable description of why the check failed.
    pub error_message: String,
}

/// Result of COLA assessment.
///
/// Downstream code pattern-matches on this to decide how to present results.
/// The `skipped` field in `Avoidance` and `SecondaryConjunction` surfaces legs
/// where COLA failed (budget exceeded, degenerate geometry, etc.) so the
/// operator can see why a violation was not addressed. `unverified` lists the
/// burns whose later legs could not all be checked.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum ColaAssessment {
    /// All POCAs satisfy the alert threshold — no action needed.
    Nominal,
    /// Avoidance maneuvers computed. Every downstream leg that was checked is
    /// clean, which is all of them if `unverified` is empty.
    Avoidance {
        /// Computed avoidance maneuvers (one per violating leg that succeeded).
        maneuvers: Vec<AvoidanceManeuver>,
        /// Legs where COLA was attempted but failed.
        skipped: Vec<SkippedLeg>,
        /// Burns whose downstream legs could not all be checked.
        unverified: Vec<UnverifiedBurn>,
    },
    /// Avoidance maneuvers computed, but at least one created a new
    /// conjunction risk on a downstream leg.
    SecondaryConjunction {
        /// Computed avoidance maneuvers.
        maneuvers: Vec<AvoidanceManeuver>,
        /// Downstream violations created by the avoidance burns.
        secondary_violations: Vec<SecondaryViolation>,
        /// Legs where COLA was attempted but failed.
        skipped: Vec<SkippedLeg>,
        /// Burns whose downstream legs could not all be checked.
        unverified: Vec<UnverifiedBurn>,
    },
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Assess a planned mission for COLA violations and compute avoidance suggestions.
///
/// Pure function — stateless, deterministic, caller owns any loop. Checks
/// all legs for POCA violations, computes avoidance maneuvers for those that
/// violate the threshold, then cascades each maneuver's perturbation through
/// all remaining legs to detect secondary conjunctions.
///
/// A leg that ends too close is treated like any other pass. A point between two
/// legs belongs to the earlier one, because only a burn before it can change it.
/// A mission that starts too close is reported as skipped.
///
/// # Arguments
/// * `mission` — Planned waypoint mission with legs and trajectories
/// * `poca` — Per-leg closest-approach data (outer = legs, inner = POCAs)
/// * `propagator` — Resolved propagation model (J2 or J2+Drag)
/// * `config` — COLA target distance and delta-v budget
///
/// # Returns
/// An [`ColaAssessment`] indicating whether the mission is nominal, has
/// avoidance maneuvers, or has secondary conjunction warnings.
#[must_use]
pub fn assess_cola(
    mission: &WaypointMission,
    poca: &[Vec<ClosestApproach>],
    propagator: &PropagationModel,
    config: &ColaConfig,
) -> ColaAssessment {
    let too_close = |p: &&ClosestApproach| p.distance_km < config.target_distance_km;
    let mut maneuvers = Vec::new();
    let mut skipped = Vec::new();

    for (i, leg_pocas) in poca.iter().enumerate() {
        // A leg starts where the one before it ended, so that point belongs to
        // the earlier leg, which can still change it. Nothing comes before the
        // start of the mission.
        let at_start = leg_pocas.iter().filter(too_close).find(|p| p.is_at_leg_start());
        if let (0, Some(start)) = (i, at_start) {
            skipped.push(SkippedLeg {
                leg_index: i,
                error_message: AvoidanceError::StartsTooClose { distance_km: start.distance_km }
                    .to_string(),
            });
        }

        let Some(closest) = leg_pocas
            .iter()
            .filter(too_close)
            .filter(|p| !p.is_at_leg_start())
            .min_by(|a, b| a.distance_km.total_cmp(&b.distance_km))
        else {
            continue;
        };
        let leg = &mission.legs[i];
        match compute_avoidance(
            closest,
            &leg.post_departure_roe,
            &leg.departure_chief_mean,
            leg.departure_maneuver.epoch,
            leg.tof_s,
            propagator,
            config,
        ) {
            Ok(mut m) => {
                m.leg_index = i;
                maneuvers.push(m);
            }
            Err(e) => {
                skipped.push(SkippedLeg {
                    leg_index: i,
                    error_message: format!("{e}"),
                });
            }
        }
    }

    if maneuvers.is_empty() && skipped.is_empty() {
        return ColaAssessment::Nominal;
    }

    if maneuvers.is_empty() {
        return ColaAssessment::Avoidance {
            maneuvers: Vec::new(),
            skipped,
            unverified: Vec::new(),
        };
    }

    // Multi-leg post-avoidance verification
    let mut secondary_violations = Vec::new();
    let mut unverified = Vec::new();
    for m in &maneuvers {
        let check = verify_downstream(
            m,
            &mission.legs,
            m.leg_index,
            propagator,
            config,
            &mut secondary_violations,
        );
        unverified.extend(check.err());
    }

    if secondary_violations.is_empty() {
        ColaAssessment::Avoidance { maneuvers, skipped, unverified }
    } else {
        ColaAssessment::SecondaryConjunction {
            maneuvers,
            secondary_violations,
            skipped,
            unverified,
        }
    }
}

// ---------------------------------------------------------------------------
// Private helpers
// ---------------------------------------------------------------------------

/// Cascade a COLA maneuver's perturbation through downstream legs and check
/// for secondary conjunctions, which are added to `violations`.
///
/// Each leg starts where the one before it ended, so the check stops at the
/// first leg that fails. The violations found until then still count.
///
/// The chief orbit is unaffected (COLA only changes the deputy), so all
/// chief elements use the planned values from the mission.
///
/// # Errors
/// Returns the first leg that could not be checked and why.
fn verify_downstream(
    maneuver: &AvoidanceManeuver,
    legs: &[ManeuverLeg],
    leg_index: usize,
    propagator: &PropagationModel,
    config: &ColaConfig,
    violations: &mut Vec<SecondaryViolation>,
) -> Result<(), UnverifiedBurn> {
    // A failure at the end of a leg only matters if another leg follows, so it
    // is kept until then.
    let mut previous_end = propagate_cola_to_leg_end(maneuver, &legs[leg_index], propagator);
    for (downstream_index, leg) in legs.iter().enumerate().skip(leg_index + 1) {
        let check = previous_end
            .and_then(|roe| check_perturbed_leg(&roe, leg, downstream_index, propagator))
            .map_err(|error| UnverifiedBurn {
                original_leg_index: leg_index,
                first_unchecked_leg_index: downstream_index,
                error_message: error.to_string(),
            })?;
        violations.extend(
            check.closest.filter(|p| p.distance_km < config.target_distance_km).map(|poca| {
                SecondaryViolation {
                    original_leg_index: leg_index,
                    violated_leg_index: downstream_index,
                    poca,
                }
            }),
        );
        previous_end = check.end_roe;
    }
    Ok(())
}

/// A downstream leg flown from a perturbed start.
struct PerturbedLeg {
    /// Closest approach after the start of the leg.
    closest: Option<ClosestApproach>,
    /// ROE after the arrival burn.
    end_roe: Result<QuasiNonsingularROE, PropagationError>,
}

/// Fly one leg with its planned burns from a perturbed ROE.
///
/// 1. Apply the departure Δv to the perturbed ROE
/// 2. Find the closest approaches of the perturbed coast, its end included
/// 3. Propagate to the end and apply the arrival Δv
fn check_perturbed_leg(
    pre_departure_roe: &QuasiNonsingularROE,
    leg: &ManeuverLeg,
    leg_index: usize,
    propagator: &PropagationModel,
) -> Result<PerturbedLeg, PropagationError> {
    let departure = DepartureState {
        roe: apply_maneuver(
            pre_departure_roe,
            &leg.departure_maneuver.dv_ric_km_s,
            &leg.departure_chief_mean,
        )?,
        ..leg.coast_departure()
    };
    let closest = find_closest_approaches(&departure, leg.tof_s, propagator, leg_index)?
        .into_iter()
        // The start is the end of the leg before, which was checked there.
        .filter(|p| !p.is_at_leg_start())
        .min_by(|a, b| a.distance_km.total_cmp(&b.distance_km));
    Ok(PerturbedLeg {
        closest,
        end_roe: coast_and_arrive(&departure, leg.tof_s, leg, propagator),
    })
}

/// ROE after the COLA burn, the rest of its leg and the arrival burn. This is
/// the perturbed pre-departure ROE of the next leg.
fn propagate_cola_to_leg_end(
    maneuver: &AvoidanceManeuver,
    leg: &ManeuverLeg,
    propagator: &PropagationModel,
) -> Result<QuasiNonsingularROE, PropagationError> {
    let burn_elapsed_s = (maneuver.epoch - leg.departure_maneuver.epoch).to_seconds();
    let at_burn = propagator.propagate(
        &leg.post_departure_roe,
        &leg.departure_chief_mean,
        leg.departure_maneuver.epoch,
        burn_elapsed_s,
    )?;
    let after_burn = DepartureState {
        roe: apply_maneuver(&at_burn.roe, &maneuver.dv_ric_km_s, &at_burn.chief_mean)?,
        chief: at_burn.chief_mean,
        epoch: maneuver.epoch,
    };
    coast_and_arrive(&after_burn, leg.tof_s - burn_elapsed_s, leg, propagator)
}

/// Coast to the end of a leg and apply its planned arrival burn.
fn coast_and_arrive(
    departure: &DepartureState,
    duration_s: f64,
    leg: &ManeuverLeg,
    propagator: &PropagationModel,
) -> Result<QuasiNonsingularROE, PropagationError> {
    let at_end =
        propagator.propagate(&departure.roe, &departure.chief, departure.epoch, duration_s)?;
    Ok(apply_maneuver(&at_end.roe, &leg.arrival_maneuver.dv_ric_km_s, &leg.arrival_chief_mean)?)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::closest_approach::ClosestApproach;
    use crate::mission::types::{Maneuver, ManeuverLeg, WaypointMission};
    use crate::propagation::propagator::PropagationModel;
    use crate::test_helpers::{
        damico_table21_case1_roe, damico_table21_chief, propagate_test_trajectory_at,
    };
    use crate::types::{MeanElements, QuasiNonsingularROE};
    use hifitime::Epoch;
    use nalgebra::Vector3;

    /// Slack of a cleared distance: burns may end 1 m short of the target, and a
    /// scan of 5000 points per leg is off by far less.
    const BURN_TOL_KM: f64 = 0.0015;

    /// Number of trajectory steps for test legs.
    const TEST_STEPS: usize = 200;

    /// Build a free-coast `ManeuverLeg` (zero departure/arrival Δv).
    ///
    /// The trajectory is a pure propagation from the given ROE. The POCA
    /// during the coast equals the minimum distance of the bounded relative
    /// motion, giving predictable geometry for testing.
    fn build_free_coast_leg(
        roe: &QuasiNonsingularROE,
        chief: &MeanElements,
        epoch: Epoch,
        tof_periods: f64,
        model: &PropagationModel,
    ) -> ManeuverLeg {
        let period_s = chief.period().unwrap();
        let tof_s = tof_periods * period_s;

        let trajectory = propagate_test_trajectory_at(roe, chief, epoch, tof_s, TEST_STEPS);

        // Propagate to get arrival state
        let arrival_state = model.propagate(roe, chief, epoch, tof_s).unwrap();
        let n = chief.mean_motion().unwrap();
        let mut arrival_chief = *chief;
        arrival_chief.mean_anomaly_rad =
            (chief.mean_anomaly_rad + n * tof_s).rem_euclid(crate::constants::TWO_PI);
        let arrival_epoch = epoch + hifitime::Duration::from_seconds(tof_s);

        let from_pos = trajectory[0].ric.position_ric_km;

        ManeuverLeg {
            departure_maneuver: Maneuver {
                dv_ric_km_s: Vector3::zeros(),
                epoch,
            },
            arrival_maneuver: Maneuver {
                dv_ric_km_s: Vector3::zeros(),
                epoch: arrival_epoch,
            },
            tof_s,
            total_dv_km_s: 0.0,
            pre_departure_roe: *roe,
            post_departure_roe: *roe,
            departure_chief_mean: *chief,
            pre_arrival_roe: arrival_state.roe,
            post_arrival_roe: arrival_state.roe,
            arrival_chief_mean: arrival_chief,
            trajectory,
            from_position_ric_km: from_pos,
            to_position_ric_km: arrival_state.ric.position_ric_km,
            target_velocity_ric_km_s: Vector3::zeros(),
            iterations: 0,
            position_error_km: 0.0,
        }
    }

    /// Build a single-leg free-coast mission.
    fn build_free_coast_mission(
        roe: &QuasiNonsingularROE,
        chief: &MeanElements,
        tof_periods: f64,
        model: &PropagationModel,
    ) -> WaypointMission {
        let epoch = Epoch::from_gregorian_utc(2024, 1, 1, 0, 0, 0, 0);
        let leg = build_free_coast_leg(roe, chief, epoch, tof_periods, model);
        WaypointMission {
            total_dv_km_s: 0.0,
            total_duration_s: leg.tof_s,
            legs: vec![leg],
            safety: None,
            covariance: None,
            eclipse: None,
        }
    }

    /// Build POCA data for a mission by running `find_closest_approaches` on each leg.
    fn build_poca(
        mission: &WaypointMission,
        propagator: &PropagationModel,
    ) -> Vec<Vec<ClosestApproach>> {
        mission
            .legs
            .iter()
            .enumerate()
            .map(|(i, leg)| {
                find_closest_approaches(&leg.coast_departure(), leg.tof_s, propagator, i).unwrap()
            })
            .collect()
    }

    // -----------------------------------------------------------------------
    // Test 1: Nominal passthrough — safe geometry, no violations
    // -----------------------------------------------------------------------

    #[test]
    fn test_nominal_passthrough() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe();
        let model = PropagationModel::J2Stm;

        // D'Amico Case 1: a·δey = 400 m → POCA ≈ 0.4 km (bounded motion)
        // Threshold well below POCA → Nominal
        let mission = build_free_coast_mission(&roe, &chief, 1.0, &model);
        let poca = build_poca(&mission, &model);

        let config = ColaConfig {
            target_distance_km: 0.1, // 100 m, well below ~400 m POCA
            max_dv_km_s: 0.01,
        };

        let decision = assess_cola(&mission, &poca, &model, &config);
        assert!(
            matches!(decision, ColaAssessment::Nominal),
            "expected Nominal for safe geometry, got {decision:?}"
        );
    }

    // -----------------------------------------------------------------------
    // Test 2: Avoidance triggered — tight ROE, POCA below threshold
    // -----------------------------------------------------------------------

    #[test]
    fn test_avoidance_triggered() {
        let chief = damico_table21_chief();
        let a_km = chief.a_km;
        // Scale ROE down: a·δey = 40 m → POCA ≈ 0.04 km
        let tight_roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: 0.040 / a_km,
            dix: 0.0,
            diy: 0.020 / a_km,
        };
        let model = PropagationModel::J2Stm;

        let mission = build_free_coast_mission(&tight_roe, &chief, 1.0, &model);
        let poca = build_poca(&mission, &model);

        let config = ColaConfig {
            target_distance_km: 0.07, // above the ~40 m POCA, within reach of one burn
            max_dv_km_s: 0.01,       // 10 m/s budget
        };

        let decision = assess_cola(&mission, &poca, &model, &config);
        match &decision {
            ColaAssessment::Avoidance { maneuvers, skipped, .. } => {
                assert!(!maneuvers.is_empty(), "expected at least one maneuver, skipped {skipped:?}");
                assert!(skipped.is_empty(), "expected no skipped legs");
                for m in maneuvers {
                    assert!(
                        m.post_avoidance_poca_km >= config.target_distance_km - 0.001,
                        "post-avoidance POCA {:.4} km too small (threshold {:.4} km)",
                        m.post_avoidance_poca_km,
                        config.target_distance_km,
                    );
                }
            }
            other => panic!("expected Avoidance, got {other:?}"),
        }
    }

    // -----------------------------------------------------------------------
    // Test 3: Budget exhaustion surfaces in skipped
    // -----------------------------------------------------------------------

    #[test]
    fn test_budget_exhaustion_surfaces_in_skipped() {
        let chief = damico_table21_chief();
        let a_km = chief.a_km;
        let tight_roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: 0.040 / a_km,
            dix: 0.0,
            diy: 0.020 / a_km,
        };
        let model = PropagationModel::J2Stm;

        let mission = build_free_coast_mission(&tight_roe, &chief, 1.0, &model);
        let poca = build_poca(&mission, &model);

        let config = ColaConfig {
            target_distance_km: 0.1,
            max_dv_km_s: 1e-10, // Impossibly tiny budget
        };

        let decision = assess_cola(&mission, &poca, &model, &config);
        match &decision {
            ColaAssessment::Avoidance { maneuvers, skipped, .. } => {
                assert!(maneuvers.is_empty(), "expected no maneuvers with tiny budget");
                assert!(!skipped.is_empty(), "expected skipped legs");
                assert!(
                    skipped[0].error_message.contains("budget"),
                    "expected budget error, got: {}",
                    skipped[0].error_message,
                );
            }
            other => panic!("expected Avoidance with skipped, got {other:?}"),
        }
    }

    // -----------------------------------------------------------------------
    // Test 4: Single leg — no downstream verification needed
    // -----------------------------------------------------------------------

    #[test]
    fn test_single_leg_no_downstream() {
        let chief = damico_table21_chief();
        let a_km = chief.a_km;
        let tight_roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: 0.040 / a_km,
            dix: 0.0,
            diy: 0.020 / a_km,
        };
        let model = PropagationModel::J2Stm;

        let mission = build_free_coast_mission(&tight_roe, &chief, 1.0, &model);
        let poca = build_poca(&mission, &model);

        let config = ColaConfig {
            target_distance_km: 0.1,
            max_dv_km_s: 0.01,
        };

        let decision = assess_cola(&mission, &poca, &model, &config);
        // Single leg → Avoidance (never SecondaryConjunction — no downstream)
        assert!(
            matches!(decision, ColaAssessment::Avoidance { .. }),
            "single-leg mission should produce Avoidance, not SecondaryConjunction"
        );
    }

    // -----------------------------------------------------------------------
    // Test 5: Multi-leg downstream verification exercises the cascade path
    // -----------------------------------------------------------------------

    #[test]
    fn test_multi_leg_downstream_verification() {
        let chief = damico_table21_chief();
        let a_km = chief.a_km;
        let model = PropagationModel::J2Stm;
        let epoch = Epoch::from_gregorian_utc(2024, 1, 1, 0, 0, 0, 0);

        // Leg 0: tight ROE → POCA violation, triggers COLA
        let tight_roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: 0.040 / a_km,
            dix: 0.0,
            diy: 0.020 / a_km,
        };
        let leg0 = build_free_coast_leg(&tight_roe, &chief, epoch, 1.0, &model);

        // Leg 1: departs from leg 0's arrival, also free coast
        let leg1_roe = leg0.post_arrival_roe;
        let leg1_chief = leg0.arrival_chief_mean;
        let leg1_epoch = leg0.arrival_maneuver.epoch;
        let leg1 = build_free_coast_leg(&leg1_roe, &leg1_chief, leg1_epoch, 1.0, &model);

        let mission = WaypointMission {
            total_dv_km_s: 0.0,
            total_duration_s: leg0.tof_s + leg1.tof_s,
            legs: vec![leg0, leg1],
            safety: None,
            covariance: None,
            eclipse: None,
        };

        let poca = build_poca(&mission, &model);

        let config = ColaConfig {
            target_distance_km: 0.07, // above the ~40 m POCA, within reach of one burn
            max_dv_km_s: 0.01,
        };

        let decision = assess_cola(&mission, &poca, &model, &config);

        // Must not be Nominal — leg 0 has a violation
        match &decision {
            ColaAssessment::Nominal => {
                panic!("expected non-Nominal for tight leg 0")
            }
            ColaAssessment::Avoidance { maneuvers, .. } => {
                assert!(
                    !maneuvers.is_empty(),
                    "expected at least one maneuver for tight leg 0"
                );
                // Multi-leg verification ran and found no secondary — valid.
            }
            ColaAssessment::SecondaryConjunction {
                maneuvers,
                secondary_violations,
                ..
            } => {
                assert!(!maneuvers.is_empty());
                assert!(!secondary_violations.is_empty());
                for sv in secondary_violations {
                    assert_eq!(sv.original_leg_index, 0);
                    assert_eq!(sv.violated_leg_index, 1);
                }
            }
        }
    }

    // -----------------------------------------------------------------------
    // Downstream legs that cannot be checked
    // -----------------------------------------------------------------------

    /// Assess three coasts along one tight orbit after `damage` was done to the
    /// plan. Only the first leg asks for a burn, and the damage is invisible to it.
    fn unverified_after(damage: impl Fn(&mut WaypointMission)) -> Vec<UnverifiedBurn> {
        let a_km = damico_table21_chief().a_km;
        let tight_roe = QuasiNonsingularROE {
            dey: 0.040 / a_km,
            diy: 0.020 / a_km,
            ..QuasiNonsingularROE::default()
        };
        let model = PropagationModel::J2Stm;
        let mut mission = chained_coasts(&tight_roe, &[1.0, 1.0, 1.0]);
        let first_leg = build_poca(&mission, &model).swap_remove(0);
        let config = ColaConfig { target_distance_km: 0.07, max_dv_km_s: 0.01 };
        damage(&mut mission);
        match assess_cola(&mission, &[first_leg, vec![], vec![]], &model, &config) {
            ColaAssessment::Avoidance { maneuvers, unverified, .. }
            | ColaAssessment::SecondaryConjunction { maneuvers, unverified, .. } => {
                assert_eq!(maneuvers.len(), 1);
                unverified
            }
            ColaAssessment::Nominal => panic!("the first leg passes too close"),
        }
    }

    #[test]
    fn burn_is_verified_when_every_later_leg_was_checked() {
        assert!(unverified_after(|_| {}).is_empty());
    }

    #[test]
    fn burn_names_the_later_leg_that_could_not_be_checked() {
        for leg in [1, 2] {
            let unverified =
                unverified_after(|mission| mission.legs[leg].departure_chief_mean.e = 1.2);
            assert_eq!(unverified.len(), 1);
            assert_eq!(unverified[0].original_leg_index, 0);
            assert_eq!(unverified[0].first_unchecked_leg_index, leg);
            assert!(unverified[0].error_message.contains("1.2"), "{unverified:?}");
        }
    }

    /// The end of a leg only matters for the legs after it.
    #[test]
    fn end_of_a_leg_counts_for_the_next_leg_only() {
        let break_end_of = |leg: usize| {
            unverified_after(|mission| mission.legs[leg].arrival_chief_mean.e = 1.2)
                .iter()
                .map(|u| u.first_unchecked_leg_index)
                .collect::<Vec<_>>()
        };
        assert_eq!(break_end_of(0), [1]);
        assert_eq!(break_end_of(1), [2]);
        assert!(break_end_of(2).is_empty());
    }

    // -----------------------------------------------------------------------
    // Closest points at the ends of a leg
    // -----------------------------------------------------------------------

    /// Chain coasts over the given times (periods) along one free path.
    fn chained_coasts(roe: &QuasiNonsingularROE, tofs_periods: &[f64]) -> WaypointMission {
        let model = PropagationModel::J2Stm;
        let mut roe = *roe;
        let mut chief = damico_table21_chief();
        let mut epoch = Epoch::from_gregorian_utc(2024, 1, 1, 0, 0, 0, 0);
        let mut legs = Vec::new();
        for &tof_periods in tofs_periods {
            let mut leg = build_free_coast_leg(&roe, &chief, epoch, tof_periods, &model);
            let end = model.propagate(&roe, &chief, epoch, leg.tof_s).unwrap();
            leg.arrival_chief_mean = end.chief_mean;
            roe = end.roe;
            chief = end.chief_mean;
            epoch = end.epoch;
            legs.push(leg);
        }
        WaypointMission {
            total_dv_km_s: 0.0,
            total_duration_s: legs.iter().map(|l| l.tof_s).sum(),
            legs,
            safety: None,
            covariance: None,
            eclipse: None,
        }
    }

    /// Smallest distance after a burn, from a dense sampling of the rest of the
    /// leg with its end included.
    fn sampled_after_burn_km(m: &AvoidanceManeuver, leg: &ManeuverLeg) -> f64 {
        let model = PropagationModel::J2Stm;
        let burn_s = (m.epoch - leg.departure_maneuver.epoch).to_seconds();
        let start = leg.coast_departure();
        let at_burn = model.propagate(&start.roe, &start.chief, start.epoch, burn_s).unwrap();
        let roe = apply_maneuver(&at_burn.roe, &m.dv_ric_km_s, &at_burn.chief_mean).unwrap();
        model
            .propagate_with_steps(&roe, &at_burn.chief_mean, m.epoch, leg.tof_s - burn_s, 5000)
            .unwrap()
            .iter()
            .map(|s| s.ric.position_ric_km.norm())
            .fold(f64::INFINITY, f64::min)
    }

    /// Drift toward the chief with a small e/i oscillation, which gives the burn
    /// something to work on.
    fn approaching_roe(distance_km: f64) -> QuasiNonsingularROE {
        let a_km = damico_table21_chief().a_km;
        QuasiNonsingularROE {
            da: 0.02 / a_km,
            dlambda: distance_km / a_km,
            dex: 0.02 / a_km,
            dey: 0.03 / a_km,
            dix: 0.01 / a_km,
            diy: 0.03 / a_km,
        }
    }

    /// Legs of many lengths, so that some are closest at their end. Each burn
    /// has to clear the whole rest of its leg.
    #[test]
    fn clears_legs_that_end_too_close() {
        let model = PropagationModel::J2Stm;
        let config = ColaConfig { target_distance_km: 0.15, max_dv_km_s: 0.01 };
        let (mut at_end, mut cleared) = (0, 0);
        for step in 0..30 {
            let tof_periods = 0.6 + f64::from(step) * 0.05;
            let mission = chained_coasts(&approaching_roe(0.4), &[tof_periods]);
            let poca = build_poca(&mission, &model);
            let leg = &mission.legs[0];
            let nearest = ClosestApproach::nearest(&poca[0]).unwrap();
            if nearest.distance_km >= config.target_distance_km
                || nearest.elapsed_s < leg.tof_s - 1.0
            {
                continue;
            }
            at_end += 1;
            let decision = assess_cola(&mission, &poca, &model, &config);
            let ColaAssessment::Avoidance { maneuvers, skipped, .. } = decision else {
                panic!("{tof_periods} periods: expected avoidance, got {decision:?}");
            };
            assert_eq!(maneuvers.len() + skipped.len(), 1, "{tof_periods} periods");
            for m in &maneuvers {
                cleared += 1;
                let sampled_km = sampled_after_burn_km(m, leg);
                assert!(
                    sampled_km >= config.target_distance_km - BURN_TOL_KM,
                    "{tof_periods} periods: comes to {sampled_km} km after the burn"
                );
                assert!(
                    (sampled_km - m.post_avoidance_poca_km).abs() < BURN_TOL_KM,
                    "{tof_periods} periods: reports {} km, sampled {sampled_km} km",
                    m.post_avoidance_poca_km,
                );
            }
        }
        assert!(at_end > 3 && cleared > 0, "{at_end} end too close, {cleared} cleared");
    }

    /// A point between two legs is handled once, by the leg before it.
    #[test]
    fn point_between_legs_belongs_to_the_earlier_leg() {
        let model = PropagationModel::J2Stm;
        let config = ColaConfig { target_distance_km: 0.3, max_dv_km_s: 0.01 };
        let mut mission = chained_coasts(&approaching_roe(0.4), &[0.8, 0.1]);
        // The burn between the legs turns the approach around.
        let end = model
            .propagate(
                &mission.legs[0].post_departure_roe,
                &mission.legs[0].departure_chief_mean,
                mission.legs[0].departure_maneuver.epoch,
                mission.legs[0].tof_s,
            )
            .unwrap();
        let turn_km_s = -2.0 * end.ric.velocity_ric_km_s;
        mission.legs[1].departure_maneuver.dv_ric_km_s = turn_km_s;
        mission.legs[1].post_departure_roe =
            apply_maneuver(&end.roe, &turn_km_s, &end.chief_mean).unwrap();
        let poca = build_poca(&mission, &model);
        assert!(poca[1][0].is_at_leg_start() && poca[1][0].distance_km < 0.3, "{:?}", poca[1]);

        let (maneuvers, skipped) = match assess_cola(&mission, &poca, &model, &config) {
            ColaAssessment::Avoidance { maneuvers, skipped, .. }
            | ColaAssessment::SecondaryConjunction { maneuvers, skipped, .. } => {
                (maneuvers, skipped)
            }
            ColaAssessment::Nominal => panic!("leg 1 ends too close"),
        };
        assert!(maneuvers.iter().all(|m| m.leg_index == 0));
        assert!(skipped.iter().all(|s| s.leg_index == 0));
        assert_eq!(maneuvers.len() + skipped.len(), 1);
    }

    /// Nothing can change where the mission starts, and it must not read as safe.
    #[test]
    fn mission_that_starts_too_close_is_skipped() {
        let model = PropagationModel::J2Stm;
        let a_km = damico_table21_chief().a_km;
        let receding = QuasiNonsingularROE {
            da: -0.05 / a_km,
            dlambda: 0.2 / a_km,
            ..QuasiNonsingularROE::default()
        };
        let mission = chained_coasts(&receding, &[0.3]);
        let poca = build_poca(&mission, &model);
        let config = ColaConfig { target_distance_km: 0.3, max_dv_km_s: 0.01 };
        let ColaAssessment::Avoidance { maneuvers, skipped, .. } =
            assess_cola(&mission, &poca, &model, &config)
        else {
            panic!("expected a skipped leg");
        };
        assert!(maneuvers.is_empty());
        assert_eq!(skipped.len(), 1);
        assert!(skipped[0].error_message.contains("starts"), "{}", skipped[0].error_message);
    }

    // -----------------------------------------------------------------------
    // Test 6: Empty POCA data → Nominal
    // -----------------------------------------------------------------------

    #[test]
    fn test_empty_poca_nominal() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe();
        let model = PropagationModel::J2Stm;

        let mission = build_free_coast_mission(&roe, &chief, 1.0, &model);

        // No POCAs at all → Nominal
        let empty_poca: Vec<Vec<ClosestApproach>> = vec![vec![]];
        let config = ColaConfig {
            target_distance_km: 10.0,
            max_dv_km_s: 0.01,
        };

        let decision = assess_cola(&mission, &empty_poca, &model, &config);
        assert!(matches!(decision, ColaAssessment::Nominal));
    }
}
