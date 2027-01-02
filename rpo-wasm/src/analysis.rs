//! Covariance, free-drift, POCA, and trajectory resampling analysis.

use serde::Serialize;
use tsify_next::Tsify;
use wasm_bindgen::prelude::*;

use rpo_core::mission::closest_approach::ClosestApproach;
use rpo_core::mission::config::SafetyConfig;
use rpo_core::mission::formation::transit::assess_transit_safety;
use rpo_core::mission::formation::{
    FormationDesignError, SafetyRequirements, TransitSafetyReport,
};
use rpo_core::mission::free_drift::FreeDriftAnalysis;
use rpo_core::mission::types::{ManeuverLeg, WaypointMission};
use rpo_core::pipeline::types::PropagatorChoice;
use rpo_core::pipeline::to_propagation_model;
use rpo_core::propagation::covariance::types::{
    ManeuverUncertainty, MissionCovarianceReport, NavigationAccuracy,
};
use rpo_core::propagation::{PropagatedState, PropagationModel};
use rpo_core::types::MeanElements;

use crate::error::WasmError;

/// Wrapper for `Vec<FreeDriftAnalysis>` (wasm-bindgen compatibility).
#[derive(Debug, Serialize, Tsify)]
#[tsify(into_wasm_abi)]
pub struct FreeDriftResult {
    /// Per-leg free-drift analysis results.
    pub analyses: Vec<FreeDriftAnalysis>,
}

/// Wrapper for `Vec<Vec<ClosestApproach>>` (wasm-bindgen compatibility).
#[derive(Debug, Serialize, Tsify)]
#[tsify(into_wasm_abi)]
pub struct PocaResult {
    /// Per-leg POCA results (outer = legs, inner = closest approaches).
    pub legs: Vec<Vec<ClosestApproach>>,
}

/// Wrapper for resampled trajectory states (wasm-bindgen compatibility).
#[derive(Debug, Serialize, Tsify)]
#[tsify(into_wasm_abi)]
pub struct ResampledTrajectory {
    /// Resampled propagated states along the leg.
    pub states: Vec<PropagatedState>,
}

/// Longest leg, in orbits, that the transit assessment resamples.
const MAX_RESAMPLED_ORBITS: u32 = 1000;

/// Wrapper for per-leg transit safety reports (wasm-bindgen compatibility).
#[derive(Debug, Serialize, Tsify)]
#[tsify(into_wasm_abi)]
pub struct TransitSafetyResult {
    /// Per-leg e/i separation profiles. `None` where the assessment failed.
    pub legs: Vec<Option<TransitSafetyReport>>,
}

/// Assess e/i separation along every coast arc of a planned mission.
///
/// Gives the same per-leg profiles as `FormationDesignReport.transit_safety`,
/// for plans that did not come from a transfer. A leg that spans too many
/// orbits for its planned step count is resampled first.
///
/// # Arguments
///
/// * `mission` — Planned waypoint mission with per-leg trajectories.
/// * `requirements` — Formation safety requirements (separation threshold).
/// * `propagator` — Propagation model choice (J2 or J2+drag), for resampling.
#[must_use]
#[wasm_bindgen]
pub fn compute_transit_safety(
    mission: WaypointMission,
    requirements: SafetyRequirements,
    propagator: PropagatorChoice,
) -> TransitSafetyResult {
    let model = to_propagation_model(&propagator);
    TransitSafetyResult {
        legs: mission
            .legs
            .iter()
            .map(|leg| assess_leg_transit(leg, &requirements, &model))
            .collect(),
    }
}

fn assess_leg_transit(
    leg: &ManeuverLeg,
    requirements: &SafetyRequirements,
    model: &PropagationModel,
) -> Option<TransitSafetyReport> {
    match assess_transit_safety(&leg.trajectory, requirements) {
        Ok(report) => Some(report),
        Err(FormationDesignError::InsufficientSampling {
            required_per_orbit, ..
        }) => {
            let period_s = leg.departure_chief_mean.period().ok()?;
            let orbits = (1..=MAX_RESAMPLED_ORBITS).find(|&n| f64::from(n) * period_s >= leg.tof_s)?;
            let steps = usize::try_from(required_per_orbit.checked_mul(orbits)?).ok()?;
            let states =
                rpo_core::mission::waypoints::resample_leg_trajectory(leg, steps, model).ok()?;
            assess_transit_safety(&states, requirements).ok()
        }
        Err(_) => None,
    }
}

/// Compute mission-level covariance propagation.
///
/// Composes initial RIC→ROE covariance conversion and multi-leg propagation
/// in a single call.
///
/// # Arguments
///
/// * `mission` — Planned waypoint mission with per-leg maneuver data.
/// * `chief_at_arrival` — Chief mean elements at the arrival epoch.
/// * `navigation_accuracy` — 1-sigma RIC position/velocity uncertainties.
/// * `maneuver_uncertainty` — Per-burn execution error model. `None` assumes
///   perfect maneuver execution (no covariance injection at burn epochs).
/// * `propagator` — Propagation model choice (J2 or J2+drag).
/// * `safety` — Safety limits. With them, the report has the largest
///   probability of being inside the keep-out sphere.
///
/// # Errors
///
/// Returns [`WasmError`] if covariance conversion or propagation fails.
#[wasm_bindgen]
pub fn compute_mission_covariance(
    mission: WaypointMission,
    chief_at_arrival: MeanElements,
    navigation_accuracy: NavigationAccuracy,
    maneuver_uncertainty: Option<ManeuverUncertainty>,
    propagator: PropagatorChoice,
    safety: Option<SafetyConfig>,
) -> Result<MissionCovarianceReport, WasmError> {
    let model = to_propagation_model(&propagator);
    rpo_core::pipeline::compute_mission_covariance(
        &mission,
        &chief_at_arrival,
        &navigation_accuracy,
        maneuver_uncertainty.as_ref(),
        &model,
        safety.as_ref(),
    )
    .map_err(WasmError::from)
}

/// Compute free-drift (abort-case) analysis for all mission legs.
///
/// # Arguments
///
/// * `mission` — Planned waypoint mission with per-leg maneuver data.
/// * `propagator` — Propagation model choice (J2 or J2+drag).
///
/// # Errors
///
/// Returns [`WasmError`] naming the first leg that fails and why.
#[wasm_bindgen]
pub fn compute_free_drift_analysis(
    mission: WaypointMission,
    propagator: PropagatorChoice,
) -> Result<FreeDriftResult, WasmError> {
    let model = to_propagation_model(&propagator);
    rpo_core::pipeline::compute_free_drift_analysis(&mission, &model)
        .map(|analyses| FreeDriftResult { analyses })
        .map_err(WasmError::from)
}

/// Compute refined closest-approach (POCA) analysis for all mission legs.
///
/// # Arguments
///
/// * `mission` — Planned waypoint mission with per-leg maneuver data.
/// * `propagator` — Propagation model choice (J2 or J2+drag).
///
/// # Errors
///
/// Returns [`WasmError`] naming the first leg that fails and why.
#[wasm_bindgen]
pub fn compute_poca_analysis(
    mission: WaypointMission,
    propagator: PropagatorChoice,
) -> Result<PocaResult, WasmError> {
    let model = to_propagation_model(&propagator);
    rpo_core::pipeline::compute_poca_analysis(&mission, &model)
        .map(|legs| PocaResult { legs })
        .map_err(WasmError::from)
}

/// Resample a single leg trajectory with a different step count.
///
/// Useful for visualization at a different resolution than the planning step.
///
/// # Invariants
///
/// - `n_steps > 0`
///
/// # Errors
///
/// Returns [`WasmError`] if propagation fails.
#[wasm_bindgen]
pub fn resample_leg_trajectory(
    leg: ManeuverLeg,
    n_steps: usize,
    propagator: PropagatorChoice,
) -> Result<ResampledTrajectory, WasmError> {
    let model = to_propagation_model(&propagator);
    rpo_core::mission::waypoints::resample_leg_trajectory(&leg, n_steps, &model)
        .map(|states| ResampledTrajectory { states })
        .map_err(WasmError::from)
}
