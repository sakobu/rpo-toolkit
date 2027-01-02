//! Safety analysis, COLA assessment, and avoidance maneuver computation.

use wasm_bindgen::prelude::*;

use rpo_core::mission::avoidance::ColaConfig;
use rpo_core::mission::closest_approach::ClosestApproach;
use rpo_core::mission::cola_assessment::ColaAssessment;
use rpo_core::mission::config::{MissionConfig, TargetingConfig};
use rpo_core::mission::types::WaypointMission;
use rpo_core::mission::AvoidanceManeuver;
use rpo_core::pipeline::types::{PropagatorChoice, SafetyAnalysis};
use rpo_core::pipeline::to_propagation_model;
use rpo_core::types::{MeanElements, QuasiNonsingularROE};

use crate::error::{parse_epoch, WasmError};

/// Compute the full safety analysis for a planned mission.
///
/// Returns free-drift analysis, POCA refinement, and optional COLA
/// assessment — the same computation done inside `build_output`. A check that
/// cannot be completed leaves its field absent and is listed in `failures`.
///
/// # Arguments
///
/// * `mission` — Planned waypoint mission with per-leg maneuver data.
/// * `config` — Configuration the mission was planned with. Without `safety`
///   the free-drift and closest-approach checks are skipped.
/// * `cola` — COLA target and budget. `None` derives them from `config.safety`:
///   `min_distance_3d_km` as the target and the default delta-v budget. Without
///   either there is no COLA assessment.
/// * `propagator` — Propagation model choice (J2 or J2+drag).
#[must_use]
#[wasm_bindgen]
pub fn compute_safety_analysis(
    mission: WaypointMission,
    config: MissionConfig,
    cola: Option<ColaConfig>,
    propagator: PropagatorChoice,
) -> SafetyAnalysis {
    let model = to_propagation_model(&propagator);
    rpo_core::pipeline::compute_safety_analysis(&mission, &config, cola.as_ref(), &model)
}

/// Find the legs that pass too close, and the COLA that would clear each.
///
/// To accept a suggestion, set `cola` to its `config` on the waypoint of the leg
/// and plan again: the plan then flies exactly the suggested burns.
///
/// # Arguments
///
/// * `mission` — Planned waypoint mission.
/// * `config` — Target distance and delta-v budget.
/// * `targeting` — Solver settings the mission was planned with.
/// * `propagator` — Propagation model the mission was planned with.
#[must_use]
#[wasm_bindgen]
pub fn assess_cola(
    mission: WaypointMission,
    config: ColaConfig,
    targeting: TargetingConfig,
    propagator: PropagatorChoice,
) -> ColaAssessment {
    let model = to_propagation_model(&propagator);
    rpo_core::mission::cola_assessment::assess_cola(&mission, &config, &targeting, &model)
}

/// Compute a single avoidance maneuver for a POCA violation, without the burn
/// that returns to the plan. [`assess_cola`] has both.
///
/// # Arguments
///
/// * `poca` — Closest approach to mitigate.
/// * `roe` — Deputy ROE at the maneuver leg's departure.
/// * `chief_mean` — Chief mean elements at the maneuver epoch.
/// * `departure_epoch` — ISO 8601 epoch string (parsed to `hifitime::Epoch`).
/// * `tof_s` — Time-of-flight of the maneuver leg (seconds).
/// * `propagator` — Propagation model choice (J2 or J2+drag).
/// * `config` — COLA avoidance parameters (target distance, max delta-v).
///
/// # Invariants
///
/// - `departure_epoch` must be a valid ISO 8601 epoch string
/// - `tof_s > 0`
///
/// # Errors
///
/// Returns [`WasmError`] if epoch parsing fails or the avoidance solver fails.
#[wasm_bindgen]
pub fn compute_avoidance(
    poca: ClosestApproach,
    roe: QuasiNonsingularROE,
    chief_mean: MeanElements,
    departure_epoch: String,
    tof_s: f64,
    propagator: PropagatorChoice,
    config: ColaConfig,
) -> Result<AvoidanceManeuver, WasmError> {
    let epoch = parse_epoch(&departure_epoch)?;
    let model = to_propagation_model(&propagator);
    rpo_core::mission::avoidance::compute_avoidance(
        &poca,
        &roe,
        &chief_mean,
        epoch,
        tof_s,
        &model,
        &config,
    )
    .map_err(WasmError::from)
}
