//! Passively safe perches and arrivals: design, apply and accept.

use nalgebra::Vector3;
use serde::Serialize;
use tsify_next::Tsify;
use wasm_bindgen::prelude::*;

use rpo_core::elements::roe_to_ric::roe_to_ric as core_roe_to_ric;
use rpo_core::mission::formation::{PassivelySafeArrival, PerchDesign, SafetyRequirements};
use rpo_core::pipeline::to_propagation_model;
use rpo_core::pipeline::types::{MissionInput, PipelineOutput, PropagatorChoice, TransferResult};
use rpo_core::types::{MeanElements, QuasiNonsingularROE, RICState};

use crate::error::WasmError;

/// Combined output from accepting a passively safe arrival.
///
/// Core functions take `&mut MissionInput` and `&mut TransferResult`;
/// WASM cannot pass mutable references across the boundary, so this
/// returns owned copies of all three values.
#[derive(Debug, Serialize, Tsify)]
#[tsify(into_wasm_abi)]
pub struct AcceptArrivalResult {
    /// Pipeline output from re-execution with the safe arrival.
    pub output: PipelineOutput,
    /// Mutated pipeline input (waypoint ROE target updated).
    pub input: MissionInput,
    /// Mutated transfer result.
    pub transfer: TransferResult,
}

/// Design a passively safe perch for this transfer + input.
///
/// # Arguments
///
/// * `transfer` — Pre-computed transfer result (classification + perch ROE).
/// * `input` — Full pipeline input (must include `safety_requirements`).
///   The perch is designed for the dynamics in `input.propagator`.
///
/// Returns `Ok(None)` when safety requirements are not configured;
/// `Ok(Some(_))` on success, or with
/// [`PerchDesign::ProximityStart`] if the transfer has no Lambert leg and
/// so no perch; `Err(_)` on failure.
///
/// # Errors
///
/// Returns [`WasmError`] if the requirements cannot be met.
#[wasm_bindgen]
pub fn design_perch_for_mission(
    transfer: TransferResult,
    input: MissionInput,
) -> Result<Option<PerchDesign>, WasmError> {
    let propagator = to_propagation_model(&input.propagator);
    rpo_core::pipeline::design_perch_for_mission(&transfer, &input, &propagator).map_err(WasmError::from)
}

/// Apply a perch design to the transfer result.
///
/// Re-solves the Lambert transfer so it arrives at the passively safe perch.
/// Returns the updated transfer.
///
/// # Arguments
///
/// * `transfer` — Transfer result (consumed and returned aimed at the designed perch).
/// * `design` — Perch design from [`design_perch_for_mission`].
///
/// # Errors
///
/// Returns [`WasmError`] if no transfer reaches the designed perch, or if the
/// mission starts in proximity and has no transfer.
#[wasm_bindgen]
pub fn apply_perch_design(
    mut transfer: TransferResult,
    design: PerchDesign,
) -> Result<TransferResult, WasmError> {
    rpo_core::pipeline::apply_perch_design(&mut transfer, &design)
        .map_err(WasmError::from)?;
    Ok(transfer)
}

/// Accept a passively safe arrival at a waypoint and re-execute the mission.
///
/// Updates the waypoint's ROE target to the safe arrival, then
/// re-runs the full mission pipeline.
///
/// # Invariants
///
/// - `waypoint_index` must be within the waypoint count of `input`
///
/// # Errors
///
/// Returns [`WasmError`] on targeting or propagation failure.
#[wasm_bindgen]
pub fn accept_passively_safe_arrival(
    mut input: MissionInput,
    mut transfer: TransferResult,
    waypoint_index: usize,
    safe_roe: QuasiNonsingularROE,
    chief_at_waypoint: MeanElements,
) -> Result<AcceptArrivalResult, WasmError> {
    let output = rpo_core::pipeline::accept_passively_safe_arrival(
        &mut input,
        &mut transfer,
        waypoint_index,
        &safe_roe,
        &chief_at_waypoint,
    )
    .map_err(WasmError::from)?;
    Ok(AcceptArrivalResult {
        output,
        input,
        transfer,
    })
}

/// Passively safe arrival at a single position.
///
/// On-demand per-waypoint computation of an arrival at the same position that
/// keeps the separation without burns, for the "safe alternative" card.
///
/// # Arguments
///
/// * `position_ric_km` — `[f64; 3]` as `JsValue`. Uses serde-wasm-bindgen
///   because tsify cannot generate `FromWasmAbi` for bare fixed-size arrays.
/// * `velocity_ric_km_s` — `Option<[f64; 3]>` as `JsValue` (same reason).
/// * `chief_mean` — Chief mean elements at the waypoint.
/// * `requirements` — Safety requirements (separation, coast to hold it, alignment).
/// * `propagator` — Dynamics of the coast, drag included if the plan has it.
///
/// # Invariants
///
/// - `position_ric_km` must deserialize to a 3-element `[f64; 3]` array
/// - `velocity_ric_km_s` must deserialize to `Option<[f64; 3]>`
///
/// # Errors
///
/// Returns [`WasmError`] if the position has no safe arrival, or if the
/// computation fails.
#[wasm_bindgen]
pub fn design_passively_safe_arrival(
    position_ric_km: JsValue,
    velocity_ric_km_s: JsValue,
    chief_mean: MeanElements,
    requirements: SafetyRequirements,
    propagator: PropagatorChoice,
) -> Result<PassivelySafeArrival, WasmError> {
    let pos: [f64; 3] = crate::error::deserialize_js(position_ric_km, "position_ric_km")?;
    let vel: Option<[f64; 3]> =
        crate::error::deserialize_js(velocity_ric_km_s, "velocity_ric_km_s")?;

    let pos_vec = Vector3::from(pos);
    let vel_vec = vel.map(Vector3::from);

    rpo_core::mission::formation::waypoint::design_passively_safe_arrival(
        &pos_vec,
        vel_vec.as_ref(),
        &chief_mean,
        &requirements,
        &to_propagation_model(&propagator),
    )
    .map_err(WasmError::from)
}

/// Relative state in the chief-centered RIC frame for a mean ROE state.
///
/// Wraps [`rpo_core::elements::roe_to_ric::roe_to_ric`], the exact map
/// through the states of both spacecraft. Turns the ROE of a safe arrival into the arrival
/// velocity that produces it, for use as a waypoint velocity target.
///
/// # Inputs
/// - `roe` — dimensionless quasi-nonsingular ROE.
/// - `chief_mean` — chief mean elements at the same epoch.
///
/// # Returns
/// - [`RICState`] — position in km, velocity in km/s.
///
/// # Errors
/// Returns [`WasmError`] if the chief elements are invalid.
#[wasm_bindgen]
pub fn roe_to_ric(
    roe: QuasiNonsingularROE,
    chief_mean: MeanElements,
) -> Result<RICState, WasmError> {
    core_roe_to_ric(&roe, &chief_mean).map_err(WasmError::from)
}
