//! Formation design enrichment: suggest, apply, accept, and per-waypoint enrichment.

use nalgebra::Vector3;
use serde::Serialize;
use tsify_next::Tsify;
use wasm_bindgen::prelude::*;

use rpo_core::elements::roe_to_ric::roe_to_ric as core_roe_to_ric;
use rpo_core::mission::formation::{EnrichedWaypoint, EnrichmentSuggestion, SafetyRequirements};
use rpo_core::pipeline::to_propagation_model;
use rpo_core::pipeline::types::{MissionInput, PipelineOutput, PropagatorChoice, TransferResult};
use rpo_core::types::{MeanElements, QuasiNonsingularROE, RICState};

use crate::error::WasmError;

/// Combined output from accepting waypoint enrichment.
///
/// Core functions take `&mut MissionInput` and `&mut TransferResult`;
/// WASM cannot pass mutable references across the boundary, so this
/// returns owned copies of all three values.
#[derive(Debug, Serialize, Tsify)]
#[tsify(into_wasm_abi)]
pub struct EnrichmentAcceptResult {
    /// Pipeline output from re-execution with enriched waypoint.
    pub output: PipelineOutput,
    /// Mutated pipeline input (waypoint ROE target updated).
    pub input: MissionInput,
    /// Mutated transfer result.
    pub transfer: TransferResult,
}

/// Check whether perch enrichment is available for this transfer + input.
///
/// # Arguments
///
/// * `transfer` — Pre-computed transfer result (classification + perch ROE).
/// * `input` — Full pipeline input (must include `safety_requirements` for enrichment).
///   The perch is designed for the dynamics in `input.propagator`.
///
/// Returns `Ok(None)` when safety requirements are not configured;
/// `Ok(Some(_))` on successful enrichment, or with
/// [`EnrichmentSuggestion::ProximityStart`] if the transfer has no Lambert leg and
/// so no perch; `Err(_)` on enrichment failure.
///
/// # Errors
///
/// Returns [`WasmError`] if perch enrichment fails.
#[wasm_bindgen]
pub fn suggest_enrichment(
    transfer: TransferResult,
    input: MissionInput,
) -> Result<Option<EnrichmentSuggestion>, WasmError> {
    let propagator = to_propagation_model(&input.propagator);
    rpo_core::pipeline::suggest_enrichment(&transfer, &input, &propagator).map_err(WasmError::from)
}

/// Apply a perch enrichment suggestion to the transfer result.
///
/// Re-solves the Lambert transfer so it arrives at the enriched safe perch.
/// Returns the updated transfer.
///
/// # Arguments
///
/// * `transfer` — Transfer result to enrich (consumed and returned aimed at the enriched perch).
/// * `suggestion` — Enrichment suggestion from [`suggest_enrichment`].
///
/// # Errors
///
/// Returns [`WasmError`] if no transfer reaches the enriched perch, or if the
/// mission starts in proximity and has no transfer.
#[wasm_bindgen]
pub fn apply_perch_enrichment(
    mut transfer: TransferResult,
    suggestion: EnrichmentSuggestion,
) -> Result<TransferResult, WasmError> {
    rpo_core::pipeline::apply_perch_enrichment(&mut transfer, &suggestion)
        .map_err(WasmError::from)?;
    Ok(transfer)
}

/// Accept enrichment for a specific waypoint and re-execute the mission.
///
/// Updates the waypoint's ROE target to the enriched values, then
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
pub fn accept_waypoint_enrichment(
    mut input: MissionInput,
    mut transfer: TransferResult,
    waypoint_index: usize,
    enriched_roe: QuasiNonsingularROE,
    chief_at_waypoint: MeanElements,
) -> Result<EnrichmentAcceptResult, WasmError> {
    let output = rpo_core::pipeline::accept_waypoint_enrichment(
        &mut input,
        &mut transfer,
        waypoint_index,
        &enriched_roe,
        &chief_at_waypoint,
    )
    .map_err(WasmError::from)?;
    Ok(EnrichmentAcceptResult {
        output,
        input,
        transfer,
    })
}

/// Compute a safe enriched waypoint for a single position.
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
pub fn enrich_waypoint(
    position_ric_km: JsValue,
    velocity_ric_km_s: JsValue,
    chief_mean: MeanElements,
    requirements: SafetyRequirements,
    propagator: PropagatorChoice,
) -> Result<EnrichedWaypoint, WasmError> {
    let pos: [f64; 3] = crate::error::deserialize_js(position_ric_km, "position_ric_km")?;
    let vel: Option<[f64; 3]> =
        crate::error::deserialize_js(velocity_ric_km_s, "velocity_ric_km_s")?;

    let pos_vec = Vector3::from(pos);
    let vel_vec = vel.map(Vector3::from);

    rpo_core::mission::formation::waypoint::enrich_waypoint(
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
/// through the states of both spacecraft. Turns the ROE of an enriched waypoint into the arrival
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
