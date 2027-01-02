//! Mission execution and replanning from a pre-computed transfer.

use serde::Serialize;
use tsify_next::Tsify;
use wasm_bindgen::prelude::*;

use rpo_core::mission::types::WaypointMission;
use rpo_core::pipeline::types::{MissionInput, PipelineOutput, TransferResult};

use crate::error::WasmError;

/// Combined output returning both the pipeline output and the mutated transfer.
///
/// Core functions take `&mut TransferResult`; WASM cannot pass mutable
/// references across the boundary, so this returns owned copies of both.
#[derive(Debug, Serialize, Tsify)]
#[tsify(into_wasm_abi)]
pub struct MissionResult {
    /// Pipeline output (mission, safety, covariance, etc.).
    pub output: PipelineOutput,
    /// Transfer result (its perch is moved if a passively safe one is applied).
    pub transfer: TransferResult,
}

/// Execute a full mission from a pre-computed Lambert transfer.
///
/// # Arguments
///
/// * `transfer` — Pre-computed transfer result (classification + optional Lambert).
/// * `input` — Full pipeline input (waypoints, config, propagator choice).
///
/// # Errors
///
/// Returns [`WasmError`] on targeting, propagation, or covariance failure.
#[wasm_bindgen]
pub fn execute_mission_from_transfer(
    mut transfer: TransferResult,
    input: MissionInput,
) -> Result<MissionResult, WasmError> {
    let output =
        rpo_core::pipeline::execute_mission_from_transfer(&mut transfer, &input)
            .map_err(WasmError::from)?;
    Ok(MissionResult { output, transfer })
}

/// Re-execute a mission after modifying a waypoint.
///
/// Preserves converged legs before `modified_index` when a cached mission
/// is provided, avoiding redundant re-targeting.
///
/// # Arguments
///
/// * `transfer` — Pre-computed transfer result (classification + optional Lambert).
/// * `input` — Full pipeline input (waypoints, config, propagator choice).
/// * `modified_index` — Index of the modified waypoint triggering the re-plan.
/// * `cached_mission` — Previous mission result for incremental replanning.
///   `None` = full re-plan from scratch. `Some(m)` = reuse converged legs
///   before `modified_index`, only re-targeting from the modified waypoint onward.
///
/// # Invariants
///
/// - `modified_index` must be within the waypoint count of the input
///
/// # Errors
///
/// Returns [`WasmError`] on targeting or propagation failure.
#[wasm_bindgen]
pub fn replan_from_transfer(
    mut transfer: TransferResult,
    input: MissionInput,
    modified_index: usize,
    cached_mission: Option<WaypointMission>,
) -> Result<MissionResult, WasmError> {
    let output = rpo_core::pipeline::replan_from_transfer(
        &mut transfer,
        &input,
        modified_index,
        cached_mission,
    )
    .map_err(WasmError::from)?;
    Ok(MissionResult { output, transfer })
}
