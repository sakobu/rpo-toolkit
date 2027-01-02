//! WASM binding for the full transfer-computation pipeline:
//! classify → Lambert → perch geometry → arc densification (+ optional passively safe perch).

use serde::Serialize;
use tsify_next::Tsify;
use wasm_bindgen::prelude::*;

use rpo_core::mission::formation::{PerchDesign, SafetyRequirements};
use rpo_core::pipeline::to_propagation_model;
use rpo_core::pipeline::types::{PropagatorChoice, TransferComputationInput, TransferResult};

use crate::error::WasmError;

/// Transfer and its perch design.
///
/// `perch_design` is always present. For a deputy already in proximity it is
/// [`PerchDesign::ProximityStart`]. Otherwise, when `safety_requirements` is omitted it
/// is [`PerchDesign::Nominal`] carrying the nominal perch ROE;
/// when supplied, the engine returns [`PerchDesign::PassivelySafe`] on
/// success or surfaces a [`crate::error::WasmErrorCode::Formation`] error
/// on failure.
#[derive(Debug, Serialize, Tsify)]
#[tsify(into_wasm_abi)]
pub struct ComputeTransferOutput {
    /// Transfer solution (classification + optional Lambert + perch states).
    pub transfer: TransferResult,
    /// Perch design outcome.
    pub perch_design: PerchDesign,
}

/// Compute a transfer and its perch design.
///
/// Thin pass-through to [`rpo_core::pipeline::compute_transfer_with_perch_design`];
/// the orchestration lives in `rpo-core` so CLI and tests can exercise the
/// same code path.
///
/// The perch is designed for the dynamics in `propagator`.
///
/// # Errors
///
/// Returns [`WasmError`] on classification, Lambert, propagation,
/// arc-densification, or perch-design failure.
#[wasm_bindgen]
pub fn compute_transfer_with_perch_design(
    input: TransferComputationInput,
    safety_requirements: Option<SafetyRequirements>,
    propagator: PropagatorChoice,
) -> Result<ComputeTransferOutput, WasmError> {
    let (transfer, perch_design) = rpo_core::pipeline::compute_transfer_with_perch_design(
        &input,
        safety_requirements.as_ref(),
        &to_propagation_model(&propagator),
    )
    .map_err(WasmError::from)?;
    Ok(ComputeTransferOutput {
        transfer,
        perch_design,
    })
}
