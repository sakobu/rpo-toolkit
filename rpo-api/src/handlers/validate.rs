//! Full-physics validation handler — blocking, seconds to minutes.

use crate::error::ServerError;
use crate::protocol::{ProgressPhase, PROGRESS_COMPLETE, PROGRESS_EXECUTING, PROGRESS_START};
use anise::prelude::Almanac;
use rpo_core::mission::types::{ValidationReport, WaypointMission};
use rpo_core::pipeline::convert::to_propagation_model;
use rpo_core::pipeline::types::PropagatorChoice;
use rpo_core::types::spacecraft::SpacecraftConfig;
use rpo_core::types::state::StateVector;
use rpo_nyx::nyx_bridge::build_full_physics_dynamics;
use rpo_nyx::validation::{
    ColaBurn, ColaValidationInput, TransferLeg, ValidationConfig, ValidationPipelineCtx,
    validate_mission_nyx,
};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use tokio::sync::mpsc;

use super::send_progress;

/// Domain inputs for a validation job.
///
/// Groups the domain parameters needed by [`handle_validate`], keeping the
/// handler signature at 4 arguments (input + almanac + progress + cancel).
pub(crate) struct ValidateJobInput {
    /// Analytical mission to validate against nyx full-physics propagation.
    pub mission: WaypointMission,
    /// Propagator the mission was planned with.
    pub propagator: PropagatorChoice,
    /// Far-field transfer that leads to the mission start.
    pub transfer: Option<TransferLeg>,
    /// Chief ECI state at mission start.
    pub chief_eci: StateVector,
    /// Deputy ECI state at mission start.
    pub deputy_eci: StateVector,
    /// Chief spacecraft physical properties.
    pub chief_config: SpacecraftConfig,
    /// Deputy spacecraft physical properties.
    pub deputy_config: SpacecraftConfig,
    /// Intermediate comparison samples per leg.
    pub samples_per_leg: u32,
    /// Optional COLA avoidance burns to inject during nyx propagation.
    pub cola_burns: Vec<ColaBurn>,
    /// Analytical COLA avoidance maneuvers for effectiveness comparison.
    pub analytical_cola: Vec<rpo_core::mission::AvoidanceManeuver>,
    /// Target COLA separation threshold (km) from `ColaConfig`.
    pub cola_target_distance_km: Option<f64>,
}

/// Handle a `Validate` message on a blocking thread.
///
/// Sends progress updates via `progress_tx` and checks `cancel` between phases.
/// Returns the validation report on success.
///
/// # Errors
///
/// - [`ServerError::Cancelled`] if the cancel flag is set before validation starts.
/// - [`ServerError::Validation`] if nyx full-physics validation fails (empty trajectory,
///   nyx bridge error, frame conversion failure, COLA epoch out of bounds).
pub(crate) fn handle_validate(
    input: ValidateJobInput,
    almanac: &Arc<Almanac>,
    progress_tx: &mpsc::Sender<crate::protocol::ProgressUpdate>,
    cancel: &Arc<AtomicBool>,
) -> Result<ValidationReport, ServerError> {
    send_progress(progress_tx, ProgressPhase::Validate, "Starting validation...", PROGRESS_START);

    if cancel.load(Ordering::Relaxed) {
        return Err(ServerError::Cancelled);
    }

    let cola_input = ColaValidationInput {
        burns: input.cola_burns,
        analytical_maneuvers: input.analytical_cola,
        target_distance_km: input.cola_target_distance_km,
    };

    let config = ValidationConfig {
        samples_per_leg: input.samples_per_leg,
        chief_config: input.chief_config,
        deputy_config: input.deputy_config,
    };

    send_progress(progress_tx, ProgressPhase::Validate, "Running nyx validation...", PROGRESS_EXECUTING);

    let dynamics = build_full_physics_dynamics(almanac)?;
    let propagator = to_propagation_model(&input.propagator);
    let pipeline = ValidationPipelineCtx {
        mission: &input.mission,
        propagator: &propagator,
        transfer: input.transfer.as_ref(),
        chief_initial: &input.chief_eci,
        deputy_initial: &input.deputy_eci,
        config: &config,
        cola: &cola_input,
        almanac,
        dynamics: &dynamics,
    };
    let report = validate_mission_nyx(&pipeline)?;

    send_progress(progress_tx, ProgressPhase::Validate, "Validation complete", PROGRESS_COMPLETE);

    Ok(report)
}
