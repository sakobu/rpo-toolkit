//! Full-physics validation handler — blocking, seconds to minutes.

use crate::error::ServerError;
use anise::prelude::Almanac;
use rpo_core::mission::types::{ValidationReport, WaypointMission};
use rpo_core::pipeline::convert::to_propagation_model;
use rpo_core::pipeline::types::PropagatorChoice;
use rpo_core::types::spacecraft::SpacecraftConfig;
use rpo_core::types::state::StateVector;
use rpo_nyx::nyx_bridge::build_full_physics_dynamics;
use rpo_nyx::run_control::RunControl;
use rpo_nyx::validation::{
    TransferLeg, ValidationConfig, ValidationPipelineCtx, validate_mission_nyx,
};
use std::sync::Arc;

/// Domain inputs for a validation job.
///
/// Groups the domain parameters needed by [`handle_validate`], keeping the
/// handler signature at 3 arguments (input + almanac + control).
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
}

/// Handle a `Validate` message on a blocking thread.
///
/// Reports progress to `control` and stops when it is cancelled.
/// Returns the validation report on success.
///
/// # Errors
///
/// - [`ServerError::Cancelled`] if the run is cancelled.
/// - [`ServerError::Validation`] if nyx full-physics validation fails (empty trajectory,
///   nyx bridge error, frame conversion failure).
pub(crate) fn handle_validate(
    input: &ValidateJobInput,
    almanac: &Arc<Almanac>,
    control: &RunControl<'_>,
) -> Result<ValidationReport, ServerError> {
    let config = ValidationConfig {
        samples_per_leg: input.samples_per_leg,
        chief_config: input.chief_config,
        deputy_config: input.deputy_config,
    };

    let dynamics = build_full_physics_dynamics(almanac)?;
    let propagator = to_propagation_model(&input.propagator);
    let pipeline = ValidationPipelineCtx {
        mission: &input.mission,
        propagator: &propagator,
        transfer: input.transfer.as_ref(),
        chief_initial: &input.chief_eci,
        deputy_initial: &input.deputy_eci,
        config: &config,
        almanac,
        dynamics: &dynamics,
        control: Some(control),
    };
    Ok(validate_mission_nyx(&pipeline)?)
}
