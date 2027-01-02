//! Monte Carlo ensemble handler — blocking, minutes to hours.

use crate::error::ServerError;
use anise::prelude::Almanac;
use rpo_core::mission::config::MissionConfig;
use rpo_core::mission::monte_carlo::types::{MonteCarloConfig, MonteCarloReport};
use rpo_core::mission::types::WaypointMission;
use rpo_core::pipeline::convert::to_propagation_model;
use rpo_core::pipeline::types::PropagatorChoice;
use rpo_core::propagation::covariance::types::MissionCovarianceReport;
use rpo_core::propagation::{DragConfig, PropagationModel};
use rpo_core::types::spacecraft::SpacecraftConfig;
use rpo_core::types::state::StateVector;
use rpo_nyx::monte_carlo::{run_monte_carlo, MonteCarloInput};
use rpo_nyx::run_control::RunControl;
use std::sync::Arc;

/// Domain inputs for a Monte Carlo ensemble job.
///
/// Groups the 10 domain parameters needed by [`handle_mc`], keeping the
/// handler signature at 3 arguments (input + almanac + control).
pub(crate) struct McJobInput<'a> {
    /// Nominal mission plan (reference for dispersions).
    pub mission: &'a WaypointMission,
    /// Chief ECI state at mission start.
    pub chief_eci: &'a StateVector,
    /// Deputy ECI state at mission start.
    pub deputy_eci: &'a StateVector,
    /// Chief spacecraft physical properties.
    pub chief_config: &'a SpacecraftConfig,
    /// Deputy spacecraft physical properties.
    pub deputy_config: &'a SpacecraftConfig,
    /// Mission targeting configuration (its targeting settings drive closed-loop re-planning).
    pub mission_config: &'a MissionConfig,
    /// Propagator selection (J2 or J2+Drag).
    pub propagator_choice: PropagatorChoice,
    /// Optional drag config override (replaces the config embedded in
    /// `PropagatorChoice::J2Drag` when present, e.g., freshly extracted
    /// via `ExtractDrag`).
    pub drag_config: Option<DragConfig>,
    /// Monte Carlo configuration (samples, dispersions, mode, seed).
    pub mc_config: &'a MonteCarloConfig,
    /// Optional covariance predictions for cross-check.
    pub covariance_report: Option<&'a MissionCovarianceReport>,
}

/// Handle a `RunMc` message on a blocking thread.
///
/// Resolves `PropagatorChoice` → `PropagationModel`, constructs `MonteCarloInput`,
/// and delegates to `rpo_nyx::monte_carlo::run_monte_carlo()`.
///
/// Reports progress to `control` and stops when it is cancelled.
///
/// # Errors
///
/// - [`ServerError::Cancelled`] if the run is cancelled.
/// - [`ServerError::MonteCarlo`] if the ensemble fails (zero samples, all samples
///   failed, nyx bridge error).
pub(crate) fn handle_mc(
    input: &McJobInput<'_>,
    almanac: &Arc<Almanac>,
    control: &RunControl<'_>,
) -> Result<MonteCarloReport, ServerError> {
    // Resolve PropagatorChoice → PropagationModel, applying drag override if present.
    let propagator = resolve_propagation_model(&input.propagator_choice, input.drag_config.as_ref());

    let mc_input = MonteCarloInput {
        nominal_mission: input.mission,
        initial_chief: input.chief_eci,
        initial_deputy: input.deputy_eci,
        config: input.mc_config,
        mission_config: input.mission_config,
        chief_config: input.chief_config,
        deputy_config: input.deputy_config,
        propagator: &propagator,
        almanac,
        covariance_report: input.covariance_report,
        control: Some(control),
    };

    Ok(run_monte_carlo(&mc_input)?)
}

/// Resolve `PropagatorChoice` to `PropagationModel`, applying an optional drag override.
///
/// Delegates base conversion to [`rpo_core::pipeline::convert::to_propagation_model`],
/// then replaces the drag config when `drag_override` is `Some` (e.g., freshly
/// extracted via `ExtractDrag`).
fn resolve_propagation_model(
    choice: &PropagatorChoice,
    drag_override: Option<&DragConfig>,
) -> PropagationModel {
    let base = to_propagation_model(choice);
    match (base, drag_override) {
        (PropagationModel::J2DragStm { .. }, Some(drag)) => {
            PropagationModel::J2DragStm { drag: drag.clone() }
        }
        (model, _) => model,
    }
}
