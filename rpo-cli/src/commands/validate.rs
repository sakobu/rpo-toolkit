//! Porcelain: mission + Nyx high-fidelity validation.

use std::path::Path;

use rpo_core::mission::ValidationReport;
use rpo_core::pipeline::{compute_safety_analysis, PipelineOutput};
use rpo_nyx::nyx_bridge::build_full_physics_dynamics;
use rpo_nyx::validation::{
    validate_mission_nyx, TransferLeg, ValidationConfig, ValidationPipelineCtx,
};

use crate::cli::OutputMode;
use crate::error::CliError;
use crate::input::load_json;
use crate::output::io::{output_json, output_text, status};
use crate::output::overlays::{apply_overlays, OverlayFlags};
use crate::output::report::{self, ValidationContext};

use super::common::plan_with_physics;

/// Combined mission + validation output for JSON serialization.
///
/// Borrows both structs to avoid the deep clone that `serde_json::json!` would perform.
#[derive(serde::Serialize)]
struct ValidateReport<'a> {
    /// Analytical mission pipeline output.
    mission: &'a PipelineOutput,
    /// Nyx full-physics validation results.
    validation: &'a ValidationReport,
}

/// Run mission + nyx validation pipeline.
pub fn run(
    input_path: &Path,
    mode: OutputMode,
    output: Option<&Path>,
    samples_per_leg: u32,
    auto_drag: bool,
    flags: &OverlayFlags,
) -> Result<(), CliError> {
    let mut input = load_json(input_path, None)?;
    apply_overlays(&mut input, flags);

    let chief_config = input.chief_config.unwrap_or_default().resolve();
    let deputy_config = input.deputy_config.unwrap_or_default().resolve();

    let plan = plan_with_physics(&input, auto_drag, &chief_config, &deputy_config)?;

    let safety = compute_safety_analysis(
        &plan.wp_mission, &input.base.config, input.base.cola.as_ref(), &plan.propagator,
    );

    status!(
        plan.spinner,
        "Nyx validation ({samples_per_leg} samples/leg)..."
    );
    let val_config = ValidationConfig {
        samples_per_leg,
        chief_config,
        deputy_config,
    };

    let dynamics = build_full_physics_dynamics(&plan.almanac)?;
    let transfer_leg = plan.transfer.plan.transfer.clone().map(|transfer| TransferLeg {
        chief_departure: input.base.chief,
        transfer,
    });
    let pipeline = ValidationPipelineCtx {
        mission: &plan.wp_mission,
        propagator: &plan.propagator,
        transfer: transfer_leg.as_ref(),
        chief_initial: &plan.transfer.perch_chief,
        deputy_initial: &plan.transfer.perch_deputy,
        config: &val_config,
        almanac: &plan.almanac,
        dynamics: &dynamics,
        control: None,
    };
    let report = validate_mission_nyx(&pipeline)?;

    if let Some(s) = plan.spinner {
        s.finish_and_clear();
    }
    eprintln!("Validation complete.");

    let result = rpo_core::pipeline::build_output(
        rpo_core::pipeline::BuildOutputCtx {
            transfer: &plan.transfer,
            input: &input.base,
            propagator: &plan.propagator,
            auto_drag: plan.derived_drag,
            perch_design: plan.perch_design,
            safety,
            precomputed_covariance: None,
        },
        plan.wp_mission,
    )?;

    match mode {
        OutputMode::Json => {
            let combined = ValidateReport {
                mission: &result,
                validation: &report,
            };
            output_json(&combined, output)
        }
        OutputMode::Summary => {
            let ctx = ValidationContext {
                auto_drag,
                samples_per_leg,
            };
            let md = report::validation_to_markdown(&result, &input, &report, &ctx);
            output_text(&md, output)
        }
    }
}
