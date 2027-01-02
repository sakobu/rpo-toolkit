//! Validation report generation.

use std::fmt::Write;

use nalgebra::Vector3;
use rpo_core::mission::types::TransferValidation;
use rpo_core::mission::{assess_safety, ValidationReport};
use rpo_core::pipeline::{PipelineInput, PipelineOutput};

use crate::output::fmt::{fmt_m, fmt_m_s, KM_TO_M};
use crate::output::insights;
use crate::output::verdict::{determine_verdict, SafetyTier};

use super::helpers::{
    emit_alert_box, write_insights, ReportContext,
};
use super::sections::{
    cola, configuration, eclipse, formation::write_formation_design_condensed_md, free_drift,
    recommendations, safety, schedule, summary, transfer, waypoints,
};

/// Validation-specific parameters for markdown formatting.
pub struct ValidationContext {
    /// Whether drag was auto-derived from spacecraft properties.
    pub auto_drag: bool,
    /// Number of nyx sample points per leg.
    pub samples_per_leg: u32,
}

/// Generate a complete markdown report for the `validate` command.
#[must_use]
pub fn validation_to_markdown(
    output: &PipelineOutput,
    input: &PipelineInput,
    report: &ValidationReport,
    ctx: &ValidationContext,
) -> String {
    let mut out = String::with_capacity(8192);

    let sc = input.base.config.safety.unwrap_or_default();
    let passively_safe_perch = output.starts_at_passively_safe_perch();

    let vr = determine_verdict(output, &sc, Some(report));
    summary::write_summary_block_mission(&mut out, &vr, output, &sc, Some(report));

    // Compute insights once, then partition: top-of-report alert gets the most
    // urgent items, bottom insights list gets the rest. No insight is shown twice.
    let insight_lines = insights::validation_insights(report, &sc);
    let bottom_items = emit_alert_box(&mut out, insight_lines.clone());
    safety::write_failed_checks_section(&mut out, &output.safety.failures);

    let prop_label = configuration::propagator_label(input, output, ctx.auto_drag);
    configuration::write_configuration_section(&mut out, input, output, prop_label);
    let _ = writeln!(
        out,
        "> \u{0394}v values below reflect the analytical targeting plan ({prop_label}). \
         Nyx full-physics validation governs safety margins \u{2014} \
         it does not recompute maneuvers.\n",
    );

    transfer::write_transfer_section(&mut out, output, input);

    waypoints::write_waypoint_section(&mut out, output, input);

    schedule::write_maneuver_schedule(&mut out, output, schedule::ScheduleVariant::Mission);

    if let Some(ref safety_metrics) = output.mission.safety {
        let assessment = assess_safety(safety_metrics, &sc);
        let outcome = safety::passive_safety_outcome(&assessment, passively_safe_perch, &vr);
        safety::write_safety_section(
            &mut out,
            safety_metrics,
            &sc,
            SafetyTier::Baseline,
            outcome,
        );
    }

    if let Some(ref fd) = output.formation_design {
        write_formation_design_condensed_md(&mut out, fd);
    }

    if let Some(ref poca) = output.safety.poca {
        free_drift::write_poca_section(&mut out, "Closest Approach", poca);
    }

    if let Some(ref fd) = output.safety.free_drift {
        free_drift::write_free_drift_section(&mut out, fd, &sc);
    }

    if let Some(ref fd_poca) = output.safety.free_drift_poca {
        free_drift::write_poca_section(
            &mut out,
            "Free-Drift Closest Approach",
            fd_poca,
        );
    }

    cola::write_cola_sections(&mut out, output, ReportContext::Validate);

    eclipse::write_eclipse_section(&mut out, output);
    write_validation_section(
        &mut out,
        output,
        input,
        report,
        ctx.samples_per_leg,
    );

    // Covariance propagation is intentionally NOT rendered in validate.md.
    // The validate tier's central claim is "analytical is non-conservative vs
    // Nyx" (see the Safety Comparison and bias callouts). Rendering an
    // analytical-STM covariance prediction in a report that just finished
    // telling the reader not to trust the analytical STM is a category
    // mismatch. The covariance section lives only in mc.md.

    // Bottom insights: items NOT already surfaced in the alert box.
    // Recommendations get the full list so they can reason about every finding.
    write_insights(&mut out, &bottom_items);

    recommendations::write_validate_recommendations(&mut out, output, report);

    out
}

// ── Validation-only section ─────────────────────────────────────────

/// Write the Nyx validation section (position error, per-leg error, spacecraft, safety comparison, COLA detail, eclipse).
fn write_validation_section(
    out: &mut String,
    output: &PipelineOutput,
    input: &PipelineInput,
    report: &ValidationReport,
    samples_per_leg: u32,
) {
    let _ = writeln!(
        out,
        "## Nyx Validation ({samples_per_leg} samples/leg)\n",
    );

    if let Some(ref transfer) = report.transfer {
        write_transfer_arrival(out, transfer);
    }

    // Position error
    let _ = writeln!(out, "### Position Error (Analytical vs Nyx Full-Physics)\n");
    let _ = writeln!(out, "| Metric | Value |");
    let _ = writeln!(out, "| --- | --- |");
    let _ = writeln!(
        out,
        "| Max | {} |",
        fmt_m(report.max_position_error_km, 1),
    );
    let _ = writeln!(
        out,
        "| Mean | {} |",
        fmt_m(report.mean_position_error_km, 1),
    );
    let _ = writeln!(
        out,
        "| RMS | {} |",
        fmt_m(report.rms_position_error_km, 1),
    );
    let _ = writeln!(
        out,
        "| Max velocity error | {} |",
        fmt_m_s(report.max_velocity_error_km_s, 3),
    );
    let _ = writeln!(out);

    // Per-leg error from pre-computed summaries
    if !report.leg_summaries.is_empty() {
        let _ = writeln!(out, "### Per-Leg Position Error\n");
        let _ = writeln!(out, "| Leg | Max (m) | Mean (m) | RMS (m) |");
        let _ = writeln!(out, "| --- | --- | --- | --- |");
        for (i, summary) in report.leg_summaries.iter().enumerate() {
            if summary.num_points > 0 {
                let _ = writeln!(
                    out,
                    "| {} | {:.1} | {:.1} | {:.1} |",
                    i + 1,
                    summary.max_position_error_km * KM_TO_M,
                    summary.mean_position_error_km * KM_TO_M,
                    summary.rms_position_error_km * KM_TO_M,
                );
            }
        }
        let _ = writeln!(out);
    }

    // Spacecraft
    let _ = writeln!(out, "### Spacecraft\n");
    let _ = writeln!(out, "| Property | Chief | Deputy |");
    let _ = writeln!(out, "| --- | --- | --- |");
    let _ = writeln!(
        out,
        "| Mass | {:.0} kg | {:.0} kg |",
        report.chief_config.dry_mass_kg, report.deputy_config.dry_mass_kg,
    );
    let _ = writeln!(
        out,
        "| Drag area | {:.2} m\u{00b2} | {:.2} m\u{00b2} |",
        report.chief_config.drag_area_m2, report.deputy_config.drag_area_m2,
    );
    let _ = writeln!(
        out,
        "| Cd | {:.1} | {:.1} |",
        report.chief_config.coeff_drag, report.deputy_config.coeff_drag,
    );
    let _ = writeln!(out);

    // Safety comparison
    safety::write_safety_comparison(out, report, &input.base.config);

    // COLA validation detail (post-validation section, before eclipse)
    cola::write_cola_validation_detail(out, report);

    // Eclipse validation
    if let Some(ref ev) = report.eclipse_validation {
        eclipse::write_eclipse_validation(out, ev, output);
    }
}

/// Write how close the far-field transfer came to the planned perch.
fn write_transfer_arrival(out: &mut String, transfer: &TransferValidation) {
    let _ = writeln!(out, "### Transfer Arrival (Plan vs Nyx Full-Physics)\n");
    match transfer {
        TransferValidation::Flown {
            planned_position_ric_km,
            flown_position_ric_km,
            position_error_km,
            velocity_error_km_s,
        } => {
            let ric = |p: &Vector3<f64>| format!("[{:.3}, {:.3}, {:.3}] km", p.x, p.y, p.z);
            let _ = writeln!(out, "| Metric | Value |");
            let _ = writeln!(out, "| --- | --- |");
            let _ = writeln!(out, "| Position error | {} |", fmt_m(*position_error_km, 1));
            let _ = writeln!(out, "| Velocity error | {} |", fmt_m_s(*velocity_error_km_s, 3));
            let _ = writeln!(out, "| Planned position (RIC) | {} |", ric(planned_position_ric_km));
            let _ = writeln!(out, "| Flown position (RIC) | {} |", ric(flown_position_ric_km));
            let _ = writeln!(
                out,
                "\n> The legs below start from the planned perch and do not include this error.\n",
            );
        }
        TransferValidation::NotFlown { min_altitude_km } => {
            let _ = writeln!(
                out,
                "The transfer was not flown: its lowest altitude is {min_altitude_km:.0} km.\n",
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rpo_core::mission::{
        MissionConfig, OperationalSafety, PassiveSafety, SafetyConfig, SafetyMetrics,
        ValidationReport,
    };
    use rpo_nyx::pipeline::execute_mission;
    use std::path::PathBuf;

    #[test]
    fn transfer_arrival_reports_error_or_reason() {
        let mut flown = String::new();
        write_transfer_arrival(
            &mut flown,
            &TransferValidation::Flown {
                planned_position_ric_km: Vector3::new(0.0, 5.0, 0.0),
                flown_position_ric_km: Vector3::new(0.03, 4.9, -0.006),
                position_error_km: 0.1046,
                velocity_error_km_s: 1.2e-4,
            },
        );
        assert!(flown.contains("| Position error | 104.6 m |"), "{flown}");
        assert!(flown.contains("[0.030, 4.900, -0.006] km"), "{flown}");

        let mut skipped = String::new();
        write_transfer_arrival(
            &mut skipped,
            &TransferValidation::NotFlown { min_altitude_km: -1046.4 },
        );
        assert!(skipped.contains("lowest altitude is -1046 km"), "{skipped}");
    }

    fn examples_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .join("examples")
    }

    /// Build a minimal [`SafetyMetrics`] with only the fields exercised by
    /// `write_safety_comparison`: 3D distance and e/i separation.
    fn make_safety(min_3d_km: f64, min_ei_km: f64) -> SafetyMetrics {
        SafetyMetrics {
            operational: OperationalSafety {
                min_rc_separation_km: 0.0,
                min_distance_3d_km: min_3d_km,
                min_rc_leg_index: 0,
                min_rc_elapsed_s: 0.0,
                min_rc_ric_position_km: Vector3::zeros(),
                min_3d_leg_index: 0,
                min_3d_elapsed_s: 0.0,
                min_3d_ric_position_km: Vector3::zeros(),
            },
            passive: PassiveSafety {
                min_ei_separation_km: min_ei_km,
                de_magnitude: 0.0,
                di_magnitude: 0.0,
                ei_phase_angle_rad: 0.0,
            },
        }
    }

    /// Build a synthetic [`ValidationReport`] with these 3D distances.
    fn validation_report_with_distances(
        analytical_3d_km: f64,
        numerical_3d_km: f64,
    ) -> ValidationReport {
        ValidationReport {
            transfer: None,
            leg_points: vec![],
            max_position_error_km: 0.1,
            mean_position_error_km: 0.05,
            rms_position_error_km: 0.07,
            max_velocity_error_km_s: 0.001,
            analytical_safety: Some(make_safety(analytical_3d_km, 0.170)),
            numerical_safety: make_safety(numerical_3d_km, 0.170),
            chief_config: rpo_core::types::SpacecraftConfig::CUBESAT_6U,
            deputy_config: rpo_core::types::SpacecraftConfig::CUBESAT_6U,
            eclipse_validation: None,
            cola_effectiveness: vec![],
            leg_summaries: vec![],
        }
    }

    /// Mission config with a safety block whose thresholds match
    /// `insights::tests::default_config` so the two test suites stay in sync.
    fn mission_config_with_safety() -> MissionConfig {
        MissionConfig {
            safety: Some(SafetyConfig {
                min_distance_3d_km: 0.050,
                min_ei_separation_km: 0.100,
            }),
            ..MissionConfig::default()
        }
    }

    #[test]
    fn safety_comparison_shows_absolute_delta_and_ratio() {
        // 200 m analytical, 100 m Nyx: 100 m apart, ratio 2.0
        let report = validation_report_with_distances(0.200, 0.100);
        let config = mission_config_with_safety();

        let mut md = String::new();
        safety::write_safety_comparison(&mut md, &report, &config);

        assert!(
            md.contains("vs 100 m Nyx (+100 m"),
            "expected plain 'Nyx' label with absolute delta, got:\n{md}",
        );
        assert!(
            md.contains("~2.0"),
            "expected '~2.0×' ratio, got:\n{md}",
        );
    }

    /// Build a synthetic [`ValidationReport`] with a tight-margin geometry:
    /// analytical 188 m 3D, Nyx 71 m 3D, against a 50 m keep-out. When
    /// `cola_miss` is true, adds a COLA that falls short of its target, so the
    /// `(AT MARGIN)` qualifier and the insight fire.
    fn synthetic_validation_report(tight_margin: bool, cola_miss: bool) -> ValidationReport {
        let nyx_3d_km = if tight_margin { 0.071 } else { 0.150 };
        let cola_effectiveness = if cola_miss {
            vec![rpo_core::mission::ColaEffectivenessEntry {
                leg_index: 2,
                planned_poca_km: 0.3,
                flown_poca_km: 0.122,
                target_distance_km: 0.3,
            }]
        } else {
            vec![]
        };
        ValidationReport {
            transfer: None,
            leg_points: vec![],
            max_position_error_km: 0.300,
            mean_position_error_km: 0.170,
            rms_position_error_km: 0.181,
            max_velocity_error_km_s: 0.0003,
            analytical_safety: Some(make_safety(0.188, 0.002)),
            numerical_safety: make_safety(nyx_3d_km, 0.018),
            chief_config: rpo_core::types::SpacecraftConfig::CUBESAT_6U,
            deputy_config: rpo_core::types::SpacecraftConfig::CUBESAT_6U,
            eclipse_validation: None,
            cola_effectiveness,
            leg_summaries: vec![],
        }
    }

    /// Load `examples/mission.json` with a passively safe perch so that the
    /// `(AT MARGIN)` verdict qualifier path is reachable (the qualifier only
    /// downgrades from `OperationallyFeasible`, which in turn requires
    /// a passively safe perch when e/i fails).
    fn load_example_mission_with_passive_safety() -> (PipelineInput, PipelineOutput) {
        let mut input: PipelineInput = serde_json::from_str(
            &std::fs::read_to_string(examples_dir().join("mission.json")).unwrap(),
        )
        .unwrap();
        input.base.safety_requirements = Some(rpo_core::mission::SafetyRequirements {
            min_separation_km: 0.100,
            coast_s: rpo_core::mission::formation::DEFAULT_COAST_S,
            alignment: rpo_core::mission::EiAlignment::default(),
        });
        let output = execute_mission(&input).unwrap();
        (input, output)
    }

    #[test]
    fn validate_report_says_why_a_safety_check_failed() {
        let (input, mut output) = load_example_mission_with_passive_safety();
        output.safety.failures = vec![rpo_core::pipeline::SafetyCheckFailure {
            check: rpo_core::pipeline::SafetyCheck::FreeDrift,
            leg_index: 0,
            error_message: "no closed orbit".into(),
        }];
        let report = synthetic_validation_report(/* tight */ true, /* cola_miss */ true);
        let ctx = ValidationContext { auto_drag: true, samples_per_leg: 50 };
        let md = validation_to_markdown(&output, &input, &report, &ctx);
        assert!(md.contains("**Verdict: CAUTION**"), "{md}");
        assert!(md.contains("| free-drift analysis | 1 | no closed orbit |"), "{md}");
    }

    #[test]
    fn validate_report_emits_at_margin_qualifier_on_tight_margin_and_cola_miss() {
        let (input, output) = load_example_mission_with_passive_safety();
        let report = synthetic_validation_report(/* tight */ true, /* cola_miss */ true);
        let ctx = ValidationContext {
            auto_drag: true,
            samples_per_leg: 50,
        };
        let md = validation_to_markdown(&output, &input, &report, &ctx);

        assert!(
            md.contains("OPERATIONALLY FEASIBLE (AT MARGIN)"),
            "verdict must carry '(AT MARGIN)' qualifier; got:\n{md}"
        );
        assert!(md.contains("| 3 | 300 | 300.0 | 122.0 | \u{274c} |"), "{md}");
        assert!(md.contains("raise the COLA target distance"), "{md}");
    }

    #[test]
    fn validate_report_safety_comparison_uses_absolute_delta_and_ratio() {
        let (input, output) = load_example_mission_with_passive_safety();
        let report = synthetic_validation_report(/* tight */ true, /* cola_miss */ false);
        let ctx = ValidationContext {
            auto_drag: true,
            samples_per_leg: 50,
        };
        let md = validation_to_markdown(&output, &input, &report, &ctx);

        // 188 analytical - 71 Nyx = 117 m delta, 188/71 ≈ 2.6×.
        assert!(
            md.contains("+117 m"),
            "annotation must show '+117 m' absolute delta; got:\n{md}"
        );
        assert!(
            md.contains("~2.6"),
            "annotation must show '~2.6×' ratio; got:\n{md}"
        );
        assert!(
            !md.contains("Numerical margin >"),
            "legacy '>10% smaller' footnote must not return; got:\n{md}"
        );
        assert!(
            !md.contains("Numerical margin ("),
            "legacy 'Numerical margin (...× threshold) governs' phrasing must not return; got:\n{md}"
        );
    }

}
