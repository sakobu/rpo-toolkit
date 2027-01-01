//! Mission report generation.

use rpo_core::mission::assess_safety;
use rpo_core::pipeline::{PipelineInput, PipelineOutput};

use crate::output::insights;
use crate::output::verdict::{determine_verdict, SafetyTier};

use super::helpers::{emit_alert_box, ReportContext};
use super::sections::{
    cola, configuration, eclipse, formation::write_formation_design_md, free_drift,
    recommendations, safety, schedule, summary, transfer, waypoints,
};

/// Generate a complete markdown report for the `mission` command.
#[must_use]
pub fn mission_to_markdown(
    output: &PipelineOutput,
    input: &PipelineInput,
    auto_drag: bool,
) -> String {
    let mut out = String::with_capacity(4096);

    let sc = input.base.config.safety.unwrap_or_default();
    let enrichment_active = output.starts_at_enriched_perch();

    // Summary block at top
    let vr = determine_verdict(output, &sc, None);
    summary::write_summary_block_mission(&mut out, &vr, output, &sc, None);

    // Alert box: surface COLA analytical miss warnings early
    let cola_target_km = input.base.cola.as_ref().map(|c| c.target_distance_km);
    let alert_insights: Vec<insights::Insight> = if let (Some(cola), Some(target_km)) =
        (&output.safety.cola, cola_target_km)
    {
        insights::cola_analytical_miss_insights(cola, target_km)
    } else {
        Vec::new()
    };
    let _ = emit_alert_box(&mut out, alert_insights);
    safety::write_failed_checks_section(&mut out, &output.safety.failures);

    let prop_label = configuration::propagator_label(input, output, auto_drag);
    configuration::write_configuration_section(&mut out, input, output, prop_label);

    transfer::write_transfer_section(&mut out, output, input);

    waypoints::write_waypoint_section(&mut out, output, input);

    schedule::write_maneuver_schedule(&mut out, output);

    if let Some(ref safety_metrics) = output.mission.safety {
        let assessment = assess_safety(safety_metrics, &sc);
        let outcome = safety::passive_safety_outcome(&assessment, enrichment_active, &vr);
        safety::write_safety_section(
            &mut out,
            safety_metrics,
            &sc,
            SafetyTier::Governing,
            outcome,
        );
    }

    // Covariance propagation is intentionally NOT rendered here. The mission
    // tier is a point-estimate report; a linear-Gaussian statistical prediction
    // needs the MC ensemble alongside to be trustworthy (the analytical
    // linearization can break down silently for large dispersions). The
    // covariance section lives in mc.md where empirical MC dispersion can
    // validate it side-by-side.

    if let Some(ref fd) = output.formation_design {
        write_formation_design_md(&mut out, fd);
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

    cola::write_cola_sections(&mut out, output, input, ReportContext::Mission);

    eclipse::write_eclipse_section(&mut out, output);

    recommendations::write_mission_recommendations(&mut out, output, input);

    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use rpo_nyx::pipeline::execute_mission;
    use std::path::PathBuf;

    fn examples_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .join("examples")
    }

    /// Load `examples/mission.json` and drive the real pipeline, returning
    /// the `(input, output)` tuple used by report-rendering tests.
    ///
    /// Mirrors the pattern in `mission_markdown_contains_expected_sections`.
    /// The default `examples/mission.json` does not enable enrichment, so
    /// `output.formation_design` is `None` on return.
    fn load_example_mission() -> (PipelineInput, PipelineOutput) {
        let input: PipelineInput = serde_json::from_str(
            &std::fs::read_to_string(examples_dir().join("mission.json")).unwrap(),
        )
        .unwrap();
        let output = execute_mission(&input).unwrap();
        (input, output)
    }

    #[test]
    fn perch_roe_heading_says_enriched_for_an_enriched_perch() {
        let md = render_mission_with_enrichment();
        assert!(md.contains("### Enriched Perch ROE"), "got:\n{md}");
        assert!(!md.contains("\n### Perch ROE\n"), "got:\n{md}");
    }

    /// The reconfiguration demo starts in proximity: asking for passive separation
    /// reports on the plan and leaves it alone.
    #[test]
    fn proximity_report_does_not_claim_an_enriched_perch() {
        let missions = examples_dir().join("../rpo-app/public/missions");
        let mut input: PipelineInput = serde_json::from_str(
            &std::fs::read_to_string(missions.join("reconfiguration.json")).unwrap(),
        )
        .unwrap();
        input.base.safety_requirements = Some(enrichment_requirements());
        let output = execute_mission(&input).unwrap();

        let md = mission_to_markdown(&output, &input, false);

        assert!(md.contains("### Deputy Start ROE"), "got:\n{md}");
        assert!(md.contains("| Status | NONE (deputy starts in proximity) |"), "got:\n{md}");
        assert!(md.contains("### Transit Safety"), "got:\n{md}");
        assert!(!md.contains("Perch ROE"), "got:\n{md}");
        assert!(!md.contains("V-bar perch geometry"), "got:\n{md}");
    }

    #[test]
    fn perch_roe_heading_stays_bare_when_formation_design_absent() {
        let (input, output) = load_example_mission();
        assert!(
            output.formation_design.is_none(),
            "baseline example must not enable enrichment",
        );

        let md = mission_to_markdown(&output, &input, false);

        assert!(
            md.contains("### Perch ROE"),
            "baseline heading stays when no enrichment; got:\n{md}",
        );
        assert!(
            !md.contains("### Enriched Perch ROE"),
            "must not claim enrichment when None; got:\n{md}",
        );
    }

    #[test]
    fn mission_markdown_says_why_a_safety_check_failed() {
        let (mut input, _) = load_example_mission();
        input.base.config.safety = Some(rpo_core::mission::SafetyConfig::default());
        let mut output = execute_mission(&input).unwrap();
        assert!(!mission_to_markdown(&output, &input, false).contains("Not Completed"));

        output.safety.poca = None;
        output.safety.failures = vec![rpo_core::pipeline::SafetyCheckFailure {
            check: rpo_core::pipeline::SafetyCheck::ClosestApproach,
            leg_index: 1,
            error_message: "no closed orbit".into(),
        }];
        let md = mission_to_markdown(&output, &input, false);

        assert!(md.contains("## Safety Checks Not Completed"), "{md}");
        assert!(md.contains("| closest approach search | 2 | no closed orbit |"), "{md}");
        assert!(md.contains("avoidance burns were not checked"), "{md}");
    }

    #[test]
    fn mission_markdown_names_avoidance_burns_that_could_not_be_checked() {
        let (input, mut output) = load_example_mission();
        output.safety.cola_unverified = Some(vec![rpo_core::mission::UnverifiedBurn {
            original_leg_index: 0,
            first_unchecked_leg_index: 1,
            error_message: "no closed orbit".into(),
        }]);
        let md = mission_to_markdown(&output, &input, false);
        assert!(md.contains("## COLA Burns Not Fully Checked"), "{md}");
        assert!(md.contains("| 1 | 2 | no closed orbit |"), "{md}");
    }

    #[test]
    fn mission_markdown_contains_expected_sections() {
        let input: PipelineInput =
            serde_json::from_str(
                &std::fs::read_to_string(examples_dir().join("mission.json")).unwrap(),
            )
            .unwrap();
        let output = execute_mission(&input).unwrap();
        let md = mission_to_markdown(&output, &input, false);

        assert!(md.contains("# Mission Summary"), "missing summary header");
        assert!(md.contains("**Verdict:"), "missing verdict");
        assert!(md.contains("## Transfer"), "missing transfer section");
        assert!(
            md.contains("## Waypoint Targeting"),
            "missing waypoint section",
        );
        assert!(md.contains("## Safety"), "missing safety section");
        assert!(md.contains("## Eclipse"), "missing eclipse section");
        // No duplicate summary: only `# Mission Summary` at the top, no `# Summary` at bottom
        let h1_count = md.lines().filter(|l| l.starts_with("# ")).count();
        assert_eq!(
            h1_count, 1,
            "expected exactly one H1 heading, got {h1_count}",
        );
        // Verify summary table has emoji status
        assert!(
            md.contains("\u{2705} PASS"),
            "missing pass emoji in summary table",
        );
        // Verify detailed safety uses text PASS/FAIL (not emoji)
        assert!(
            md.contains("| 3D distance | **PASS** |"),
            "missing text PASS in safety detail",
        );
    }

    // ── Report-wording regression tests ─────────────────────────────
    //
    // These lock the load-bearing phrasing produced by `mission.md`. Each
    // test asserts both the presence of the intended wording and the
    // absence of earlier phrasings so regressions in either direction
    // surface immediately.

    fn enrichment_requirements() -> rpo_core::mission::SafetyRequirements {
        rpo_core::mission::SafetyRequirements {
            min_separation_km: 0.100,
            coast_s: rpo_core::mission::formation::DEFAULT_COAST_S,
            alignment: rpo_core::mission::EiAlignment::default(),
        }
    }

    /// End-to-end render from `examples/mission.json` with enrichment
    /// enabled via `safety_requirements`. Returns the rendered markdown
    /// along with the input/output/propagator tuple for further assertions.
    fn render_mission_with_enrichment() -> String {
        let mut input: PipelineInput = serde_json::from_str(
            &std::fs::read_to_string(examples_dir().join("mission.json")).unwrap(),
        )
        .unwrap();
        input.base.safety_requirements = Some(enrichment_requirements());
        let output = execute_mission(&input).unwrap();
        mission_to_markdown(&output, &input, false)
    }

    /// Leg 3 of `examples/mission.json` passes inside the COLA target about
    /// 570 s in, before either burn location comes up. The report has to say
    /// so, not that no avoidance is needed.
    #[test]
    fn mission_report_says_when_no_avoidance_burn_was_found() {
        let (input, output) = load_example_mission();
        let md = mission_to_markdown(&output, &input, false);
        assert!(md.contains("No avoidance burn was found"), "got:\n{md}");
        assert!(md.contains("| 3 | no burn location comes up in time for the pass"), "got:\n{md}");
        assert!(!md.contains("No POCA violations requiring avoidance"), "got:\n{md}");
        assert!(!md.contains("(0 burns)"), "got:\n{md}");
    }

    #[test]
    fn mission_report_transit_safety_footnote_names_the_mechanism() {
        let md = render_mission_with_enrichment();
        assert!(
            md.contains("Guided waypoint targeting enforces RIC position and velocity at each waypoint"),
            "transit safety footnote must name the RIC-targeting mechanism; got:\n{md}"
        );
        assert!(
            !md.contains("FAIL results below are expected for guided operations"),
            "legacy 'FAIL expected' hand-wave must not return; got:\n{md}"
        );
    }

    #[test]
    fn mission_report_passive_safety_renders_shortfall_row_when_below_threshold() {
        let md = render_mission_with_enrichment();
        // V-bar perch geometry has zero e/i separation by construction — the
        // Passive Safety table must render a Shortfall row, never a negative
        // Margin row.
        assert!(
            md.contains("| Shortfall |"),
            "Passive Safety must render a Shortfall row for sub-threshold e/i; got:\n{md}"
        );
        assert!(
            !md.contains("| Margin | -"),
            "negative margins must render as Shortfall, not 'Margin | -X.X m'; got:\n{md}"
        );
    }

    #[test]
    fn mission_report_cola_callout_quotes_per_leg_values_without_leg_hedge() {
        // A burn that falls short of the 300 m target must fire the callout.
        let (input, mut output) = load_example_mission();
        output.safety.cola = Some(vec![rpo_core::mission::AvoidanceManeuver {
            epoch: hifitime::Epoch::from_gregorian_utc_at_midnight(2024, 1, 1),
            dv_ric_km_s: nalgebra::Vector3::new(0.0, 0.0001, 0.0),
            maneuver_location_rad: 0.0,
            post_avoidance_poca_km: 0.28,
            fuel_cost_km_s: 0.0001,
            correction_type: rpo_core::mission::CorrectionType::InPlane,
            leg_index: 2,
        }]);
        let md = mission_to_markdown(&output, &input, false);
        assert!(
            md.contains("Analytical COLA solver did not reach"),
            "COLA callout must fire on the leg-3 miss; got:\n{md}"
        );
        assert!(
            !md.contains("leg(s)"),
            "codegen hedge 'leg(s)' must not appear; got:\n{md}"
        );
        assert!(
            !md.contains("will compound this deficit"),
            "legacy 'will compound' forecast must not appear; got:\n{md}"
        );
        assert!(
            md.contains("run `validate` before relying on this burn"),
            "callout must point the operator at `validate`; got:\n{md}"
        );
    }
}
