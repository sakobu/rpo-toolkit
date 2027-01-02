//! Mission report generation.

use rpo_core::mission::assess_safety;
use rpo_core::pipeline::{PipelineInput, PipelineOutput};

use crate::output::verdict::{determine_verdict, SafetyTier};

use super::helpers::ReportContext;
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
    let passively_safe_perch = output.starts_at_passively_safe_perch();

    // Summary block at top
    let vr = determine_verdict(output, &sc, None);
    summary::write_summary_block_mission(&mut out, &vr, output, &sc, None);

    safety::write_failed_checks_section(&mut out, &output.safety.failures);

    let prop_label = configuration::propagator_label(input, output, auto_drag);
    configuration::write_configuration_section(&mut out, input, output, prop_label);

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

    cola::write_cola_sections(&mut out, output, ReportContext::Mission);

    eclipse::write_eclipse_section(&mut out, output);

    recommendations::write_mission_recommendations(&mut out, output);

    out
}

#[cfg(test)]
mod tests {
    use super::super::helpers::test_missions::keep_out;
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
    /// The default `examples/mission.json` does not ask for passive safety, so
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
    fn perch_roe_heading_says_passively_safe_with_its_numbers() {
        let md = render_mission_with_passive_safety();
        assert!(md.contains("### Passively Safe Perch ROE (100.0 m for 1d 00h of free drift)\n"), "got:\n{md}");
        assert!(!md.contains("\n### Perch ROE\n"), "got:\n{md}");
    }

    /// The reconfiguration demo starts in proximity: asking for passive separation
    /// reports on the plan and leaves it alone.
    #[test]
    fn proximity_report_does_not_claim_a_passively_safe_perch() {
        let missions = examples_dir().join("../rpo-app/public/missions");
        let mut input: PipelineInput = serde_json::from_str(
            &std::fs::read_to_string(missions.join("reconfiguration.json")).unwrap(),
        )
        .unwrap();
        input.base.safety_requirements = Some(passive_safety_requirements());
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
            "the example must not ask for passive safety",
        );

        let md = mission_to_markdown(&output, &input, false);

        assert!(
            md.contains("### Perch ROE"),
            "heading stays bare for a nominal perch; got:\n{md}",
        );
        assert!(
            !md.contains("Passively Safe Perch"),
            "must not claim a passively safe perch; got:\n{md}",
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

    fn passive_safety_requirements() -> rpo_core::mission::SafetyRequirements {
        rpo_core::mission::SafetyRequirements {
            min_separation_km: 0.100,
            coast_s: rpo_core::mission::formation::DEFAULT_COAST_S,
            alignment: rpo_core::mission::EiAlignment::default(),
        }
    }

    /// End-to-end render from `examples/mission.json` with a passively safe
    /// perch, asked for via `safety_requirements`. Returns the rendered markdown
    /// along with the input/output/propagator tuple for further assertions.
    fn render_mission_with_passive_safety() -> String {
        let mut input: PipelineInput = serde_json::from_str(
            &std::fs::read_to_string(examples_dir().join("mission.json")).unwrap(),
        )
        .unwrap();
        input.base.safety_requirements = Some(passive_safety_requirements());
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
        assert!(md.contains("### No COLA Found"), "got:\n{md}");
        assert!(md.contains("| 3 | no burn location comes up in time for the pass"), "got:\n{md}");
        assert!(md.contains("No COLA was found for a pass on leg 3"), "got:\n{md}");
        assert!(!md.contains("### In the Plan"), "got:\n{md}");
    }

    #[test]
    fn mission_report_transit_safety_footnote_names_the_mechanism() {
        let md = render_mission_with_passive_safety();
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
        let md = render_mission_with_passive_safety();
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
    fn mission_report_suggests_a_cola_without_counting_it() {
        let (input, output) = keep_out(false);
        let md = mission_to_markdown(&output, &input, false);
        assert!(md.contains("### Suggested, Not in the Plan"), "got:\n{md}");
        assert!(md.contains("Accept the COLA on leg 2 with `--apply-cola`"), "got:\n{md}");
        assert!(!md.contains("COLA (L2)"), "not a burn of the plan; got:\n{md}");
        assert!(!md.contains("included in the totals"), "got:\n{md}");
    }

    #[test]
    fn mission_report_lists_both_burns_of_an_accepted_cola() {
        let (input, output) = keep_out(true);
        let md = mission_to_markdown(&output, &input, false);
        assert!(md.contains("### In the Plan"), "got:\n{md}");
        assert!(md.contains("No leg passes inside the COLA target distance."), "got:\n{md}");
        assert!(md.contains("COLA on 1 leg: +0.43 m/s, included in the totals"), "got:\n{md}");
        // In the order they are flown.
        let rows: Vec<usize> = ["| WP2 dep |", "| COLA (L2) |", "| Rejoin (L2) |", "| WP2 arr |"]
            .iter()
            .map(|row| md.find(row).unwrap_or_else(|| panic!("{row} missing:\n{md}")))
            .collect();
        assert!(rows.is_sorted(), "got:\n{md}");
    }
}
