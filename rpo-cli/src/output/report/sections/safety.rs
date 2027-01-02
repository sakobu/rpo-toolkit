//! Safety section writers (operational, passive, and safety comparison).

use std::fmt::Write;

use rpo_core::mission::{
    assess_safety, RcContext, SafetyAssessment, SafetyConfig, SafetyMetrics, ValidationReport,
};

use rpo_core::pipeline::SafetyCheckFailure;

use crate::output::fmt::{fmt_m, fmt_ric_position, oxford_join, KM_TO_M};
use crate::output::thresholds::{insight as insight_thresh, safety as safety_thresh};
use crate::output::verdict::{
    analytical_overestimate, margin_or_shortfall_row, margin_ratio, safety_check_label,
    SafetyTier, VerdictResult,
};

/// List the safety checks that have no result and why. Writes nothing if all ran.
pub(crate) fn write_failed_checks_section(out: &mut String, failures: &[SafetyCheckFailure]) {
    if failures.is_empty() {
        return;
    }
    let _ = writeln!(out, "## Safety Checks Not Completed\n");
    let _ = writeln!(out, "| Check | Leg | Reason |");
    let _ = writeln!(out, "| --- | --- | --- |");
    for failure in failures {
        let _ = writeln!(
            out,
            "| {} | {} | {} |",
            safety_check_label(failure.check),
            failure.leg_index + 1,
            failure.error_message,
        );
    }
    let _ = writeln!(out);
}

/// How to render the overall passive safety result.
///
/// Determined from the verdict + perch design before entering the safety
/// section. Replaces two interdependent boolean flags (`passively_safe_perch`,
/// `verdict_feasible`) with an explicit enum per Codebase "enums over boolean
/// flags" rule.
#[derive(Debug, Clone, Copy)]
pub(crate) enum PassiveSafetyOutcome {
    /// All safety checks pass (e/i included).
    Pass,
    /// 3D distance governs; e/i is advisory (passively safe perch, verdict feasible).
    AdvisoryEi,
    /// Safety checks fail.
    Fail,
}

/// Render a list of 1-based leg numbers with correct grammar and Oxford
/// commas. Single-element variant is singular (`"leg 3"`); multi-element
/// variants are plural (`"legs 2 and 3"`, `"legs 1, 2, and 3"`).
///
/// Delegates the Oxford-comma join to
/// [`crate::output::fmt::oxford_join`] so this renderer stays in sync
/// with the verdict-reason leg enumeration in `verdict.rs`.
pub(crate) fn format_leg_list(legs: &[usize]) -> String {
    match legs {
        [] => String::new(),
        [single] => format!("leg {single}"),
        multi => {
            let numbers: Vec<String> = multi.iter().map(ToString::to_string).collect();
            format!("legs {}", oxford_join(&numbers))
        }
    }
}

/// Determine the passive safety rendering outcome from the assessment and context.
pub(crate) fn passive_safety_outcome(
    assessment: &SafetyAssessment,
    passively_safe_perch: bool,
    vr: &VerdictResult,
) -> PassiveSafetyOutcome {
    if assessment.overall_pass {
        PassiveSafetyOutcome::Pass
    } else if passively_safe_perch && vr.verdict.is_feasible() {
        PassiveSafetyOutcome::AdvisoryEi
    } else {
        PassiveSafetyOutcome::Fail
    }
}

/// Write the Safety section (operational + passive sub-sections).
pub(crate) fn write_safety_section(
    out: &mut String,
    safety: &SafetyMetrics,
    config: &SafetyConfig,
    tier: SafetyTier,
    outcome: PassiveSafetyOutcome,
) {
    let assessment = assess_safety(safety, config);

    match tier {
        SafetyTier::Baseline => {
            let _ = writeln!(out, "## Safety (Analytical Baseline)\n");
            let _ = writeln!(
                out,
                "> Governing full-physics margins from Nyx are shown in the \
                 Summary table above and in Safety Comparison below.\n",
            );
        }
        SafetyTier::Governing => {
            let _ = writeln!(out, "## Safety\n");
        }
    }
    let _ = writeln!(out, "### Operational\n");
    let _ = writeln!(out, "| Check | Result |");
    let _ = writeln!(out, "| --- | --- |");

    let d3d_pass = if assessment.distance_3d_pass {
        "**PASS**"
    } else {
        "**FAIL**"
    };
    let _ = writeln!(out, "| 3D distance | {d3d_pass} |");
    let _ = writeln!(
        out,
        "| Min 3D distance | {} (threshold: {}) |",
        fmt_m(safety.operational.min_distance_3d_km, 1),
        fmt_m(config.min_distance_3d_km, 0),
    );
    let _ = writeln!(
        out,
        "{}",
        margin_or_shortfall_row(safety.operational.min_distance_3d_km, config.min_distance_3d_km),
    );
    let _ = writeln!(
        out,
        "| \u{2014} at | leg {}, t = {} |",
        safety.operational.min_3d_leg_index + 1,
        crate::output::fmt::fmt_duration(safety.operational.min_3d_elapsed_s),
    );
    let ric = safety.operational.min_3d_ric_position_km;
    let _ = writeln!(
        out,
        "| \u{2014} RIC | {} |",
        fmt_ric_position(&ric),
    );

    // R/C plane
    let rc_km = safety.operational.min_rc_separation_km;
    let rc_ric = safety.operational.min_rc_ric_position_km;
    match assessment.rc_context {
        RcContext::AlongTrackDominated { along_track_km } => {
            let _ = writeln!(
                out,
                "| Min R/C-plane distance | {} (along-track dominated, V-bar at {along_track_km:.1} km) |",
                fmt_m(rc_km, 1),
            );
        }
        RcContext::RadialCrossTrack => {
            let _ = writeln!(
                out,
                "| Min R/C-plane distance | {} |",
                fmt_m(rc_km, 1),
            );
        }
    }
    let _ = writeln!(
        out,
        "| \u{2014} at | leg {}, t = {} |",
        safety.operational.min_rc_leg_index + 1,
        crate::output::fmt::fmt_duration(safety.operational.min_rc_elapsed_s),
    );
    let _ = writeln!(
        out,
        "| \u{2014} RIC | {} |",
        fmt_ric_position(&rc_ric),
    );
    let _ = writeln!(out);

    write_passive_safety_md(out, safety, config, &assessment, outcome);
}

/// Write the Passive Safety sub-section.
pub(crate) fn write_passive_safety_md(
    out: &mut String,
    safety: &SafetyMetrics,
    config: &SafetyConfig,
    assessment: &SafetyAssessment,
    outcome: PassiveSafetyOutcome,
) {
    let _ = writeln!(out, "### Passive Safety\n");
    let _ = writeln!(out, "| Check | Result |");
    let _ = writeln!(out, "| --- | --- |");
    let ei_pass = if assessment.ei_separation_pass {
        "**PASS**"
    } else {
        "**FAIL**"
    };
    let _ = writeln!(out, "| e/i separation | {ei_pass} |");
    let _ = writeln!(
        out,
        "| Min e/i separation | {} (threshold: {}) |",
        fmt_m(safety.passive.min_ei_separation_km, 1),
        fmt_m(config.min_ei_separation_km, 0),
    );
    let _ = writeln!(
        out,
        "{}",
        margin_or_shortfall_row(safety.passive.min_ei_separation_km, config.min_ei_separation_km),
    );
    // Phase angle is meaningless when e/i separation is effectively zero.
    // When it IS rendered and the angle is near ±180° we annotate it as
    // "near anti-parallel" so a reader can see that the e and i vectors
    // oppose (which is why the norm can collapse from perch-scale to
    // transit-scale separation).
    if safety.passive.min_ei_separation_km * KM_TO_M >= safety_thresh::MIN_EI_SEPARATION_FOR_PHASE_DISPLAY_M {
        let phase_deg = safety.passive.ei_phase_angle_rad.to_degrees();
        let anti_parallel = (phase_deg.abs() - safety_thresh::ANTIPARALLEL_PHASE_DEG).abs()
            < safety_thresh::ANTIPARALLEL_TOLERANCE_DEG;
        if anti_parallel {
            let _ = writeln!(
                out,
                "| e/i phase angle | {phase_deg:.2}\u{00b0} (near anti-parallel \u{2014} \
                 e and i vectors oppose, so the norm collapses) |",
            );
        } else {
            let _ = writeln!(
                out,
                "| e/i phase angle | {phase_deg:.2}\u{00b0} |",
            );
        }
    }
    let _ = writeln!(out);

    match outcome {
        PassiveSafetyOutcome::Pass => {
            let _ = writeln!(out, "### Overall: **PASS**\n");
        }
        PassiveSafetyOutcome::AdvisoryEi => {
            let _ = writeln!(
                out,
                "> Operationally **PASS** (3D distance governs). \
                 e/i separation is advisory \u{2014} see Formation Design.\n",
            );
        }
        PassiveSafetyOutcome::Fail => {
            let _ = writeln!(out, "### Overall: **FAIL**\n");
        }
    }
}

// ── Safety comparison (validation-only) ─────────────────────────────

/// Safety comparison numbers (analytical + numerical) in a single bundle.
///
/// Avoids threading seven floats through helper function signatures. The
/// `_km` suffixes are kept on every field per the project's mandatory unit
/// naming rules (see `Codebase#naming-rules`), which means clippy's
/// `struct_field_names` lint fires here and is allowed locally.
#[allow(clippy::struct_field_names)]
struct SafetyComparisonValues {
    ana_rc_km: f64,
    ana_3d_km: f64,
    ana_ei_km: f64,
    num_rc_km: f64,
    num_3d_km: f64,
    num_ei_km: f64,
}

impl SafetyComparisonValues {
    fn from_report(report: &ValidationReport) -> Self {
        Self {
            ana_rc_km: report
                .analytical_safety
                .as_ref()
                .map_or(0.0, |s| s.operational.min_rc_separation_km),
            ana_3d_km: report
                .analytical_safety
                .as_ref()
                .map_or(0.0, |s| s.operational.min_distance_3d_km),
            ana_ei_km: report
                .analytical_safety
                .as_ref()
                .map_or(0.0, |s| s.passive.min_ei_separation_km),
            num_rc_km: report.numerical_safety.operational.min_rc_separation_km,
            num_3d_km: report.numerical_safety.operational.min_distance_3d_km,
            num_ei_km: report.numerical_safety.passive.min_ei_separation_km,
        }
    }
}

/// Write the Safety Comparison section (analytical vs numerical).
pub(crate) fn write_safety_comparison(
    out: &mut String,
    report: &ValidationReport,
    config: &rpo_core::mission::MissionConfig,
) {
    let sc = config.safety.unwrap_or_default();
    let v = SafetyComparisonValues::from_report(report);

    let noncons_3d = analytical_overestimate(v.ana_3d_km, v.num_3d_km).is_some();
    let noncons_ei = analytical_overestimate(v.ana_ei_km, v.num_ei_km).is_some();

    write_safety_comparison_table(out, &v, &sc, noncons_3d, noncons_ei);

    write_safety_annotations(out, &SafetyAnnotationCtx {
        noncons_ei,
        ana_3d_km: v.ana_3d_km,
        num_3d_km: v.num_3d_km,
        config: &sc,
    });
}

/// Safety comparison table (analytical / numerical). Both columns describe the
/// plan with the COLAs it contains.
fn write_safety_comparison_table(
    out: &mut String,
    v: &SafetyComparisonValues,
    sc: &rpo_core::mission::SafetyConfig,
    noncons_3d: bool,
    noncons_ei: bool,
) {
    let _ = writeln!(out, "### Safety Comparison (Analytical vs Numerical)\n");
    let _ = writeln!(out, "| Metric | Analytical | Numerical | Threshold |");
    let _ = writeln!(out, "| --- | --- | --- | --- |");

    let _ = writeln!(
        out,
        "| Min R/C-plane distance (m) | {:.1} | {:.1} | \u{2014} |",
        v.ana_rc_km * KM_TO_M, v.num_rc_km * KM_TO_M,
    );
    let _ = writeln!(
        out,
        "| 3D distance (m) | {:.1} | {:.1} | {:.0}{} |",
        v.ana_3d_km * KM_TO_M, v.num_3d_km * KM_TO_M,
        sc.min_distance_3d_km * KM_TO_M, if noncons_3d { " \\*" } else { "" },
    );
    let _ = writeln!(
        out,
        "| e/i separation (m) | {:.1} | {:.1} | {:.0}{} |",
        v.ana_ei_km * KM_TO_M, v.num_ei_km * KM_TO_M,
        sc.min_ei_separation_km * KM_TO_M, if noncons_ei { " \\*" } else { "" },
    );
    let _ = writeln!(out);
}

/// Context for writing non-conservative footnotes and 3D overestimation
/// annotations. `noncons_3d` is intentionally omitted — the annotation
/// function recomputes `analytical_overestimate(ana_3d_km, num_3d_km)`
/// as its single source of truth.
struct SafetyAnnotationCtx<'a> {
    noncons_ei: bool,
    ana_3d_km: f64,
    num_3d_km: f64,
    config: &'a rpo_core::mission::SafetyConfig,
}

/// Write the Safety Comparison annotation beneath the table.
///
/// A single merged block (was two separate blockquotes pre-merge — a `*`
/// footnote on margin reduction and a `>` annotation on absolute delta; they
/// overlapped ~80% and read as redundant). The merged annotation carries:
///
/// - absolute delta (`+117 m`) — prevents the "165% overestimate" misparse
/// - ratio (`~2.7×`) — same
/// - margin reduction (`85%`) when analytical passes the keep-out — quantifies
///   how much of the analytical cushion the full-physics solution gives back
/// - Nyx threshold margin (`21 m above the 50 m keep-out, 1.4× threshold`)
///
/// The block is written as a `*` footnote so the `\*` marker in the table
/// cell still has a referent.
fn write_safety_annotations(out: &mut String, ctx: &SafetyAnnotationCtx<'_>) {
    let threshold_m = ctx.config.min_distance_3d_km * KM_TO_M;
    let ana_3d_m = ctx.ana_3d_km * KM_TO_M;
    let num_3d_m = ctx.num_3d_km * KM_TO_M;
    let ana_margin_m = ana_3d_m - threshold_m;
    let nyx_margin_m = num_3d_m - threshold_m;

    // Single source of truth. `ctx.noncons_3d` is derived from this same
    // helper on the same inputs by the caller — we re-compute here so the
    // Option acts as both the predicate and the struct-carrying value for
    // this function, avoiding a stringly-coupled boolean path.
    let overestimate = analytical_overestimate(ctx.ana_3d_km, ctx.num_3d_km);

    match (overestimate.as_ref(), ctx.noncons_ei) {
        (Some(ovr), _) => {
            let thr_ratio = margin_ratio(ctx.num_3d_km, ctx.config.min_distance_3d_km);
            // Margin-reduction clause only fires when analytical passed the
            // keep-out — otherwise "reduction" is meaningless.
            let reduction_clause = if ana_margin_m > 0.0 {
                let reduction_pct = ((ana_margin_m - nyx_margin_m) / ana_margin_m)
                    * insight_thresh::PERCENT_PER_UNIT;
                format!(
                    " Full-physics margin is {nyx_margin_m:.0} m vs {ana_margin_m:.0} m \
                     analytical \u{2014} a {reduction_pct:.0}% reduction of the analytical \
                     cushion."
                )
            } else {
                String::new()
            };
            let _ = writeln!(
                out,
                "\n\\* Analytical overestimates min 3D distance: {ana_3d_m:.0} m analytical vs \
                 {num_3d_m:.0} m Nyx (+{:.0} m, ~{:.1}\u{00d7}).{reduction_clause} \
                 The Nyx value governs for operations \u{2014} it sits {nyx_margin_m:.0} m \
                 above the {threshold_m:.0} m keep-out ({thr_ratio:.1}\u{00d7} threshold).\n",
                ovr.delta_m,
                ovr.ratio,
            );
        }
        // e/i is flagged but 3D agrees — emit a terser footnote so the `\*`
        // marker in the table has a referent.
        (None, true) => {
            let _ = writeln!(
                out,
                "\\* Numerical e/i margin is materially smaller than the analytical value \
                 \u{2014} see the insight list below.",
            );
        }
        _ => {}
    }
}
