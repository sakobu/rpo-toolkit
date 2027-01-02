//! Per-tier Recommendations section writer.
//!
//! Emits a short action-oriented block at the bottom of each report,
//! tailored to what the tier reveals:
//!
//! - Mission tier: "run validate", "review free-drift", eclipse overlap
//! - Validate tier: COLA remedies, sensitivity follow-up (`mc`)
//! - MC tier: design-level guidance based on dispersion signals
//!
//! Conditional recommendations are driven by the pre-computed insight list
//! so a single source of truth powers both the alert box (top) and the
//! Recommendations block (bottom).

use std::fmt::Write;

use rpo_core::mission::{MonteCarloReport, ValidationReport};
use rpo_core::pipeline::PipelineOutput;

use crate::output::insights::Insight;
use crate::output::thresholds::rate as rate_thresh;

use super::safety::format_leg_list;

/// Write the Recommendations section for a mission report.
///
/// # Arguments
/// - `out` — output buffer; the section markdown is appended.
/// - `output` — pipeline output used for COLA / eclipse detection.
pub(crate) fn write_mission_recommendations(
    out: &mut String,
    output: &PipelineOutput,
) {
    let mut items: Vec<String> = Vec::new();

    items.push(
        "Run `validate --auto-drag` to confirm safety margins under full-physics propagation."
            .to_string(),
    );

    if let Some(cola) = &output.safety.cola {
        if !cola.suggestions.is_empty() {
            let legs = leg_numbers(cola.suggestions.iter().map(|s| s.leg_index));
            items.push(format!(
                "Accept the COLA on {legs} with `--apply-cola` or with `cola` on the waypoint, \
                 or change the flight time or waypoint, then re-run `mission`.",
            ));
        }
        if !cola.skipped.is_empty() {
            let legs = leg_numbers(cola.skipped.iter().map(|s| s.leg_index));
            items.push(format!(
                "No COLA was found for a pass on {legs}: change the flight time or waypoint, or \
                 raise the COLA budget, then re-run `mission`.",
            ));
        }
    }

    // Eclipse overlap with burns
    if let Some(ref eclipse) = output.mission.eclipse
        && !eclipse.summary.intervals.is_empty()
    {
        items.push(
            "Check \"Burns in Shadow\" under Eclipse \u{2014} burns firing in umbra may \
             have thermal/attitude implications.".to_string(),
        );
    }

    items.push(
        "Review Free-Drift Safety (abort case) for each leg before uplink.".to_string(),
    );

    emit_recommendations(out, &items);
}

/// Write the Recommendations section for a validate report.
///
/// # Arguments
/// - `out` — output buffer; the section markdown is appended.
/// - `output` — pipeline output used for eclipse detection.
/// - `report` — how the COLAs of the plan flew.
pub(crate) fn write_validate_recommendations(
    out: &mut String,
    output: &PipelineOutput,
    report: &ValidationReport,
) {
    let mut items: Vec<String> = Vec::new();

    if report.cola_effectiveness.iter().any(|eff| eff.shortfall_km() > 0.0) {
        items.push(
            "A COLA falls short of its target in full physics: raise the COLA target distance \
             by the shortfall and plan again."
                .to_string(),
        );
    }

    // Always recommend moving to MC for sensitivity
    items.push(
        "Run `mc --auto-drag` to assess sensitivity to navigation and maneuver execution errors."
            .to_string(),
    );

    // Eclipse overlap reminder (same as mission)
    if let Some(ref eclipse) = output.mission.eclipse
        && !eclipse.summary.intervals.is_empty()
    {
        items.push(
            "Re-verify the burn-in-shadow overlaps under Eclipse.".to_string(),
        );
    }

    emit_recommendations(out, &items);
}

/// Write the Recommendations section for a Monte Carlo report.
///
/// # Arguments
/// - `out` — output buffer; the section markdown is appended.
/// - `report` — the Monte Carlo report carrying ensemble statistics.
/// - `insights` — the full insight list; text-matched to drive optional items.
pub(crate) fn write_mc_recommendations(
    out: &mut String,
    report: &MonteCarloReport,
    insights: &[Insight],
) {
    let mut items: Vec<String> = Vec::new();
    let stats = &report.statistics;

    // Collision probability > 0 → urgent redesign
    if stats.collision_probability > rate_thresh::ZERO_VIOLATIONS {
        items.push(
            "Redesign waypoint geometry \u{2014} collisions detected in the MC ensemble."
                .to_string(),
        );
    }

    // e/i nominal-inherited failure → design-level guidance
    let nominal_ei_inherited = insights
        .iter()
        .any(|i| i.message.contains("MC ensemble inherits this"));
    if nominal_ei_inherited {
        items.push(
            "Nominal e/i design fails the threshold \u{2014} free-drift contingency \
             requires a larger e/i offset in the baseline, not more dispersion margin."
                .to_string(),
        );
    }

    // Convergence failures
    if stats.convergence_rate < 1.0 {
        items.push(
            "Convergence below 100% \u{2014} some re-plans found no burn in flight. Avoid \
             times of flight near whole orbits, or assume smaller errors."
                .to_string(),
        );
    }

    // Default item (always included, last)
    items.push(
        "Review dispersion envelope growth across legs for operational margin adequacy."
            .to_string(),
    );

    emit_recommendations(out, &items);
}

/// Name the legs with these indices, each once.
fn leg_numbers(leg_indices: impl Iterator<Item = usize>) -> String {
    let mut legs: Vec<usize> = leg_indices.map(|index| index + 1).collect();
    legs.dedup();
    format_leg_list(&legs)
}

/// Emit the Recommendations block header and numbered list.
///
/// # Arguments
/// - `out` — output buffer; the section markdown is appended.
/// - `items` — the numbered recommendations; empty list renders nothing.
fn emit_recommendations(out: &mut String, items: &[String]) {
    if items.is_empty() {
        return;
    }
    let _ = writeln!(out, "## Recommendations\n");
    for (i, item) in items.iter().enumerate() {
        let _ = writeln!(out, "{}. {item}", i + 1);
    }
    let _ = writeln!(out);
}
