//! COLA (collision avoidance) section writers.

use std::fmt::Write;

use rpo_core::mission::types::LegCola;
use rpo_core::mission::{ColaAssessment, CorrectionType, ValidationReport};
use rpo_core::pipeline::PipelineOutput;

use crate::output::fmt::KM_TO_M;
use crate::output::report::helpers::ReportContext;

/// Map a correction type to its display label.
fn correction_type_label(ct: CorrectionType) -> &'static str {
    match ct {
        CorrectionType::InPlane => "in-plane",
        CorrectionType::CrossTrack => "cross-track",
        CorrectionType::Combined => "combined",
    }
}

/// Write the COLAs that the plan flies, and what the assessment found on the
/// legs that still pass too close.
pub(crate) fn write_cola_sections(
    out: &mut String,
    output: &PipelineOutput,
    context: ReportContext,
) {
    let flown: Vec<(usize, LegCola)> = output
        .mission
        .legs
        .iter()
        .enumerate()
        .filter_map(|(leg_index, leg)| leg.cola.map(|cola| (leg_index, cola)))
        .collect();
    if flown.is_empty() && output.safety.cola.is_none() {
        return;
    }

    let _ = writeln!(out, "## Collision Avoidance (COLA)\n");
    if !flown.is_empty() {
        write_flown_colas(out, &flown, context);
    }
    if let Some(assessment) = &output.safety.cola {
        write_assessment(out, assessment);
    }
}

/// Write the COLAs in the plan.
fn write_flown_colas(out: &mut String, flown: &[(usize, LegCola)], context: ReportContext) {
    let _ = writeln!(out, "### In the Plan\n");
    write_cola_table(out, flown);
    let check = match context {
        ReportContext::Mission => "Run `validate` to fly them in full physics.",
        ReportContext::Validate => "See COLA in Full Physics below for the flown distances.",
    };
    let _ = writeln!(
        out,
        "> The COLA burn opens up the closest approach and the rejoin burn leads back to the \
         waypoint on time, so the later legs stay as planned. Every other section of this report \
         includes both burns. {check}\n",
    );
}

/// Write which legs still pass too close, and the COLA for each if there is one.
fn write_assessment(out: &mut String, assessment: &ColaAssessment) {
    let ColaAssessment { suggestions, skipped } = assessment;
    if suggestions.is_empty() && skipped.is_empty() {
        let _ = writeln!(out, "No leg passes inside the COLA target distance.\n");
        return;
    }
    if !suggestions.is_empty() {
        let _ = writeln!(out, "### Suggested, Not in the Plan\n");
        let colas: Vec<(usize, LegCola)> =
            suggestions.iter().map(|s| (s.leg_index, s.cola)).collect();
        write_cola_table(out, &colas);
        let _ = writeln!(
            out,
            "> These burns are not part of the \u{0394}v, the schedule or any other result in this \
             report. Accept them with `--apply-cola`, or with `cola` on the waypoint of the leg.\n",
        );
    }
    if !skipped.is_empty() {
        let _ = writeln!(out, "### No COLA Found\n");
        let _ = writeln!(out, "| Leg | Reason |");
        let _ = writeln!(out, "|-----|--------|");
        for s in skipped {
            let _ = writeln!(out, "| {} | {} |", s.leg_index + 1, s.error_message);
        }
        let _ = writeln!(out);
    }
}

/// Write one row for each COLA: its burns, what they cost, and how close the
/// deputy still comes with and without the rejoin burn.
fn write_cola_table(out: &mut String, colas: &[(usize, LegCola)]) {
    let _ = writeln!(
        out,
        "| Leg | COLA burn RIC (m/s) | Rejoin burn RIC (m/s) | Extra \u{0394}v (m/s) | Target (m) \
         | POCA (m) | POCA without rejoin (m) | Type |",
    );
    let _ = writeln!(out, "| --- | --- | --- | --- | --- | --- | --- | --- |");
    for (leg_index, cola) in colas {
        let burn = |dv: &nalgebra::Vector3<f64>| {
            format!("[{:.2}, {:.2}, {:.2}]", dv.x * KM_TO_M, dv.y * KM_TO_M, dv.z * KM_TO_M)
        };
        let _ = writeln!(
            out,
            "| {} | {} | {} | {:.2} | {:.0} | {:.1} | {:.1} | {} |",
            leg_index + 1,
            burn(&cola.avoidance.burn.dv_ric_km_s),
            burn(&cola.rejoin.burn.dv_ric_km_s),
            cola.extra_dv_km_s * KM_TO_M,
            cola.config.target_distance_km * KM_TO_M,
            cola.poca_km * KM_TO_M,
            cola.missed_rejoin_poca_km * KM_TO_M,
            correction_type_label(cola.correction_type),
        );
    }
    let _ = writeln!(out);
}

/// Write how the COLAs of the plan flew in full physics.
pub(crate) fn write_cola_validation_detail(out: &mut String, report: &ValidationReport) {
    if report.cola_effectiveness.is_empty() {
        return;
    }
    let _ = writeln!(out, "### COLA in Full Physics\n");
    let _ = writeln!(out, "| Leg | Target (m) | Planned POCA (m) | Flown POCA (m) | Target met |");
    let _ = writeln!(out, "| --- | --- | --- | --- | --- |");
    for eff in &report.cola_effectiveness {
        let met = if eff.shortfall_km() > 0.0 { "\u{274c}" } else { "\u{2705}" };
        let _ = writeln!(
            out,
            "| {} | {:.0} | {:.1} | {:.1} | {met} |",
            eff.leg_index + 1,
            eff.target_distance_km * KM_TO_M,
            eff.planned_poca_km * KM_TO_M,
            eff.flown_poca_km * KM_TO_M,
        );
    }
    let _ = writeln!(out);
}
