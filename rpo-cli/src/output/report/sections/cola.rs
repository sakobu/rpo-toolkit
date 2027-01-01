//! COLA (collision avoidance) section writers.

use std::fmt::Write;

use rpo_core::mission::ValidationReport;
use rpo_core::pipeline::{PipelineInput, PipelineOutput};

use crate::output::fmt::{fmt_ric_position, KM_TO_M};
use crate::output::report::helpers::ReportContext;

use super::safety::format_leg_list;

/// Map a correction type to its display label.
fn correction_type_label(ct: rpo_core::mission::CorrectionType) -> &'static str {
    match ct {
        rpo_core::mission::CorrectionType::InPlane => "in-plane",
        rpo_core::mission::CorrectionType::CrossTrack => "cross-track",
        rpo_core::mission::CorrectionType::Combined => "combined",
    }
}

/// Write all COLA-related sections (main COLA, secondary conjunctions, skipped
/// legs, burns that were not fully checked).
pub(crate) fn write_cola_sections(
    out: &mut String,
    output: &PipelineOutput,
    input: &PipelineInput,
    context: ReportContext,
) {
    if let Some(ref cola) = output.safety.cola {
        let target_distance_km = input.base.cola.as_ref().map(|c| c.target_distance_km);
        let any_skipped = output.safety.cola_skipped.as_ref().is_some_and(|s| !s.is_empty());
        write_cola_section(out, cola, any_skipped, target_distance_km, context);
    }
    if let Some(ref secondary) = output.safety.secondary_conjunctions {
        write_secondary_conjunction_section(out, secondary);
    }
    if let Some(ref skipped) = output.safety.cola_skipped {
        write_cola_skipped_section(out, skipped);
    }
    if let Some(ref unverified) = output.safety.cola_unverified {
        write_cola_unverified_section(out, unverified);
    }
}

/// A COLA maneuver whose analytical post-burn POCA fell below the
/// configured target distance. Collected during table rendering so the
/// callout beneath the table can quote concrete per-leg values (achieved
/// POCA and fuel cost) instead of a generic "leg(s) X" hedge.
struct OffendingCola {
    /// 1-based leg index, matching the rendered table's Leg column.
    leg_1_based: usize,
    /// Achieved post-burn POCA in metres (analytical — full-physics
    /// margins are typically smaller).
    achieved_poca_m: f64,
    /// Analytical fuel cost for the burn in m/s.
    fuel_cost_m_s: f64,
}

/// Write the COLA maneuver table with per-leg Dv, POCA, and sub-threshold callout.
fn write_cola_section(
    out: &mut String,
    maneuvers: &[rpo_core::mission::AvoidanceManeuver],
    any_skipped: bool,
    target_distance_km: Option<f64>,
    context: ReportContext,
) {
    let _ = writeln!(out, "## Collision Avoidance (Post-Baseline Adjustment)\n");
    let _ = writeln!(
        out,
        "> Avoidance maneuvers computed after baseline targeting to increase closest-approach distance.\n",
    );
    if maneuvers.is_empty() {
        let summary = if any_skipped {
            "**No avoidance burn was found for the legs that pass too close.** See COLA Skipped Legs."
        } else {
            "No POCA violations requiring avoidance."
        };
        let _ = writeln!(out, "{summary}\n");
        return;
    }
    let _ = writeln!(
        out,
        "| Leg | \u{0394}v (m/s) | u (deg) | Post-COLA POCA | Cost (m/s) | Type |",
    );
    let _ = writeln!(
        out,
        "|-----|----------|---------|---------------|------------|------|",
    );
    // Track offending legs with their achieved POCA and fuel cost so the
    // callout below can quote per-leg values instead of a generic "leg(s) X"
    // hedge that obscures how much margin was actually lost.
    let mut offending: Vec<OffendingCola> = Vec::new();
    for m in maneuvers {
        let correction = correction_type_label(m.correction_type);
        let poca_cell = match target_distance_km {
            Some(target_km) if m.post_avoidance_poca_km < target_km => {
                offending.push(OffendingCola {
                    leg_1_based: m.leg_index + 1,
                    achieved_poca_m: m.post_avoidance_poca_km * KM_TO_M,
                    fuel_cost_m_s: m.fuel_cost_km_s * KM_TO_M,
                });
                format!(
                    "{:.1} m \u{26a0}\u{fe0f} (target: {:.0} m)",
                    m.post_avoidance_poca_km * KM_TO_M,
                    target_km * KM_TO_M,
                )
            }
            _ => format!("{:.1} m", m.post_avoidance_poca_km * KM_TO_M),
        };
        let _ = writeln!(
            out,
            "| {} | [{:.2}, {:.2}, {:.2}] | {:.1}\u{00b0} | {} | {:.2} | {} |",
            m.leg_index + 1,
            m.dv_ric_km_s.x * KM_TO_M,
            m.dv_ric_km_s.y * KM_TO_M,
            m.dv_ric_km_s.z * KM_TO_M,
            m.maneuver_location_rad.to_degrees(),
            poca_cell,
            m.fuel_cost_km_s * KM_TO_M,
            correction,
        );
    }
    let _ = writeln!(out);
    let offending_fired = !offending.is_empty();
    if offending_fired {
        let target_m = target_distance_km.unwrap_or(0.0) * KM_TO_M;
        let (leg_desc, per_leg_suffix) = match offending.as_slice() {
            [OffendingCola { leg_1_based, achieved_poca_m, fuel_cost_m_s }] => (
                format!("leg {leg_1_based}"),
                format!(" (achieved {achieved_poca_m:.1} m at cost {fuel_cost_m_s:.2} m/s)"),
            ),
            multi => {
                let leg_list = format_leg_list(
                    &multi.iter().map(|o| o.leg_1_based).collect::<Vec<_>>(),
                );
                (leg_list, String::new())
            }
        };
        let _ = writeln!(
            out,
            "> **Analytical COLA solver did not reach the {target_m:.0} m target on \
             {leg_desc}**{per_leg_suffix}. Full-physics propagation typically reduces these \
             margins further \u{2014} run `validate` before relying on this burn.\n",
        );
    }
    // General analytical-POCA caveat. Skip it in the Mission context when the
    // offending callout already fired — the callout says "run validate before
    // relying on this burn" which strictly supersedes the generic "run
    // validate to confirm effectiveness" note, and printing both back-to-back
    // reads as redundant. In the Validate context the note points at Safety
    // Comparison, so there is no redundancy and we always print it.
    match context {
        ReportContext::Mission if !offending_fired => {
            let _ = writeln!(
                out,
                "> Post-COLA POCA distances are analytical (J2 STM). Full-physics propagation \
                 typically reduces these margins \u{2014} run `validate` to confirm effectiveness.\n",
            );
        }
        ReportContext::Validate => {
            let _ = writeln!(
                out,
                "> Post-COLA POCA distances are analytical (J2 STM). See Safety Comparison below \
                 for full-physics effectiveness.\n",
            );
        }
        ReportContext::Mission => {
            // Offending callout already carries the run-validate guidance.
        }
    }
}

/// Write the secondary conjunctions table (COLA-induced close approaches on other legs).
fn write_secondary_conjunction_section(
    out: &mut String,
    violations: &[rpo_core::mission::SecondaryViolation],
) {
    let _ = writeln!(out, "## Secondary Conjunctions\n");
    if violations.is_empty() {
        let _ = writeln!(out, "No secondary conjunctions detected.\n");
        return;
    }
    let _ = writeln!(
        out,
        "| COLA Leg | Violated Leg | Distance (m) | Elapsed (s) | Position (RIC) |",
    );
    let _ = writeln!(
        out,
        "|----------|-------------|-------------|-------------|----------------|",
    );
    for sv in violations {
        let ric = fmt_ric_position(&sv.poca.position_ric_km);
        let _ = writeln!(
            out,
            "| {} | {} | {:.1} | {:.1} | {} |",
            sv.original_leg_index + 1,
            sv.violated_leg_index + 1,
            sv.poca.distance_km * KM_TO_M,
            sv.poca.elapsed_s,
            ric,
        );
    }
    let _ = writeln!(out);
}

/// Write the skipped-legs table (legs where COLA was attempted but failed).
fn write_cola_skipped_section(out: &mut String, skipped: &[rpo_core::mission::SkippedLeg]) {
    let _ = writeln!(out, "## COLA Skipped Legs\n");
    let _ = writeln!(out, "| Leg | Reason |");
    let _ = writeln!(out, "|-----|--------|");
    for s in skipped {
        let _ = writeln!(out, "| {} | {} |", s.leg_index + 1, s.error_message);
    }
    let _ = writeln!(out);
}

/// Write the burns whose effect on the later legs is not fully known.
fn write_cola_unverified_section(
    out: &mut String,
    unverified: &[rpo_core::mission::UnverifiedBurn],
) {
    let _ = writeln!(out, "## COLA Burns Not Fully Checked\n");
    let _ = writeln!(
        out,
        "These burns may bring a later leg too close: the check stopped before the last leg.\n",
    );
    let _ = writeln!(out, "| COLA Leg | Not checked from leg | Reason |");
    let _ = writeln!(out, "| --- | --- | --- |");
    for u in unverified {
        let _ = writeln!(
            out,
            "| {} | {} | {} |",
            u.original_leg_index + 1,
            u.first_unchecked_leg_index + 1,
            u.error_message,
        );
    }
    let _ = writeln!(out);
}

/// Write COLA validation detail (burns injected into Nyx propagation).
pub(crate) fn write_cola_validation_detail(
    out: &mut String,
    output: &PipelineOutput,
    report: &ValidationReport,
) {
    let maneuvers = match output.safety.cola.as_deref() {
        Some(m) if !m.is_empty() && report.cola_validated() => m,
        _ => return,
    };

    let has_effectiveness = !report.cola_effectiveness.is_empty();

    let _ = writeln!(out, "### COLA Burns Injected into Nyx Propagation\n");

    if has_effectiveness {
        let _ = writeln!(
            out,
            "| Leg | \u{0394}v (m/s) | Type | Analytical Post-COLA POCA | Nyx Post-Burn POCA | Threshold Met |",
        );
        let _ = writeln!(
            out,
            "| --- | -------- | ---- | ------------------------- | ------------------ | ------------- |",
        );
    } else {
        let _ = writeln!(
            out,
            "| Leg | \u{0394}v (m/s) | Type | Analytical Post-COLA POCA |",
        );
        let _ = writeln!(out, "| --- | -------- | ---- | ------------------------- |");
    }

    for m in maneuvers {
        let correction = correction_type_label(m.correction_type);

        if has_effectiveness {
            let eff = report
                .cola_effectiveness
                .iter()
                .find(|e| e.leg_index == m.leg_index);
            let nyx_min = eff.map_or_else(
                || "\u{2014}".to_string(),
                |e| format!("{:.1} m", e.nyx_post_cola_min_distance_km * KM_TO_M),
            );
            let threshold = eff
                .and_then(|e| e.threshold_met)
                .map_or("\u{2014}", |met| if met { "\u{2705}" } else { "\u{274c}" });

            let _ = writeln!(
                out,
                "| {} | {:.2} | {} | {:.1} m | {} | {} |",
                m.leg_index + 1,
                m.fuel_cost_km_s * KM_TO_M,
                correction,
                m.post_avoidance_poca_km * KM_TO_M,
                nyx_min,
                threshold,
            );
        } else {
            let _ = writeln!(
                out,
                "| {} | {:.2} | {} | {:.1} m |",
                m.leg_index + 1,
                m.fuel_cost_km_s * KM_TO_M,
                correction,
                m.post_avoidance_poca_km * KM_TO_M,
            );
        }
    }
    let _ = writeln!(out);
    let _ = writeln!(
        out,
        "> Nyx propagated both the pre-COLA baseline and the post-COLA trajectory; \
         the Safety Comparison table above shows both side-by-side.\n",
    );
}
