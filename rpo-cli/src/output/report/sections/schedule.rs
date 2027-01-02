//! Maneuver schedule section writer.

use std::fmt::Write;

use rpo_core::pipeline::PipelineOutput;

use crate::output::fmt::{fmt_epoch_rounded, KM_TO_M};

/// Which report the maneuver schedule is being rendered into.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub(crate) enum ScheduleVariant {
    /// The schedule of the plan itself.
    Mission,
    /// The plan that the Monte Carlo samples scatter around.
    MonteCarlo,
}

impl ScheduleVariant {
    /// Full section heading line, including the leading `##`.
    fn section_title(self) -> &'static str {
        match self {
            Self::Mission => "## Maneuver Schedule",
            Self::MonteCarlo => "## Nominal Maneuver Schedule (reference)",
        }
    }
}

/// Write a consolidated chronological maneuver schedule table.
///
/// Collects the burns of the transfer and of each leg (via
/// [`super::super::helpers::collect_burns`]), then renders them in
/// chronological order.
///
/// # Arguments
/// - `out` — output buffer; the rendered table is appended.
/// - `output` — pipeline output carrying `transfer` and `mission.legs`.
/// - `variant` — mission vs MC dispatch (see [`ScheduleVariant`]).
pub(crate) fn write_maneuver_schedule(
    out: &mut String,
    output: &PipelineOutput,
    variant: ScheduleVariant,
) {
    let burns = super::super::helpers::collect_burns(output);
    if burns.is_empty() {
        return;
    }

    let _ = writeln!(out, "{}\n", variant.section_title());
    let _ = writeln!(
        out,
        "| # | Epoch (UTC) | Type | \u{0394}vR (m/s) | \u{0394}vI (m/s) | \u{0394}vC (m/s) | \\|\u{0394}v\\| (m/s) |",
    );
    let _ = writeln!(
        out,
        "|---|-------------|------|-----------|-----------|-----------|------------|",
    );

    for (i, burn) in burns.iter().enumerate() {
        let kind = &burn.kind;
        let epoch_str = fmt_epoch_rounded(burn.epoch);
        match burn.dv_ric_km_s {
            Some(v) => {
                let _ = writeln!(
                    out,
                    "| {} | {} | {kind} | {:.2} | {:.2} | {:.2} | {:.1} |",
                    i + 1,
                    epoch_str,
                    v.x * KM_TO_M,
                    v.y * KM_TO_M,
                    v.z * KM_TO_M,
                    burn.dv_mag_km_s * KM_TO_M,
                );
            }
            None => {
                let _ = writeln!(
                    out,
                    "| {} | {} | {kind} | \u{2014} | \u{2014} | \u{2014} | {:.1} |",
                    i + 1,
                    epoch_str,
                    burn.dv_mag_km_s * KM_TO_M,
                );
            }
        }
    }
    let _ = writeln!(out);

    write_same_epoch_footnote(out, &burns);
}

/// Emit an explanatory footnote when a Lambert arrival row and a WP1 departure
/// row share the same epoch. Without context an operator asks "is this a
/// combined burn? two impulses? a coast?"
fn write_same_epoch_footnote(out: &mut String, burns: &[super::super::helpers::Burn]) {
    use super::super::helpers::BurnKind;
    let lambert_arr = burns
        .iter()
        .find(|b| matches!(b.kind, BurnKind::LambertArrival))
        .map(|b| b.epoch);
    let wp1_dep = burns
        .iter()
        .find(|b| matches!(b.kind, BurnKind::WaypointDeparture { leg: 0 }))
        .map(|b| b.epoch);

    if let (Some(arr), Some(dep)) = (lambert_arr, wp1_dep)
        && arr == dep
    {
        let _ = writeln!(
            out,
            "> Lambert arrival and WP1 departure share the same epoch. \
             The Lambert arrival impulse transitions the deputy onto the proximity orbit; \
             the WP1 departure impulse begins the first waypoint-targeting leg. They are \
             fired as one burn, and the total \u{0394}v counts their vector sum.\n",
        );
    }
}
