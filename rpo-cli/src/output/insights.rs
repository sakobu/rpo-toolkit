//! Cross-tier insight generation.
//!
//! Pure functions that analyze mission data across fidelity tiers
//! and return structured [`Insight`] values with [`Severity`] levels.
//! Used by both terminal and markdown output paths.

use rpo_core::mission::{
    ColaEffectivenessEntry, EnsembleStatistics, LegValidationSummary, MonteCarloMode,
    MonteCarloReport, SafetyConfig, ValidationReport,
};

use super::fmt::KM_TO_M;
use super::verdict::{analytical_overestimate, margin_ratio, waypoint_miss_growth};
use super::thresholds::insight as insight_thresh;

/// Severity level for cross-tier insights.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Severity {
    /// Requires immediate attention (collisions, convergence failure).
    Critical,
    /// Worth noting but not blocking (tight margins, e/i violations).
    Warning,
    /// Informational observations (error growth, Dv spread).
    Info,
}

impl Severity {
    /// Markdown prefix for this severity level, used by both the
    /// above-the-fold alert box and the bottom insights list so the
    /// labels never drift. Canonical labels:
    /// - `Critical` → `"**CRITICAL:**"`
    /// - `Warning`  → `"**Warning:**"`
    /// - `Info`     → `"**Insight:**"`
    #[must_use]
    pub fn markdown_prefix(self) -> &'static str {
        match self {
            Self::Critical => "**CRITICAL:**",
            Self::Warning => "**Warning:**",
            Self::Info => "**Insight:**",
        }
    }
}

/// A cross-tier insight with severity and message.
#[derive(Debug, Clone)]
pub struct Insight {
    /// How urgent this insight is.
    pub severity: Severity,
    /// Human-readable insight text (no severity prefix — renderer adds that).
    pub message: String,
}

/// Generate insights from validation comparison (analytical vs numerical).
///
/// Returns a list of [`Insight`] values with appropriate severity levels.
/// Each insight message is a complete sentence suitable for display as a
/// blockquote or colored callout.
///
/// Both sides of the comparison describe the plan with the COLAs it contains.
#[must_use]
pub fn validation_insights(
    report: &ValidationReport,
    config: &SafetyConfig,
) -> Vec<Insight> {
    let mut insights = Vec::new();

    let num_3d = report.numerical_safety.operational.min_distance_3d_km;
    let num_ei = report.numerical_safety.passive.min_ei_separation_km;

    // Track whether the 3D overestimate insight already covered e/i margins
    let mut covered_ei = false;

    if let Some(ref analytical) = report.analytical_safety {
        let ana_3d = analytical.operational.min_distance_3d_km;
        if let Some(ovr) = analytical_overestimate(ana_3d, num_3d) {
            let d3d_ratio = margin_ratio(num_3d, config.min_distance_3d_km);
            let num_margin_m = (num_3d - config.min_distance_3d_km) * KM_TO_M;

            // e/i qualifier: if Nyx e/i is below threshold, describe it as
            // "X m against Y m (Z% — failing)" rather than an ambiguous ratio
            // that inverts the sense of margin for a failing value.
            let ei_m = num_ei * KM_TO_M;
            let ei_thr_m = config.min_ei_separation_km * KM_TO_M;
            let ei_part = if num_ei < config.min_ei_separation_km {
                let ei_pct = if ei_thr_m > 0.0 {
                    ei_m / ei_thr_m * insight_thresh::PERCENT_PER_UNIT
                } else {
                    0.0
                };
                format!(
                    "Nyx e/i is {ei_m:.0} m against a {ei_thr_m:.0} m threshold \
                     ({ei_pct:.0}% \u{2014} failing)"
                )
            } else {
                let ei_ratio = margin_ratio(num_ei, config.min_ei_separation_km);
                format!("Nyx e/i margin is {ei_ratio:.1}\u{00d7}")
            };

            insights.push(Insight {
                severity: Severity::Warning,
                message: format!(
                    "Analytical overestimates min 3D distance: {:.0} m analytical vs {:.0} m \
                     Nyx (+{:.0} m, ~{:.1}\u{00d7}). The {:.0} m Nyx value \
                     governs for operations \u{2014} it sits {num_margin_m:.0} m above the \
                     {:.0} m keep-out ({d3d_ratio:.1}\u{00d7} threshold). {ei_part}.",
                    ana_3d * KM_TO_M,
                    num_3d * KM_TO_M,
                    ovr.delta_m,
                    ovr.ratio,
                    num_3d * KM_TO_M,
                    config.min_distance_3d_km * KM_TO_M,
                ),
            });
            covered_ei = true;
        }
    }

    if let Some(growth_insight) = leg_error_growth_insight(&report.leg_summaries) {
        insights.push(growth_insight);
    }

    // Tight margin warning: numerical 3D < 2x threshold
    if num_3d < config.min_distance_3d_km * insight_thresh::TIGHT_MARGIN_FACTOR
        && num_3d >= config.min_distance_3d_km
    {
        insights.push(Insight {
            severity: Severity::Warning,
            message: format!(
                "Numerical 3D distance ({:.0}m) has <2\u{00d7} margin over threshold ({:.0}m). \
                 Consider increasing waypoint offsets.",
                num_3d * KM_TO_M,
                config.min_distance_3d_km * KM_TO_M,
            ),
        });
    }

    // Tight margin warning: numerical e/i < 2x threshold (skip if already covered above)
    if !covered_ei
        && num_ei < config.min_ei_separation_km * insight_thresh::TIGHT_MARGIN_FACTOR
        && num_ei >= config.min_ei_separation_km
    {
        insights.push(Insight {
            severity: Severity::Warning,
            message: format!(
                "Numerical e/i separation ({:.0}m) has <2\u{00d7} margin over threshold ({:.0}m).",
                num_ei * KM_TO_M,
                config.min_ei_separation_km * KM_TO_M,
            ),
        });
    }

    insights.extend(cola_effectiveness_insights(&report.cola_effectiveness, config));

    insights
}

/// One insight for each COLA that came closer in full physics than it was
/// planned to: critical if the deputy enters the keep-out distance.
fn cola_effectiveness_insights(
    effectiveness: &[ColaEffectivenessEntry],
    config: &SafetyConfig,
) -> Vec<Insight> {
    effectiveness
        .iter()
        .filter(|eff| eff.shortfall_km() > 0.0)
        .map(|eff| {
            let (severity, consequence) = if eff.flown_poca_km < config.min_distance_3d_km {
                (Severity::Critical, "inside the keep-out distance")
            } else {
                (Severity::Warning, "still outside the keep-out distance")
            };
            Insight {
                severity,
                message: format!(
                    "COLA on leg {} falls {:.1} m short of its {:.0} m target in full physics: \
                     POCA {:.1} m flown, {:.1} m planned, {consequence} of {:.0} m.",
                    eff.leg_index + 1,
                    eff.shortfall_km() * KM_TO_M,
                    eff.target_distance_km * KM_TO_M,
                    eff.flown_poca_km * KM_TO_M,
                    eff.planned_poca_km * KM_TO_M,
                    config.min_distance_3d_km * KM_TO_M,
                ),
            }
        })
        .collect()
}

/// Check per-leg position error growth and produce an extrapolation insight.
///
/// Uses the pre-computed [`LegValidationSummary`] of each leg.
fn leg_error_growth_insight(
    summaries: &[LegValidationSummary],
) -> Option<Insight> {
    if summaries.len() < 2 {
        return None;
    }

    let leg_rms: Vec<f64> = summaries
        .iter()
        .map(|s| s.rms_position_error_km)
        .collect();

    let first_rms = leg_rms[0];
    let last_rms = leg_rms[leg_rms.len() - 1];
    if first_rms <= 0.0 || last_rms / first_rms <= insight_thresh::ERROR_GROWTH_RATIO_ALERT {
        return None;
    }

    let growth_ratio = last_rms / first_rms;
    let rms_strs: Vec<String> = leg_rms
        .iter()
        .map(|r| format!("{:.0}m", r * KM_TO_M))
        .collect();

    // Extrapolate next leg from last two legs' ratio
    let next_rms = if leg_rms.len() >= 2 {
        let second_to_last = leg_rms[leg_rms.len() - 2];
        if second_to_last > 0.0 {
            last_rms * (last_rms / second_to_last)
        } else {
            last_rms * growth_ratio
        }
    } else {
        last_rms * growth_ratio
    };
    let next_leg = leg_rms.len() + 1;

    let num_legs = leg_rms.len();
    Some(Insight {
        severity: Severity::Info,
        message: format!(
            "Position error grows ~{growth_ratio:.0}\u{00d7} from leg 1 to \
             leg {num_legs} ({rms} RMS). At this rate, leg {next_leg} would \
             approach ~{:.0}m error \u{2014} consider running `validate` for \
             missions beyond {num_legs} legs at this fidelity.",
            next_rms * KM_TO_M,
            rms = rms_strs.join(" \u{2192} "),
        ),
    })
}

/// Generate insights from Monte Carlo results.
///
/// Returns a list of [`Insight`] values with appropriate severity levels.
#[must_use]
pub fn mc_insights(
    report: &MonteCarloReport,
    config: &SafetyConfig,
) -> Vec<Insight> {
    let mut insights = Vec::new();
    let stats = &report.statistics;

    // Critical: collision probability > 0
    if stats.collision_probability > 0.0 {
        let n = (stats.collision_probability * f64::from(report.config.num_samples)).round();
        insights.push(Insight {
            severity: Severity::Critical,
            message: format!(
                "{:.1}% collision probability ({:.0}/{} samples violate {:.0}m keep-out). \
                 Review waypoint design urgently.",
                stats.collision_probability * insight_thresh::PERCENT_PER_UNIT,
                n,
                report.config.num_samples,
                config.min_distance_3d_km * KM_TO_M,
            ),
        });
    }

    // e/i violation rate > 0%
    if stats.ei_violation_rate > 0.0 {
        let has_collisions = stats.collision_probability > 0.0;
        let has_keepout = stats.keepout_violation_rate > 0.0;
        let rate_pct = stats.ei_violation_rate * insight_thresh::PERCENT_PER_UNIT;
        let p05_m = stats.min_ei_separation_km.as_ref().map(|ei| ei.p05 * KM_TO_M);
        let thr_m = config.min_ei_separation_km * KM_TO_M;

        // Distinguish "nominal already fails" from "dispersion-induced" via
        // a single Option: the presence of the value IS the classification,
        // so there is no defensive `unwrap_or(0.0)` to silently misrender
        // "0.0 m nominal" if a refactor breaks the coupling between the
        // predicate and the value.
        let nominal_failure_m: Option<f64> =
            report.nominal_safety.as_ref().and_then(|s| {
                let ei_km = s.passive.min_ei_separation_km;
                (ei_km < config.min_ei_separation_km).then_some(ei_km * KM_TO_M)
            });

        let p05_part = p05_m
            .map(|m| format!(" (p05 = {m:.1} m vs {thr_m:.0} m)"))
            .unwrap_or_default();

        if has_collisions || has_keepout {
            insights.push(Insight {
                severity: Severity::Critical,
                message: format!(
                    "{rate_pct:.0}% e/i violation rate{p05_part}. \
                     Operational safety is also compromised.",
                ),
            });
        } else if let Some(nom_m) = nominal_failure_m {
            // Info (not Warning) because this branch reports a nominal-inherited
            // fact, not a dispersion-induced finding. MC adds no new information
            // here — the operator already saw the nominal e/i failure in the
            // nominal report, and operational safety (3D distance) holds.
            // Dispersion-induced e/i violations (the else branch below) stay at
            // Warning because they surface findings the nominal design did not.
            insights.push(Insight {
                severity: Severity::Info,
                message: format!(
                    "{rate_pct:.0}% e/i violation rate{p05_part}. Nominal e/i separation is \
                     already {nom_m:.1} m \u{2014} the MC ensemble inherits this, it is not \
                     dispersion-induced. Operational safety (3D distance) holds (0 collisions, \
                     0 keep-out violations). If free-drift contingency is required, the nominal \
                     design \u{2014} not the MC dispersion \u{2014} needs redesign.",
                ),
            });
        } else {
            insights.push(Insight {
                severity: Severity::Warning,
                message: format!(
                    "{rate_pct:.0}% e/i violation rate{p05_part}. \
                     Operational safety holds (0 collisions, 0 keep-out violations). \
                     If free-drift contingency is required, consider increasing \
                     R-bar or cross-track offsets in waypoint design.",
                ),
            });
        }
    }

    // Convergence < 100%
    if stats.convergence_rate < 1.0 {
        let fail_pct = (1.0 - stats.convergence_rate) * insight_thresh::PERCENT_PER_UNIT;
        insights.push(Insight {
            severity: Severity::Warning,
            message: format!(
                "{fail_pct:.1}% of samples failed to converge (a re-plan found no burn, or the \
                 flight failed). Check dispersion magnitudes and targeting configuration.",
            ),
        });
    }

    // Dv spread ratio
    let dv = &stats.total_dv_km_s;
    if dv.p05 > 0.0 {
        let ratio = dv.p95 / dv.p05;
        if ratio > insight_thresh::DV_SPREAD_RATIO_ALERT {
            insights.push(Insight {
                severity: Severity::Info,
                message: format!(
                    "\u{0394}v distribution spread is {ratio:.2}\u{00d7} (p05={:.2} m/s, \
                     p95={:.2} m/s). This indicates significant sensitivity to dispersions.",
                    dv.p05 * KM_TO_M,
                    dv.p95 * KM_TO_M,
                ),
            });
        }
    }

    if let Some(insight) = mc_waypoint_growth_insight(stats, report.config.mode) {
        insights.push(insight);
    }

    if let Some(insight) = mc_waypoint_last_p95_insight(stats, report.config.mode) {
        insights.push(insight);
    }

    insights
}

/// Insight: the final waypoint's p95 miss exceeds
/// [`insight_thresh::MC_FINAL_WAYPOINT_P95_ALERT_M`].
///
/// Fires only when the last waypoint has a populated `waypoint_miss_km` entry
/// with `p95` above the cutoff. The message contrasts the last p95 against
/// WP1 p95 for scale, and suggests what reduces a miss in the given mode. Separate from [`mc_waypoint_growth_insight`], which reports the p50
/// growth *ratio* regardless of absolute scale.
///
/// # Returns
/// `None` when the ensemble has fewer than two waypoints, any first/last
/// entry is missing, or the last waypoint's p95 miss is at or below
/// [`insight_thresh::MC_FINAL_WAYPOINT_P95_ALERT_M`].
fn mc_waypoint_last_p95_insight(
    stats: &EnsembleStatistics,
    mode: MonteCarloMode,
) -> Option<Insight> {
    if stats.waypoint_miss_km.len() < 2 {
        return None;
    }
    let last_idx = stats.waypoint_miss_km.len();
    let last = stats.waypoint_miss_km.last()?.as_ref()?;
    let last_p95_km = last.p95;
    if last_p95_km * KM_TO_M <= insight_thresh::MC_FINAL_WAYPOINT_P95_ALERT_M {
        return None;
    }
    let first = stats.waypoint_miss_km.first()?.as_ref()?;
    let first_p95_m = first.p95 * KM_TO_M;
    Some(Insight {
        severity: Severity::Info,
        message: format!(
            "WP{last_idx} p95 miss is {last_p95_km:.2} km (vs {first_p95_m:.0} m at \
             WP1). In 5% of samples, the final waypoint is missed by more than that \
             \u{2014} {}.",
            miss_mitigation(mode),
        ),
    })
}

/// What makes the miss at a waypoint smaller.
const fn miss_mitigation(mode: MonteCarloMode) -> &'static str {
    match mode {
        MonteCarloMode::OpenLoop => {
            "without corrections the errors of every leg add up; fly it closed loop, or reduce \
             the start and burn errors"
        }
        MonteCarloMode::ClosedLoop => {
            "each leg starts from a new navigation fix, so this comes from the last leg alone; \
             consider better navigation, smaller burn errors or a shorter last leg"
        }
    }
}

/// Render the per-waypoint miss growth insight when the ratio exceeds the alert.
///
/// Uses the shared [`waypoint_miss_growth`] helper so the verdict reason
/// and the insight list stay in sync with a single traversal of
/// `stats.waypoint_miss_km`.
fn mc_waypoint_growth_insight(stats: &EnsembleStatistics, mode: MonteCarloMode) -> Option<Insight> {
    let growth = waypoint_miss_growth(stats)?;
    if growth.ratio <= insight_thresh::ERROR_GROWTH_RATIO_ALERT {
        return None;
    }
    let ratio = growth.ratio;
    let first_m = growth.first_p50_km * KM_TO_M;
    let last_m = growth.last_p50_km * KM_TO_M;
    let last_wp = growth.last_waypoint_index;
    Some(Insight {
        severity: Severity::Info,
        message: format!(
            "Waypoint miss distance grows {ratio:.1}\u{00d7} from WP 1 ({first_m:.0}m p50) \
             to WP {last_wp} ({last_m:.0}m p50) \u{2014} {}.",
            miss_mitigation(mode),
        ),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Vector3;
    use rpo_core::mission::{
        DispersionConfig,
        EnsembleStatistics, MonteCarloConfig, MonteCarloReport, OperationalSafety,
        PassiveSafety, PercentileStats, SafetyMetrics, ValidationReport,
    };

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

    fn default_config() -> SafetyConfig {
        SafetyConfig {
            min_distance_3d_km: 0.050,
            min_ei_separation_km: 0.100,
        }
    }

    #[test]
    fn validation_nonconservative_3d() {
        let report = ValidationReport {
            transfer: None,
            leg_points: vec![],
            max_position_error_km: 0.1,
            mean_position_error_km: 0.05,
            rms_position_error_km: 0.07,
            max_velocity_error_km_s: 0.001,
            analytical_safety: Some(make_safety(0.200, 0.170)),
            numerical_safety: make_safety(0.100, 0.170),
            chief_config: rpo_core::types::SpacecraftConfig::CUBESAT_6U,
            deputy_config: rpo_core::types::SpacecraftConfig::CUBESAT_6U,
            eclipse_validation: None,
            cola_effectiveness: vec![],
            leg_summaries: vec![],
        };

        let insights = validation_insights(&report, &default_config());
        let msg = &insights
            .iter()
            .find(|i| i.message.contains("overestimates min 3D"))
            .expect("expected non-conservative 3D insight")
            .message;

        assert!(msg.contains("vs 100 m Nyx "), "got: {msg}");
        // The rewritten template emits absolute delta + ratio.
        assert!(
            msg.contains("+100 m"),
            "expected '+100 m' absolute delta, got: {msg}"
        );
        assert!(
            msg.contains("~2.0"),
            "expected '~2.0×' ratio, got: {msg}"
        );
    }

    #[test]
    fn mc_ei_violation_produces_insight() {
        let stats = EnsembleStatistics {
            total_dv_km_s: PercentileStats::default(),
            min_rc_distance_km: None,
            min_3d_distance_km: None,
            min_ei_separation_km: None,
            waypoint_miss_km: vec![],
            collision_probability: 0.0,
            convergence_rate: 1.0,
            ei_violation_rate: 0.25,
            keepout_violation_rate: 0.0,
            dispersion_envelope: vec![],
        };
        let report = MonteCarloReport {
            config: MonteCarloConfig {
                num_samples: 100,
                dispersions: rpo_core::mission::DispersionConfig::default(),
                mode: MonteCarloMode::ClosedLoop,
                seed: Some(42),
                trajectory_steps: 50,
            },
            nominal_dv_km_s: 0.008,
            nominal_safety: None,
            statistics: stats,
            samples: vec![],
            num_failures: 0,
            elapsed_wall_s: 10.0,
            covariance_cross_check: None,
        };

        let insights = mc_insights(&report, &default_config());
        assert!(
            insights.iter().any(|i| i.message.contains("e/i violation")),
            "expected e/i insight, got: {insights:?}"
        );
    }

    #[test]
    fn mc_clean_run_no_critical_insights() {
        let stats = EnsembleStatistics {
            total_dv_km_s: PercentileStats {
                p05: 0.008,
                p95: 0.009,
                ..Default::default()
            },
            min_rc_distance_km: None,
            min_3d_distance_km: None,
            min_ei_separation_km: None,
            waypoint_miss_km: vec![],
            collision_probability: 0.0,
            convergence_rate: 1.0,
            ei_violation_rate: 0.0,
            keepout_violation_rate: 0.0,
            dispersion_envelope: vec![],
        };
        let report = MonteCarloReport {
            config: MonteCarloConfig {
                num_samples: 100,
                dispersions: rpo_core::mission::DispersionConfig::default(),
                mode: MonteCarloMode::ClosedLoop,
                seed: Some(42),
                trajectory_steps: 50,
            },
            nominal_dv_km_s: 0.008,
            nominal_safety: None,
            statistics: stats,
            samples: vec![],
            num_failures: 0,
            elapsed_wall_s: 10.0,
            covariance_cross_check: None,
        };

        let insights = mc_insights(&report, &default_config());
        assert!(
            insights.is_empty(),
            "expected no insights for clean run, got: {insights:?}"
        );
    }

    fn mc_report_with_tight_rc_plane(
        rc_p05_km: f64,
        min_3d_p05_km: f64,
    ) -> MonteCarloReport {
        let stats = EnsembleStatistics {
            total_dv_km_s: PercentileStats {
                p05: 0.008,
                p95: 0.009,
                ..PercentileStats::default()
            },
            min_rc_distance_km: Some(PercentileStats {
                p05: rc_p05_km,
                ..PercentileStats::default()
            }),
            min_3d_distance_km: Some(PercentileStats {
                p05: min_3d_p05_km,
                ..PercentileStats::default()
            }),
            min_ei_separation_km: None,
            waypoint_miss_km: vec![],
            collision_probability: 0.0,
            convergence_rate: 1.0,
            ei_violation_rate: 0.0,
            keepout_violation_rate: 0.0,
            dispersion_envelope: vec![],
        };
        MonteCarloReport {
            config: MonteCarloConfig {
                num_samples: 100,
                dispersions: DispersionConfig::default(),
                mode: MonteCarloMode::ClosedLoop,
                seed: Some(42),
                trajectory_steps: 50,
            },
            nominal_dv_km_s: 0.008,
            nominal_safety: None,
            statistics: stats,
            samples: vec![],
            num_failures: 0,
            elapsed_wall_s: 10.0,
            covariance_cross_check: None,
        }
    }

    #[test]
    fn mc_insights_does_not_compare_rc_plane_p05_against_3d_keepout() {
        // Build an EnsembleStatistics with a very tight R/C-plane p05 (15 m)
        // but a healthy 3D p05 (131.6 m). The R/C-plane p05 is below the 50 m
        // 3D keep-out, but the 3D distance is not — the renderer must not
        // conflate the two. No insight should reference 'R/C-plane' or
        // 'breach safety'.
        let report = mc_report_with_tight_rc_plane(
            /* rc_p05_km = */ 0.015,
            /* min_3d_p05_km = */ 0.1316,
        );
        let config = SafetyConfig {
            min_distance_3d_km: 0.050,
            min_ei_separation_km: 0.100,
        };

        let insights = mc_insights(&report, &config);
        for insight in &insights {
            assert!(
                !insight.message.contains("R/C-plane"),
                "R/C-plane insight must be removed: {}",
                insight.message
            );
            assert!(
                !insight.message.contains("breach safety"),
                "'breach safety' phrasing must be removed: {}",
                insight.message
            );
        }
    }

    #[test]
    fn cola_short_of_its_target_is_critical_only_inside_the_keep_out() {
        let config = default_config(); // keep-out 50 m
        let flown = |flown_poca_km: f64| ColaEffectivenessEntry {
            leg_index: 2,
            planned_poca_km: 0.1,
            flown_poca_km,
            target_distance_km: 0.1,
        };
        let insights = cola_effectiveness_insights(
            &[flown(0.102), flown(0.098), flown(0.049)],
            &config,
        );
        let severities: Vec<Severity> = insights.iter().map(|i| i.severity).collect();
        assert_eq!(severities, [Severity::Warning, Severity::Critical]);
        assert!(insights[0].message.contains("leg 3 falls 2.0 m short"), "{}", insights[0].message);
    }

    #[test]
    fn severity_markdown_prefixes_are_canonical() {
        assert_eq!(Severity::Critical.markdown_prefix(), "**CRITICAL:**");
        assert_eq!(Severity::Warning.markdown_prefix(), "**Warning:**");
        assert_eq!(Severity::Info.markdown_prefix(), "**Insight:**");
    }
}
