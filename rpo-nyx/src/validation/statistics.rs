//! Aggregate report statistics for validation comparisons.

use rpo_core::mission::types::{LegValidationSummary, ValidationPoint};

/// Aggregate error statistics from analytical vs numerical trajectory comparison.
///
/// Intermediate between per-leg [`LegValidationSummary`] and the final
/// [`ValidationReport`](rpo_core::mission::types::ValidationReport) fields.
/// Produced by [`compute_report_statistics`] and consumed when populating the report.
pub(super) struct ReportStatistics {
    /// Maximum position error across all points (km).
    pub(super) max_position_error_km: f64,
    /// Mean position error across all points (km).
    pub(super) mean_position_error_km: f64,
    /// RMS position error across all points (km).
    pub(super) rms_position_error_km: f64,
    /// Maximum velocity error across all points (km/s).
    pub(super) max_velocity_error_km_s: f64,
}

/// Derive aggregate report statistics from pre-computed per-leg summaries.
///
/// Folds per-leg max/mean/rms into global statistics in a single pass over
/// the summaries (the raw `leg_points` are not re-traversed). Returns
/// zero-valued statistics when all summaries have `num_points == 0`.
///
/// # Invariants
/// - Summaries must have consistent `mean`/`rms`/`num_points` values
///   (i.e., produced by [`compute_leg_summaries`])
pub(super) fn compute_report_statistics(summaries: &[LegValidationSummary]) -> ReportStatistics {
    let mut max_pos = 0.0_f64;
    let mut max_vel = 0.0_f64;
    let mut weighted_sum_pos = 0.0_f64;
    let mut weighted_sum_pos_sq = 0.0_f64;
    let mut total_count = 0_u32;

    for s in summaries {
        if s.num_points == 0 {
            continue;
        }
        let n = f64::from(s.num_points);
        max_pos = max_pos.max(s.max_position_error_km);
        max_vel = max_vel.max(s.max_velocity_error_km_s);
        // Recover per-leg sum and sum-of-squares from mean and rms:
        //   mean = sum / n  =>  sum = mean * n
        //   rms  = sqrt(sum_sq / n)  =>  sum_sq = rms^2 * n
        weighted_sum_pos += s.mean_position_error_km * n;
        weighted_sum_pos_sq += s.rms_position_error_km * s.rms_position_error_km * n;
        total_count += s.num_points;
    }

    if total_count == 0 {
        return ReportStatistics {
            max_position_error_km: 0.0,
            mean_position_error_km: 0.0,
            rms_position_error_km: 0.0,
            max_velocity_error_km_s: 0.0,
        };
    }
    let total = f64::from(total_count);
    ReportStatistics {
        max_position_error_km: max_pos,
        mean_position_error_km: weighted_sum_pos / total,
        rms_position_error_km: (weighted_sum_pos_sq / total).sqrt(),
        max_velocity_error_km_s: max_vel,
    }
}

/// Compute per-leg validation summaries.
///
/// Returns one [`LegValidationSummary`] per leg. Empty legs produce zero-valued
/// summaries. Uses [`BasicStats`]
/// from the shared statistics primitive for the position-error reduction.
pub(super) fn compute_leg_summaries(
    leg_points: &[Vec<ValidationPoint>],
) -> Vec<LegValidationSummary> {
    leg_points
        .iter()
        .map(|points| {
            let pos_errors: Vec<f64> = points.iter().map(|p| p.position_error_km).collect();
            let max_vel = points.iter().map(|p| p.velocity_error_km_s).fold(0.0, f64::max);

            match crate::statistics::BasicStats::from_slice(&pos_errors) {
                Some(stats) => LegValidationSummary {
                    max_position_error_km: stats.max,
                    mean_position_error_km: stats.mean,
                    rms_position_error_km: stats.rms,
                    max_velocity_error_km_s: max_vel,
                    num_points: u32::try_from(stats.count).unwrap_or(u32::MAX),
                },
                None => LegValidationSummary {
                    max_position_error_km: 0.0,
                    mean_position_error_km: 0.0,
                    rms_position_error_km: 0.0,
                    max_velocity_error_km_s: 0.0,
                    num_points: 0,
                },
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use rpo_core::constants::{TEST_F64_EXACT_ARITHMETIC_TOL, TEST_F64_SQRT_ACCUMULATION_TOL};
    use rpo_core::mission::types::ValidationPoint;
    use rpo_core::types::RICState;

    /// Verify `compute_report_statistics` derives correct aggregates from leg summaries.
    ///
    /// Two legs: leg 0 has 3 points (max=3.0, mean=2.0, rms=sqrt(14/3), `max_vel=0.03`),
    /// leg 1 has 2 points (max=2.0, mean=1.5, `max_vel=0.02`).
    /// Global: max=3.0, mean=(2.0*3+1.5*2)/5=1.8, `max_vel=0.03`.
    /// Also verifies empty input returns zeros.
    #[test]
    fn report_statistics_from_summaries() {
        use rpo_core::mission::types::LegValidationSummary;

        let summaries = vec![
            LegValidationSummary {
                max_position_error_km: 3.0,
                mean_position_error_km: 2.0,
                rms_position_error_km: (14.0_f64 / 3.0).sqrt(),
                max_velocity_error_km_s: 0.03,
                num_points: 3,
            },
            LegValidationSummary {
                max_position_error_km: 2.0,
                mean_position_error_km: 1.5,
                rms_position_error_km: (2.5_f64).sqrt(), // sqrt((1+4)/2)
                max_velocity_error_km_s: 0.02,
                num_points: 2,
            },
        ];

        let stats = super::compute_report_statistics(&summaries);

        assert!(
            (stats.max_position_error_km - 3.0).abs() < TEST_F64_EXACT_ARITHMETIC_TOL,
            "max_pos = {}, expected 3.0", stats.max_position_error_km
        );
        // Global mean = (2.0*3 + 1.5*2) / 5 = 9.0/5 = 1.8
        assert!(
            (stats.mean_position_error_km - 1.8).abs() < TEST_F64_EXACT_ARITHMETIC_TOL,
            "mean_pos = {}, expected 1.8", stats.mean_position_error_km
        );
        // Global rms = sqrt((14/3*3 + 2.5*2) / 5) = sqrt((14+5)/5) = sqrt(19/5)
        let expected_rms = (19.0_f64 / 5.0).sqrt();
        assert!(
            (stats.rms_position_error_km - expected_rms).abs() < TEST_F64_SQRT_ACCUMULATION_TOL,
            "rms_pos = {}, expected {expected_rms}", stats.rms_position_error_km
        );
        assert!(
            (stats.max_velocity_error_km_s - 0.03).abs() < TEST_F64_EXACT_ARITHMETIC_TOL,
            "max_vel = {}, expected 0.03", stats.max_velocity_error_km_s
        );

        // Empty input returns structural zeros (default-initialized f64, never
        // subject to arithmetic that could yield -0.0), so bit-pattern equality
        // against `+0.0` is the exact contract.
        let empty = super::compute_report_statistics(&[]);
        assert_eq!(empty.max_position_error_km.to_bits(), 0_u64, "empty max_pos");
        assert_eq!(empty.mean_position_error_km.to_bits(), 0_u64, "empty mean_pos");
        assert_eq!(empty.rms_position_error_km.to_bits(), 0_u64, "empty rms_pos");
        assert_eq!(empty.max_velocity_error_km_s.to_bits(), 0_u64, "empty max_vel");
    }

    /// Verify all-zero summaries produce zero aggregate.
    #[test]
    fn report_statistics_all_zero_points() {
        use rpo_core::mission::types::LegValidationSummary;

        let summaries = vec![LegValidationSummary {
            max_position_error_km: 0.0,
            mean_position_error_km: 0.0,
            rms_position_error_km: 0.0,
            max_velocity_error_km_s: 0.0,
            num_points: 0,
        }];

        let stats = super::compute_report_statistics(&summaries);
        // All-zero summaries: no arithmetic path can yield -0.0, so +0.0 bits.
        assert_eq!(stats.max_position_error_km.to_bits(), 0_u64);
        assert_eq!(stats.mean_position_error_km.to_bits(), 0_u64);
    }

    /// Verify `compute_leg_summaries` computes each leg by itself.
    #[test]
    fn leg_summaries_per_leg() {
        let make = |pos_err: f64, vel_err: f64| ValidationPoint {
            elapsed_s: 0.0,
            analytical_ric: RICState {
                position_ric_km: Vector3::zeros(),
                velocity_ric_km_s: Vector3::zeros(),
            },
            numerical_ric: RICState {
                position_ric_km: Vector3::zeros(),
                velocity_ric_km_s: Vector3::zeros(),
            },
            position_error_km: pos_err,
            velocity_error_km_s: vel_err,
        };
        let legs = vec![
            vec![make(1.0, 0.01), make(3.0, 0.03), make(2.0, 0.02)],
            vec![make(1.0, 0.02), make(2.0, 0.01)],
        ];
        let summaries = super::compute_leg_summaries(&legs);
        assert_eq!(summaries.len(), 2);
        for (summary, [max, mean, rms, max_vel], count) in [
            (&summaries[0], [3.0, 2.0, (14.0_f64 / 3.0).sqrt(), 0.03], 3),
            (&summaries[1], [2.0, 1.5, 2.5_f64.sqrt(), 0.02], 2),
        ] {
            let off = |found: f64, expected: f64| (found - expected).abs();
            assert!(off(summary.max_position_error_km, max) < TEST_F64_EXACT_ARITHMETIC_TOL);
            assert!(off(summary.mean_position_error_km, mean) < TEST_F64_EXACT_ARITHMETIC_TOL);
            assert!(off(summary.rms_position_error_km, rms) < TEST_F64_SQRT_ACCUMULATION_TOL);
            assert!(off(summary.max_velocity_error_km_s, max_vel) < TEST_F64_EXACT_ARITHMETIC_TOL);
            assert_eq!(summary.num_points, count);
        }
    }

    /// Empty input produces empty summaries.
    #[test]
    fn leg_summaries_empty() {
        let summaries = super::compute_leg_summaries(&[]);
        assert!(summaries.is_empty());
    }

    /// A leg with no points produces a zero-valued summary.
    #[test]
    fn leg_summaries_empty_leg() {
        let summaries = super::compute_leg_summaries(&[vec![]]);
        assert_eq!(summaries.len(), 1);
        assert_eq!(summaries[0].num_points, 0);
        assert_eq!(summaries[0].max_position_error_km.to_bits(), 0_u64);
    }
}
