//! Analytical vs numerical eclipse validation: flown intervals, matching, and comparison.

use std::sync::Arc;

use anise::prelude::Almanac;
use hifitime::Epoch;
use nalgebra::Vector3;

use rpo_core::elements::eclipse::{
    compute_eclipse_state, find_eclipse_intervals, sun_position_eci_km,
};
use rpo_core::types::{EclipseInterval, EclipseState, EclipseSummary};

use rpo_core::mission::types::{
    EclipseIntervalComparison, EclipseValidation, EclipseValidationPoint,
};

use super::errors::ValidationError;
use crate::nyx_bridge::{query_anise_sun, state_on_path, TimedState};

/// Per-sample eclipse data collected during nyx propagation for later comparison.
pub(super) struct EclipseSample {
    /// Elapsed time since mission start (seconds).
    pub(super) elapsed_s: f64,
    /// Epoch at this sample.
    pub(super) epoch: Epoch,
    /// ANISE eclipse percentage (0-100).
    pub(super) numerical_pct: f64,
    /// Sun position in ECI J2000 (km) from ANISE.
    pub(super) anise_sun_eci_km: Vector3<f64>,
    /// Chief position in ECI J2000 (km) at this sample.
    pub(super) chief_eci_km: Vector3<f64>,
}

/// Find when the chief is in shadow on its flown path, with the ANISE Sun.
///
/// Searches between samples, so the times do not depend on the sampling. ANISE
/// uses the same conical shadow model as the plan (see
/// [`compute_eclipse_state`]), which leaves the flown path and the Sun position
/// as the differences that the validation measures.
///
/// # Arguments
/// * `chief_path` -- Every flown chief sample of the mission, in time order,
///   timed from mission start.
/// * `almanac` -- ANISE almanac with the Sun's ephemeris.
///
/// # Errors
/// - [`ValidationError::EmptyTrajectory`] without samples.
/// - [`ValidationError::NyxBridge`] if the almanac has no Sun position.
pub(super) fn find_flown_eclipses(
    chief_path: &[TimedState],
    almanac: &Arc<Almanac>,
) -> Result<EclipseSummary, ValidationError> {
    let (Some(first), Some(last)) = (chief_path.first(), chief_path.last()) else {
        return Err(ValidationError::EmptyTrajectory);
    };
    find_eclipse_intervals(
        first.state.epoch,
        last.elapsed_s,
        |elapsed_s| {
            state_on_path(chief_path, elapsed_s).ok_or(ValidationError::EmptyTrajectory)
        },
        |epoch| Ok(query_anise_sun(epoch, almanac)?),
    )
}

/// Time for which two intervals overlap (seconds), negative if they do not.
fn overlap_s(a: &EclipseInterval, b: &EclipseInterval) -> f64 {
    (a.end.min(b.end) - a.start.max(b.start)).to_seconds()
}

/// Match each analytical eclipse interval with the numerical one that overlaps
/// it the longest.
///
/// Intervals that overlap nothing are different eclipses, not one with a large
/// timing error, so they are counted separately.
///
/// # Arguments
/// * `analytical` -- The analytical eclipse summary containing intervals to match.
/// * `numerical` -- The numerical eclipse intervals to match against.
///
/// # Returns
/// A tuple of `(comparisons, unmatched_count)` where `comparisons` contains
/// one entry per matched pair and `unmatched_count` is the number of intervals
/// that could not be paired.
fn match_eclipse_intervals(
    analytical: &EclipseSummary,
    numerical: &[EclipseInterval],
) -> (Vec<EclipseIntervalComparison>, usize) {
    let mut unmatched: Vec<&EclipseInterval> = numerical.iter().collect();
    let mut comparisons = Vec::new();
    for planned in &analytical.intervals {
        let best = unmatched
            .iter()
            .enumerate()
            .map(|(i, flown)| (i, overlap_s(planned, flown)))
            .filter(|(_, overlap)| *overlap > 0.0)
            .max_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((i, _)) = best {
            let flown = unmatched.remove(i);
            comparisons.push(EclipseIntervalComparison {
                analytical_start: planned.start,
                numerical_start: flown.start,
                entry_error_s: (planned.start - flown.start).to_seconds(),
                analytical_end: planned.end,
                numerical_end: flown.end,
                exit_error_s: (planned.end - flown.end).to_seconds(),
                duration_error_s: planned.duration_s - flown.duration_s,
            });
        }
    }
    let unmatched_count = analytical.intervals.len() - comparisons.len() + unmatched.len();
    (comparisons, unmatched_count)
}

/// Build eclipse validation from collected ANISE samples and analytical eclipse data.
///
/// Compares per-point analytical (Meeus) vs numerical (ANISE) Sun direction and
/// eclipse state, matches eclipse intervals, and computes aggregate statistics.
///
/// Returns `None` if there are no eclipse samples.
pub(super) fn build_eclipse_validation(
    eclipse_data: &rpo_core::types::MissionEclipseData,
    eclipse_samples: &[EclipseSample],
    numerical_intervals: &[EclipseInterval],
) -> Option<EclipseValidation> {
    if eclipse_samples.is_empty() {
        return None;
    }

    // Build per-point comparison
    let mut ev_points = Vec::with_capacity(eclipse_samples.len());
    let mut sum_sun_err = 0.0_f64;
    let mut max_sun_err = 0.0_f64;

    for sample in eclipse_samples {
        // Analytical Sun position at this epoch (Meeus Ch. 25)
        let meeus_sun = sun_position_eci_km(sample.epoch);
        let meeus_sun_dir = meeus_sun.normalize();
        let anise_sun_dir = sample.anise_sun_eci_km.normalize();
        let sun_err = meeus_sun_dir
            .dot(&anise_sun_dir)
            .clamp(-1.0, 1.0)
            .acos();

        // Analytical eclipse state at nyx chief position using Meeus Sun
        let analytical_state = compute_eclipse_state(&sample.chief_eci_km, &meeus_sun);
        let analytical_pct = match analytical_state {
            EclipseState::Sunlit => 0.0,
            EclipseState::Penumbra { shadow_fraction } => shadow_fraction * 100.0,
            EclipseState::Umbra => 100.0,
        };

        let pct_err = (analytical_pct - sample.numerical_pct).abs();
        max_sun_err = max_sun_err.max(sun_err);
        sum_sun_err += sun_err;

        ev_points.push(EclipseValidationPoint {
            elapsed_s: sample.elapsed_s,
            analytical_eclipse_pct: analytical_pct,
            numerical_eclipse_pct: sample.numerical_pct,
            eclipse_pct_error: pct_err,
            sun_direction_error_rad: sun_err,
        });
    }

    // Match analytical vs numerical intervals
    let (comparisons, unmatched) =
        match_eclipse_intervals(&eclipse_data.summary, numerical_intervals);

    // Compute aggregate statistics
    let n = ev_points.len();
    let mean_sun_err = if n == 0 {
        0.0
    } else {
        sum_sun_err / f64::from(u32::try_from(n).ok()?)
    };
    let max_timing = comparisons
        .iter()
        .flat_map(|c| [c.entry_error_s.abs(), c.exit_error_s.abs()])
        .fold(0.0_f64, f64::max);
    let mean_timing = if comparisons.is_empty() {
        0.0
    } else {
        let sum: f64 = comparisons
            .iter()
            .flat_map(|c| [c.entry_error_s.abs(), c.exit_error_s.abs()])
            .sum();
        let denom = 2.0 * f64::from(u32::try_from(comparisons.len()).ok()?);
        sum / denom
    };
    let matched_count = comparisons.len();

    Some(EclipseValidation {
        points: ev_points,
        interval_comparisons: comparisons,
        max_sun_direction_error_rad: max_sun_err,
        mean_sun_direction_error_rad: mean_sun_err,
        max_timing_error_s: max_timing,
        mean_timing_error_s: mean_timing,
        analytical_interval_count: eclipse_data.summary.intervals.len(),
        numerical_interval_count: numerical_intervals.len(),
        matched_interval_count: matched_count,
        unmatched_interval_count: unmatched,
    })
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use crate::nyx_bridge;
    use rpo_core::constants::{
        ECLIPSE_TIMING_VALIDATION_TOL_S, MOON_DIRECTION_VALIDATION_TOL_RAD,
        SUN_DIRECTION_VALIDATION_TOL_RAD,
    };
    use rpo_core::test_helpers::test_epoch;

    use crate::validation::test_scenario;

    // Named tolerance constants for eclipse validation tests

    /// Serde roundtrip precision for f64 fields. JSON serialization
    /// preserves full f64 precision; 1e-15 is at machine epsilon.
    const SERDE_ROUNDTRIP_TOL: f64 = 1e-15;

    /// Eclipse interval matching: entry/exit/duration error for
    /// exact-match test cases. 1e-10 s for identical intervals.
    const INTERVAL_EXACT_MATCH_TOL_S: f64 = 1e-10;

    /// Shift of flown eclipse times with the sample spacing (s): interpolating
    /// samples up to 0.1 rad apart moves the chief by less than 2 m, 0.3 ms.
    const SAMPLING_SHIFT_TOL_S: f64 = 1.0e-3;

    /// Time within which ANISE's shadow model switches where ours does (s). Both
    /// use the same cones, with slightly different radii for Sun and Earth.
    const ANISE_SHADOW_AGREEMENT_S: f64 = 0.05;

    #[test]
    fn eclipse_validation_serde_roundtrip() {
        use rpo_core::mission::types::EclipseValidationPoint;

        let point = EclipseValidationPoint {
            elapsed_s: 100.0,
            analytical_eclipse_pct: 0.0,
            numerical_eclipse_pct: 0.5,
            eclipse_pct_error: 0.5,
            sun_direction_error_rad: 1e-4,
        };
        let json = serde_json::to_string(&point).unwrap();
        let recovered: EclipseValidationPoint = serde_json::from_str(&json).unwrap();
        assert!(
            (recovered.elapsed_s - 100.0).abs() < SERDE_ROUNDTRIP_TOL,
            "elapsed_s roundtrip"
        );
        assert!(
            (recovered.eclipse_pct_error - 0.5).abs() < SERDE_ROUNDTRIP_TOL,
            "eclipse_pct_error roundtrip"
        );
    }

    // =========================================================================
    // Eclipse Interval Matching Tests
    // =========================================================================

    /// Helper to create an `EclipseInterval` for testing.
    fn make_eclipse_interval(start_s: f64, end_s: f64) -> rpo_core::types::EclipseInterval {
        use rpo_core::types::{EclipseInterval, EclipseState};
        let base = rpo_core::test_helpers::test_epoch();
        EclipseInterval {
            start: base + hifitime::Duration::from_seconds(start_s),
            end: base + hifitime::Duration::from_seconds(end_s),
            duration_s: end_s - start_s,
            state: EclipseState::Umbra,
            umbra: Vec::new(),
        }
    }

    /// Helper to create an `EclipseSummary` from intervals.
    fn make_eclipse_summary(
        intervals: Vec<rpo_core::types::EclipseInterval>,
    ) -> rpo_core::types::EclipseSummary {
        let total = intervals.iter().map(|i| i.duration_s).sum::<f64>();
        rpo_core::types::EclipseSummary {
            intervals,
            total_shadow_duration_s: total,
            time_in_shadow_fraction: 0.0,
            max_shadow_duration_s: 0.0,
        }
    }

    #[test]
    fn eclipse_interval_matching_exact() {
        let intervals = vec![
            make_eclipse_interval(100.0, 200.0),
            make_eclipse_interval(500.0, 600.0),
        ];
        let summary = make_eclipse_summary(intervals.clone());

        let (comparisons, unmatched) = super::match_eclipse_intervals(&summary, &intervals);

        assert_eq!(comparisons.len(), 2, "should match both intervals");
        assert_eq!(unmatched, 0, "no unmatched intervals");
        for c in &comparisons {
            assert!(
                c.entry_error_s.abs() < INTERVAL_EXACT_MATCH_TOL_S,
                "entry error should be zero"
            );
            assert!(c.exit_error_s.abs() < INTERVAL_EXACT_MATCH_TOL_S, "exit error should be zero");
            assert!(
                c.duration_error_s.abs() < INTERVAL_EXACT_MATCH_TOL_S,
                "duration error should be zero"
            );
        }
    }

    #[test]
    fn eclipse_interval_matching_shifted() {
        let analytical = vec![make_eclipse_interval(100.0, 200.0)];
        let numerical = vec![make_eclipse_interval(102.0, 198.0)];
        let summary = make_eclipse_summary(analytical);

        let (comparisons, unmatched) = super::match_eclipse_intervals(&summary, &numerical);

        assert_eq!(comparisons.len(), 1);
        assert_eq!(unmatched, 0);
        // analytical starts 2s before numerical -> entry_error = 100 - 102 = -2.0
        assert!(
            (comparisons[0].entry_error_s - (-2.0)).abs() < INTERVAL_EXACT_MATCH_TOL_S,
            "entry_error = {}, expected -2.0",
            comparisons[0].entry_error_s
        );
        // analytical ends 2s after numerical -> exit_error = 200 - 198 = 2.0
        assert!(
            (comparisons[0].exit_error_s - 2.0).abs() < INTERVAL_EXACT_MATCH_TOL_S,
            "exit_error = {}, expected 2.0",
            comparisons[0].exit_error_s
        );
    }

    /// Eclipses on only one side are not paired with a different eclipse.
    #[test]
    fn eclipse_intervals_without_overlap_stay_unmatched() {
        let summary = make_eclipse_summary(vec![
            make_eclipse_interval(0.0, 5.0),
            make_eclipse_interval(100.0, 200.0),
            make_eclipse_interval(900.0, 1000.0),
        ]);
        let numerical = vec![
            make_eclipse_interval(101.0, 200.0),
            make_eclipse_interval(500.0, 600.0),
            make_eclipse_interval(901.0, 1000.0),
        ];

        let (comparisons, unmatched) = super::match_eclipse_intervals(&summary, &numerical);

        assert_eq!(comparisons.len(), 2);
        assert_eq!(unmatched, 2, "one on each side");
        for c in &comparisons {
            assert!((c.entry_error_s + 1.0).abs() < INTERVAL_EXACT_MATCH_TOL_S);
        }
    }

    #[test]
    fn eclipse_comparison_point_construction() {
        use rpo_core::mission::types::EclipseValidationPoint;

        let point = EclipseValidationPoint {
            elapsed_s: 100.0,
            analytical_eclipse_pct: 0.0,
            numerical_eclipse_pct: 50.0,
            eclipse_pct_error: 50.0,
            sun_direction_error_rad: 1e-4,
        };
        assert!((point.eclipse_pct_error - 50.0).abs() < SERDE_ROUNDTRIP_TOL);
        assert!((point.sun_direction_error_rad - 1e-4).abs() < SERDE_ROUNDTRIP_TOL);
    }

    // =========================================================================
    // Eclipse Validation Integration Tests (require MetaAlmanac)
    // =========================================================================

    /// Full multi-waypoint mission with eclipse validation.
    /// Verifies that `validate_mission_nyx()` produces eclipse validation data
    /// and that Sun direction and timing errors are within tolerances.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn validate_eclipse_full_mission() {
        use rpo_core::mission::config::MissionConfig;
        use rpo_core::mission::types::Waypoint;
        use rpo_core::propagation::PropagationModel;
        use rpo_core::types::SpacecraftConfig;

        use test_scenario::{
            assert_eclipse_agreement, iss_formation_roe, plan_mission, validate_planned,
            DEFAULT_VALIDATION_SAMPLES_PER_LEG, PlanAndValidateInput, ValidationContext,
        };

        let formation_roe = iss_formation_roe(0.3, -0.2, 0.2, 0.0);
        let ctx = ValidationContext::iss_with_formation(&formation_roe);
        let period = ctx.chief_elements.period().unwrap();
        let tof = 0.75 * period;
        let waypoints = [
            Waypoint {
                position_ric_km: Vector3::new(0.5, 3.0, 0.5),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
                cola: None,
            },
            Waypoint {
                position_ric_km: Vector3::new(1.0, -2.0, 1.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
                cola: None,
            },
            Waypoint {
                position_ric_km: Vector3::new(0.0, 1.0, 0.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
                cola: None,
            },
        ];

        let input = PlanAndValidateInput {
            waypoints: &waypoints,
            config: &MissionConfig::default(),
            propagator: &PropagationModel::J2Stm,
            chief_config: SpacecraftConfig::SERVICER_500KG,
            deputy_config: SpacecraftConfig::SERVICER_500KG,
            samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
        };

        let mission = plan_mission(&ctx, &input);

        // Verify eclipse data was computed as a side effect of planning.
        assert!(
            mission.eclipse.is_some(),
            "mission should have eclipse data"
        );

        let report = validate_planned(&ctx, &mission, &input);
        assert_eclipse_agreement(&report);
        let eclipse = report.eclipse_validation.unwrap();
        eprintln!(
            "eclipse timing: max {:.3} s, mean {:.3} s",
            eclipse.max_timing_error_s, eclipse.mean_timing_error_s
        );
        assert_eq!(eclipse.unmatched_interval_count, 0);

        // The flown times do not depend on how many samples are reported.
        let sparse = validate_planned(
            &ctx,
            &mission,
            &PlanAndValidateInput { samples_per_leg: 3, ..input },
        );
        let sparse = sparse.eclipse_validation.unwrap();
        assert_eq!(sparse.interval_comparisons.len(), eclipse.interval_comparisons.len());
        for (a, b) in sparse.interval_comparisons.iter().zip(&eclipse.interval_comparisons) {
            for (a, b) in [(a.numerical_start, b.numerical_start), (a.numerical_end, b.numerical_end)] {
                let shift_s = (a - b).to_seconds().abs();
                assert!(shift_s < SAMPLING_SHIFT_TOL_S, "shifted by {shift_s} s");
            }
        }
    }

    /// Flown entry and exit are where ANISE's own shadow model switches, for
    /// penumbra and umbra.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn flown_eclipses_agree_with_anise_shadow_model() {
        use anise::constants::frames::EARTH_J2000 as ANISE_EARTH_J2000;
        use rpo_core::elements::mean_to_state;
        use rpo_core::propagation::keplerian::propagate_keplerian;

        let almanac = nyx_bridge::shared_almanac_for_tests();
        let earth = almanac.frame_info(ANISE_EARTH_J2000).unwrap();
        let chief = mean_to_state(&rpo_core::test_helpers::iss_like_elements(), test_epoch());
        let path: Vec<nyx_bridge::TimedState> = propagate_keplerian(&chief.unwrap(), 11_200.0, 140)
            .unwrap()
            .into_iter()
            .map(|state| nyx_bridge::TimedState {
                elapsed_s: (state.epoch - test_epoch()).to_seconds(),
                state,
            })
            .collect();

        let eclipses = super::find_flown_eclipses(&path, &almanac).unwrap();
        let percentage = |epoch: hifitime::Epoch, offset_s: f64| {
            let elapsed_s = (epoch - test_epoch()).to_seconds() + offset_s;
            let state = nyx_bridge::state_on_path(&path, elapsed_s).unwrap();
            nyx_bridge::query_anise_eclipse(nyx_bridge::state_to_orbit(&state), earth, &almanac)
                .unwrap()
                .0
        };
        assert!(eclipses.intervals.len() >= 2);
        // The first and last may be cut off by the ends of the path.
        for interval in &eclipses.intervals[1..eclipses.intervals.len() - 1] {
            let umbra = &interval.umbra[0];
            let d = ANISE_SHADOW_AGREEMENT_S;
            assert!(percentage(interval.start, -d) <= 0.0 && percentage(interval.start, d) > 0.0);
            assert!(percentage(interval.end, -d) > 0.0 && percentage(interval.end, d) <= 0.0);
            assert!(percentage(umbra.start, -d) < 100.0 && percentage(umbra.start, d) >= 100.0);
            assert!(percentage(umbra.end, -d) >= 100.0 && percentage(umbra.end, d) < 100.0);
        }
    }

    /// Meeus Sun position vs ANISE DE440s over 24 hours.
    /// Validates that the analytical Sun ephemeris (Meeus Ch. 25) agrees
    /// with the high-fidelity ANISE ephemeris within the stated accuracy.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn validate_sun_direction_accuracy() {
        use rpo_core::elements::eclipse::sun_position_eci_km;
        use anise::constants::frames::{SUN_J2000, EARTH_J2000 as ANISE_EARTH_J2000};

        let almanac = nyx_bridge::shared_almanac_for_tests();
        let base_epoch = test_epoch();

        let mut max_err = 0.0_f64;
        let mut sum_err = 0.0_f64;
        let n_samples = 864; // 24 hours at 100s intervals

        for i in 0..n_samples {
            let dt = f64::from(i) * 100.0;
            let epoch = base_epoch + hifitime::Duration::from_seconds(dt);

            // Analytical (Meeus)
            let meeus_sun = sun_position_eci_km(epoch);
            let meeus_dir = meeus_sun.normalize();

            // Numerical (ANISE DE440s)
            let sun_state = almanac
                .translate(SUN_J2000, ANISE_EARTH_J2000, epoch, None)
                .expect("Sun translate should succeed");
            let anise_dir = Vector3::new(
                sun_state.radius_km.x,
                sun_state.radius_km.y,
                sun_state.radius_km.z,
            )
            .normalize();

            let err = meeus_dir.dot(&anise_dir).clamp(-1.0, 1.0).acos();
            max_err = max_err.max(err);
            sum_err += err;
        }

        let mean_err = sum_err / f64::from(n_samples);
        eprintln!(
            "Sun direction accuracy (24h, 100s intervals):"
        );
        eprintln!("  max: {:.6} deg", max_err.to_degrees());
        eprintln!("  mean: {:.6} deg", mean_err.to_degrees());

        assert!(
            max_err < SUN_DIRECTION_VALIDATION_TOL_RAD,
            "max Sun direction error = {:.6} deg (expected < {:.4} deg)",
            max_err.to_degrees(),
            SUN_DIRECTION_VALIDATION_TOL_RAD.to_degrees(),
        );
    }

    /// Meeus Moon position vs ANISE DE440s over 24 hours.
    /// Validates that the analytical Moon ephemeris (Meeus Ch. 47, truncated)
    /// agrees with the high-fidelity ANISE ephemeris within the stated accuracy.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn validate_moon_direction_accuracy() {
        use rpo_core::elements::eclipse::moon_position_eci_km;
        use anise::constants::frames::{MOON_J2000, EARTH_J2000 as ANISE_EARTH_J2000};

        let almanac = nyx_bridge::shared_almanac_for_tests();
        let base_epoch = test_epoch();

        let mut max_err = 0.0_f64;
        let mut sum_err = 0.0_f64;
        let n_samples = 864; // 24 hours at 100s intervals

        for i in 0..n_samples {
            let dt = f64::from(i) * 100.0;
            let epoch = base_epoch + hifitime::Duration::from_seconds(dt);

            // Analytical (Meeus Ch. 47 truncated)
            let meeus_moon = moon_position_eci_km(epoch);
            let meeus_dir = meeus_moon.normalize();

            // Numerical (ANISE DE440s)
            let moon_state = almanac
                .translate(MOON_J2000, ANISE_EARTH_J2000, epoch, None)
                .expect("Moon translate should succeed");
            let anise_dir = Vector3::new(
                moon_state.radius_km.x,
                moon_state.radius_km.y,
                moon_state.radius_km.z,
            )
            .normalize();

            let err = meeus_dir.dot(&anise_dir).clamp(-1.0, 1.0).acos();
            max_err = max_err.max(err);
            sum_err += err;
        }

        let mean_err = sum_err / f64::from(n_samples);
        eprintln!(
            "Moon direction accuracy (24h, 100s intervals):"
        );
        eprintln!("  max: {:.6} deg", max_err.to_degrees());
        eprintln!("  mean: {:.6} deg", mean_err.to_degrees());

        assert!(
            max_err < MOON_DIRECTION_VALIDATION_TOL_RAD,
            "max Moon direction error = {:.6} deg (expected < {:.4} deg)",
            max_err.to_degrees(),
            MOON_DIRECTION_VALIDATION_TOL_RAD.to_degrees(),
        );
    }

    /// Guard against order-of-magnitude edits to the eclipse validation
    /// tolerances. If a single-character typo widens (e.g. `3.5e-4` →
    /// `3.5e4`) or narrows a tolerance, this test fails before the typo
    /// masks a real bug in downstream eclipse-agreement assertions.
    ///
    /// The `assert!` expressions are intentionally const-folded: the
    /// whole point of this test is to fail if a future edit pushes a
    /// constant out of its physical band, which is exactly the case
    /// `clippy::assertions_on_constants` flags. Allow the lint.
    #[test]
    #[allow(clippy::assertions_on_constants)]
    fn eclipse_validation_tolerances_are_reasonable() {
        // Physical band: between 10 µrad (tighter than any realistic
        // JPL ephemeris error) and 1 mrad (coarser than any mission
        // would tolerate).
        assert!(
            SUN_DIRECTION_VALIDATION_TOL_RAD > 1.0e-5
                && SUN_DIRECTION_VALIDATION_TOL_RAD < 1.0e-3,
            "SUN_DIRECTION_VALIDATION_TOL_RAD ({SUN_DIRECTION_VALIDATION_TOL_RAD}) outside (1e-5, 1e-3) rad",
        );

        // Physical band: between 1 mrad and 100 mrad (~0.06° to ~5.7°).
        // Moon direction is coarser than Sun because JPL DE ephemeris
        // is less accurate for the Moon at sub-arcsec scale.
        assert!(
            MOON_DIRECTION_VALIDATION_TOL_RAD > 1.0e-3
                && MOON_DIRECTION_VALIDATION_TOL_RAD < 1.0e-1,
            "MOON_DIRECTION_VALIDATION_TOL_RAD ({MOON_DIRECTION_VALIDATION_TOL_RAD}) outside (1e-3, 1e-1) rad",
        );

        // Physical band: between 0.1 s (the Sun direction error alone) and 10 s
        // (an along-track error of 75 km, far beyond any valid plan).
        assert!(
            ECLIPSE_TIMING_VALIDATION_TOL_S > 0.1
                && ECLIPSE_TIMING_VALIDATION_TOL_S < 10.0,
            "ECLIPSE_TIMING_VALIDATION_TOL_S ({ECLIPSE_TIMING_VALIDATION_TOL_S}) outside (0.1, 10) s",
        );
    }
}
