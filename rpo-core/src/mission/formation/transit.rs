//! Passive separation along coast arcs.
//!
//! Evaluates [`compute_ei_separation`] at each sample of a trajectory between two
//! maneuvers and reports the smallest. The samples carry whatever the propagation
//! model of the plan covers, drag included.
//!
//! # References
//!
//! - D'Amico Eq. 2.21: radial/cross-track separation

use crate::mission::safety::compute_ei_separation;
use crate::propagation::propagator::PropagatedState;

use super::{EiSample, FormationDesignError, SafetyRequirements, TransitSafetyReport};

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/// Minimum trajectory samples per orbital period for transit safety assessment.
/// E/I separation varies on the orbital timescale (period ~5400s for LEO).
/// 100 samples/orbit = ~54s between samples, sufficient to resolve the
/// minimum to within ~1% of the analytical value.
const MIN_SAMPLES_PER_ORBIT: u32 = 100;

// ---------------------------------------------------------------------------
// Transit safety monitoring
// ---------------------------------------------------------------------------

/// Evaluate e/i separation along a coast-arc trajectory.
///
/// Computes [`compute_ei_separation`] at each [`PropagatedState`] sample,
/// identifies the minimum, and builds a [`TransitSafetyReport`].
///
/// # Algorithm
///
/// 1. Validate trajectory length >= `MIN_SAMPLES_PER_ORBIT` per orbit
/// 2. For each sample, compute e/i separation via [`compute_ei_separation`]
/// 3. Track the global minimum separation, its elapsed time, and phase angle
/// 4. Build [`EiSample`] profile and [`TransitSafetyReport`]
///
/// # Invariants
///
/// - `trajectory` must be non-empty
/// - `trajectory` must have >= `MIN_SAMPLES_PER_ORBIT` samples per orbit
/// - `requirements.min_separation_km > 0`
///
/// # Errors
///
/// - [`FormationDesignError::InsufficientSampling`] if the trajectory has
///   fewer than `MIN_SAMPLES_PER_ORBIT` samples per orbital period
/// - [`FormationDesignError::KeplerFailure`] if chief elements are invalid
///
/// # Validity regime
///
/// Near-circular chief (e < ~0.1). Same as [`compute_ei_separation`].
///
/// # References
///
/// - D'Amico Eq. 2.21 (separation at each sample)
pub fn assess_transit_safety(
    trajectory: &[PropagatedState],
    requirements: &SafetyRequirements,
) -> Result<TransitSafetyReport, FormationDesignError> {
    if trajectory.is_empty() {
        return Err(FormationDesignError::InsufficientSampling {
            total_samples: 0,
            required_per_orbit: MIN_SAMPLES_PER_ORBIT,
        });
    }

    let period_s = trajectory[0].chief_mean.period()?;
    // Safety: trajectory is non-empty (checked above), so last() always returns Some.
    let arc_duration_s = trajectory[trajectory.len() - 1].elapsed_s
        - trajectory[0].elapsed_s;
    let n_orbits = (arc_duration_s / period_s).max(1.0);

    // Sampling density check: rearranged to len >= MIN * n_orbits so all
    // arithmetic stays in f64 with no f64→integer cast needed.
    let len_u32 = u32::try_from(trajectory.len()).unwrap_or(u32::MAX);
    if f64::from(len_u32) < f64::from(MIN_SAMPLES_PER_ORBIT) * n_orbits {
        return Err(FormationDesignError::InsufficientSampling {
            total_samples: len_u32,
            required_per_orbit: MIN_SAMPLES_PER_ORBIT,
        });
    }

    let mut min_sep = f64::MAX;
    let mut min_elapsed_s = 0.0;
    let mut min_phase_rad = 0.0;
    let mut profile = Vec::with_capacity(trajectory.len());

    for state in trajectory {
        let ei = compute_ei_separation(&state.roe, &state.chief_mean);
        if ei.min_separation_km < min_sep {
            min_sep = ei.min_separation_km;
            min_elapsed_s = state.elapsed_s;
            min_phase_rad = ei.phase_angle_rad;
        }
        profile.push(EiSample {
            elapsed_s: state.elapsed_s,
            ei_separation_km: ei.min_separation_km,
            phase_angle_rad: ei.phase_angle_rad,
        });
    }

    Ok(TransitSafetyReport {
        min_ei_separation_km: min_sep,
        min_elapsed_s,
        min_phase_angle_rad: min_phase_rad,
        satisfies_requirement: min_sep >= requirements.min_separation_km,
        threshold_km: requirements.min_separation_km,
        profile,
    })
}

// ===========================================================================
// Tests
// ===========================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::formation::{EiAlignment, DEFAULT_COAST_S};
    use crate::test_helpers::{
        damico_table21_case1_roe, damico_table21_chief, propagate_test_trajectory,
    };
    use crate::types::QuasiNonsingularROE;

    fn default_requirements(threshold_km: f64) -> SafetyRequirements {
        SafetyRequirements {
            min_separation_km: threshold_km,
            coast_s: DEFAULT_COAST_S,
            alignment: EiAlignment::Parallel,
        }
    }

    // -----------------------------------------------------------------------
    // Transit safety monitoring
    // -----------------------------------------------------------------------

    /// For an ROE state with parallel e/i vectors propagated for 1 orbital
    /// period, all sample points must satisfy the separation threshold.
    ///
    /// Uses `damico_table21_chief()` + `damico_table21_case1_roe()` (parallel e/i).
    /// Propagates with `J2` for 1 period with 200 steps.
    ///
    /// # References
    /// - D'Amico Eq. 2.21 (radial/cross-track separation)
    #[test]
    fn parallel_ei_short_arc_stays_safe() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe();
        let period_s = chief.period().unwrap();

        let trajectory = propagate_test_trajectory(&roe, &chief, period_s, 200);

        // Case 1 has dey=400m/a, diy=200m/a — parallel along +y.
        // E/I separation should be significant and stable over 1 orbit.
        let requirements = default_requirements(0.01); // 10 m threshold
        let report = assess_transit_safety(&trajectory, &requirements)
            .expect("assessment should succeed");

        assert!(
            report.satisfies_requirement,
            "parallel e/i should satisfy {:.4} km threshold, got min = {:.6} km",
            requirements.min_separation_km, report.min_ei_separation_km,
        );
        assert!(
            report.min_ei_separation_km > 0.0,
            "minimum separation must be positive"
        );
        assert_eq!(report.profile.len(), 201, "200 steps + initial");
        assert!(
            (report.threshold_km - requirements.min_separation_km).abs() < f64::EPSILON,
            "threshold in report should match requirement"
        );
    }

    /// For an ROE state with orthogonal e/i vectors (dex > 0, diy > 0, others zero),
    /// transit safety must detect that separation approaches zero.
    #[test]
    fn orthogonal_ei_detects_violation() {
        let chief = damico_table21_chief();
        let a_km = chief.a_km;
        // Orthogonal: e-vector along +x, i-vector along +y
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.200 / a_km,
            dey: 0.0,
            dix: 0.0,
            diy: 0.200 / a_km,
        };
        let period_s = chief.period().unwrap();
        let trajectory = propagate_test_trajectory(&roe, &chief, period_s, 200);

        // J2 turns the vectors slightly, so the separation is small, not zero.
        let requirements = default_requirements(0.10); // 100 m threshold
        let report = assess_transit_safety(&trajectory, &requirements)
            .expect("assessment should succeed");

        assert!(
            !report.satisfies_requirement,
            "orthogonal e/i should violate {:.4} km threshold, got min = {:.6} km",
            requirements.min_separation_km, report.min_ei_separation_km,
        );
    }

    /// Insufficient sampling density is rejected.
    #[test]
    fn insufficient_sampling_rejected() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe();
        let period_s = chief.period().unwrap();

        // Only 10 samples over 1 orbit — way below MIN_SAMPLES_PER_ORBIT
        let trajectory = propagate_test_trajectory(&roe, &chief, period_s, 10);
        let requirements = default_requirements(0.01);

        let result = assess_transit_safety(&trajectory, &requirements);
        assert!(
            matches!(
                result,
                Err(FormationDesignError::InsufficientSampling {
                    total_samples,
                    required_per_orbit: MIN_SAMPLES_PER_ORBIT,
                }) if total_samples < MIN_SAMPLES_PER_ORBIT
            ),
            "expected InsufficientSampling, got {result:?}"
        );
    }

    /// Empty trajectory is rejected.
    #[test]
    fn empty_trajectory_rejected() {
        let requirements = default_requirements(0.01);
        let result = assess_transit_safety(&[], &requirements);
        assert!(
            matches!(
                result,
                Err(FormationDesignError::InsufficientSampling {
                    total_samples: 0,
                    required_per_orbit: MIN_SAMPLES_PER_ORBIT,
                })
            ),
            "expected InsufficientSampling with 0 samples, got {result:?}"
        );
    }

    /// Report threshold reflects the input requirement.
    #[test]
    fn report_threshold_reflects_requirement() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe();
        let period_s = chief.period().unwrap();
        let trajectory = propagate_test_trajectory(&roe, &chief, period_s, 200);

        let threshold = 0.0423;
        let requirements = default_requirements(threshold);
        let report = assess_transit_safety(&trajectory, &requirements).unwrap();

        assert!(
            (report.threshold_km - threshold).abs() < f64::EPSILON,
            "report threshold {:.6} should match requirement {:.6}",
            report.threshold_km, threshold,
        );
    }
}
