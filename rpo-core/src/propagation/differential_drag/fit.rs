//! Fit of the drag rates to a sampled arc.
//!
//! Fly two spacecraft from the same state, one with the properties of the chief
//! and one with those of the deputy. Everything but the differential force on the
//! surfaces, mostly drag, acts equally on both, so the ROE between them show that
//! force alone: no J2, third body or initial separation has to be subtracted.

use nalgebra::Vector6;

use crate::constants::TWO_PI;
use crate::propagation::j2_params::{compute_j2_params, J2Params};
use crate::propagation::propagator::PropagationError;
use crate::types::{MeanElements, QuasiNonsingularROE};

use super::{drag_displacement, rotate_eccentricity, DragConfig, RoeRateHarmonic, RoeRates};

/// Revolutions in the sampled arc.
const ARC_REVOLUTIONS: u32 = 2;
/// Samples per revolution.
const SAMPLES_PER_REVOLUTION: u32 = 48;
/// Harmonics in the fit, well below the Nyquist limit of 24.
const HARMONICS: u32 = 8;
/// Passes of the fit. The first finds the rates that drive others, the second
/// removes their effect from those. The plant has no longer chains (`A A = 0`).
const FIT_PASSES: u32 = 2;

/// When to sample the arc that [`fit_drag_rates`] needs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DragSampling {
    /// Length of the arc (s), a whole number of revolutions of the chief from
    /// perigee to perigee.
    pub duration_s: f64,
    /// Number of equal steps. The arc has one more state, counting the first.
    pub steps: u32,
}

/// Failure of [`fit_drag_rates`].
#[derive(Debug, Clone, thiserror::Error)]
pub enum DragFitError {
    /// The samples do not match [`drag_sampling`].
    #[error("the drag fit needs {expected} samples, got {actual}")]
    SampleCount {
        /// Samples of [`drag_sampling`], the first state included.
        expected: u32,
        /// Samples given.
        actual: usize,
    },
    /// Chief elements are out of range.
    #[error(transparent)]
    Propagation(#[from] PropagationError),
}

/// Arc to sample for [`fit_drag_rates`].
///
/// # Errors
/// Returns `PropagationError` if the eccentricity or semi-major axis is out of
/// range.
pub fn drag_sampling(chief_mean: &MeanElements) -> Result<DragSampling, PropagationError> {
    Ok(sampling(&compute_j2_params(chief_mean)?))
}

fn sampling(j2p: &J2Params) -> DragSampling {
    DragSampling {
        duration_s: f64::from(ARC_REVOLUTIONS) * TWO_PI / j2p.m_dot_rad_s,
        steps: ARC_REVOLUTIONS * SAMPLES_PER_REVOLUTION,
    }
}

/// Fit the drag rates to ROE that start at zero and grow under drag.
///
/// The displacement is linear in the rates, so this is a projection: the value
/// after whole revolutions gives the mean rates, and a discrete Fourier transform
/// of the rest gives the harmonics. Samples must be equally spaced, because that
/// makes the harmonics orthogonal.
///
/// # Arguments
/// * `chief_mean` - Chief mean elements at the start of the arc
/// * `samples` - ROE at the times of [`drag_sampling`], the initial zero included
///
/// # Validity
/// Harmonics above the eighth are dropped. Density follows altitude almost
/// exponentially, so how fast they fall off depends on `a e` against the scale
/// height. Beyond `e` of about 0.05 in LEO, drag is a pulse at perigee. The mean
/// rates stay exact there, but the position along the pulse is smoothed.
///
/// # Errors
/// - [`DragFitError::SampleCount`] if the number of samples is wrong
/// - [`DragFitError::Propagation`] if the chief elements are out of range
pub fn fit_drag_rates(
    chief_mean: &MeanElements,
    samples: &[QuasiNonsingularROE],
) -> Result<DragConfig, DragFitError> {
    let j2p = compute_j2_params(chief_mean)?;
    let plan = sampling(&j2p);
    let expected = plan.steps + 1;
    if u32::try_from(samples.len()) != Ok(expected) {
        return Err(DragFitError::SampleCount { expected, actual: samples.len() });
    }

    let step_s = plan.duration_s / f64::from(plan.steps);
    let times_s: Vec<f64> = (1..=plan.steps).map(|k| f64::from(k) * step_s).collect();
    let mut drag = DragConfig::zero();
    for _ in 0..FIT_PASSES {
        let residuals: Vec<Vector6<f64>> = times_s
            .iter()
            .zip(&samples[1..])
            .map(|(&t_s, sample)| {
                let modeled = drag_displacement(&j2p, chief_mean, &drag, t_s);
                rotate_eccentricity(
                    &(sample.to_vector() - modeled.to_vector()),
                    -(chief_mean.aop_rad + j2p.aop_dot_rad_s * t_s),
                )
            })
            .collect();
        drag = add(&drag, &project(chief_mean, &j2p, &times_s, &residuals));
    }
    Ok(drag)
}

/// Rates whose first integral best matches `displacements`.
fn project(
    chief_mean: &MeanElements,
    j2p: &J2Params,
    times_s: &[f64],
    displacements: &[Vector6<f64>],
) -> DragConfig {
    let (Some(duration_s), Some(end)) = (times_s.last(), displacements.last()) else {
        return DragConfig::zero();
    };
    let mean = end / *duration_s;
    let count = times_s.iter().fold(0.0, |count, _| count + 1.0);

    let harmonics = (1..=HARMONICS)
        .map(|k| {
            let k = f64::from(k);
            let (cos_sum, sin_sum) = times_s.iter().zip(displacements).fold(
                (Vector6::zeros(), Vector6::zeros()),
                |(cos_sum, sin_sum), (&t_s, displacement)| {
                    let periodic = displacement - mean * t_s;
                    let phase_rad = k * (chief_mean.mean_anomaly_rad + j2p.m_dot_rad_s * t_s);
                    (cos_sum + periodic * phase_rad.cos(), sin_sum + periodic * phase_rad.sin())
                },
            );
            // The rate is the derivative of the fitted displacement.
            let to_rate = 2.0 / count * k * j2p.m_dot_rad_s;
            RoeRateHarmonic {
                cos: RoeRates::from_vector(&(sin_sum * to_rate)),
                sin: RoeRates::from_vector(&(cos_sum * -to_rate)),
            }
        })
        .collect();
    DragConfig { mean: RoeRates::from_vector(&mean), harmonics }
}

fn add(drag: &DragConfig, correction: &DragConfig) -> DragConfig {
    let sum = |a: RoeRates, b: RoeRates| RoeRates::from_vector(&(a.to_vector() + b.to_vector()));
    let none = RoeRateHarmonic::default();
    DragConfig {
        mean: sum(drag.mean, correction.mean),
        harmonics: correction
            .harmonics
            .iter()
            .enumerate()
            .map(|(i, new)| {
                let old = drag.harmonics.get(i).unwrap_or(&none);
                RoeRateHarmonic { cos: sum(old.cos, new.cos), sin: sum(old.sin, new.sin) }
            })
            .collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_helpers::{
        iss_like_elements, koenig_table2_case1, koenig_table2_case2, koenig_table2_case3,
        test_drag_config,
    };

    /// Error of recovered rates relative to the largest one. Rounding of the
    /// along-track drift, 1e5 times larger than the other elements, is left.
    const RECOVERY_RELATIVE_TOL: f64 = 1e-9;

    fn sample(chief: &MeanElements, drag: &DragConfig) -> Vec<QuasiNonsingularROE> {
        let j2p = compute_j2_params(chief).unwrap();
        let plan = drag_sampling(chief).unwrap();
        (0..=plan.steps)
            .map(|k| {
                let t_s = f64::from(k) * plan.duration_s / f64::from(plan.steps);
                drag_displacement(&j2p, chief, drag, t_s)
            })
            .collect()
    }

    #[test]
    fn recovers_the_rates_that_made_the_samples() {
        let truth = test_drag_config();
        for chief in [
            iss_like_elements(),
            koenig_table2_case1(),
            koenig_table2_case2(),
            koenig_table2_case3(),
        ] {
            let fitted = fit_drag_rates(&chief, &sample(&chief, &truth)).unwrap();
            let scale = truth.mean.to_vector().amax();
            let error = |a: RoeRates, b: RoeRates| (a.to_vector() - b.to_vector()).amax() / scale;
            assert!(error(fitted.mean, truth.mean) < RECOVERY_RELATIVE_TOL, "{:?}", fitted.mean);
            for (i, harmonic) in fitted.harmonics.iter().enumerate() {
                let expected = truth.harmonics.get(i).copied().unwrap_or_default();
                assert!(error(harmonic.cos, expected.cos) < RECOVERY_RELATIVE_TOL, "{i} {harmonic:?}");
                assert!(error(harmonic.sin, expected.sin) < RECOVERY_RELATIVE_TOL, "{i} {harmonic:?}");
            }
        }
    }

    #[test]
    fn wrong_number_of_samples_is_an_error() {
        let result = fit_drag_rates(&iss_like_elements(), &[QuasiNonsingularROE::zeros(); 3]);
        assert!(matches!(result, Err(DragFitError::SampleCount { actual: 3, .. })), "{result:?}");
    }
}
