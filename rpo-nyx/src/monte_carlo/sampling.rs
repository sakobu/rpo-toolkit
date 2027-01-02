//! Monte Carlo sampling primitives: distribution sampling and state errors and maneuver dispersion.

use nalgebra::{Rotation3, Vector3};
use rand::Rng;
use rand_distr::{Normal, Uniform as RandUniform};

use rpo_core::constants::DV_NORM_ZERO_THRESHOLD_KM_S;
use rpo_core::elements::eci_ric_dcm::{eci_to_ric_relative, ric_to_eci_state};
use rpo_core::mission::monte_carlo::{Distribution, ManeuverDispersion, StateDispersion};
use rpo_core::mission::monte_carlo::MonteCarloError as CoreMonteCarloError;
use rpo_core::types::{RICState, StateVector};
use super::MonteCarloError;

/// Draw a single value from a [`Distribution`].
///
/// # Invariants
/// - Gaussian `sigma >= 0`; zero sigma returns `0.0` deterministically.
/// - Uniform `half_width >= 0`; zero half-width returns `0.0` deterministically.
///
/// # Errors
/// Returns [`CoreMonteCarloError::NegativeSigma`] if `sigma < 0`, or
/// [`CoreMonteCarloError::NegativeHalfWidth`] if `half_width < 0`.
pub(crate) fn sample_distribution<R: Rng>(
    dist: &Distribution,
    rng: &mut R,
) -> Result<f64, MonteCarloError> {
    match *dist {
        Distribution::Gaussian { sigma } => {
            if sigma < 0.0 {
                return Err(CoreMonteCarloError::NegativeSigma { value: sigma }.into());
            }
            if sigma > 0.0 {
                let normal = Normal::new(0.0, sigma)
                    .map_err(|_| CoreMonteCarloError::NegativeSigma { value: sigma })?;
                Ok(rng.sample(normal))
            } else {
                Ok(0.0)
            }
        }
        Distribution::Uniform { half_width } => {
            if half_width < 0.0 {
                return Err(
                    CoreMonteCarloError::NegativeHalfWidth { value: half_width }.into(),
                );
            }
            if half_width > 0.0 {
                let uniform = RandUniform::new(-half_width, half_width);
                Ok(rng.sample(uniform))
            } else {
                Ok(0.0)
            }
        }
    }
}

/// Add a random error to the state of the deputy relative to the chief.
///
/// The six errors are independent and apply to the RIC position and to the RIC
/// velocity, which is the rate seen in the rotating frame
/// ([`eci_to_ric_relative`]). The navigation accuracy of the covariance
/// ([`ric_accuracy_to_roe_covariance`](rpo_core::propagation::covariance::ric_accuracy_to_roe_covariance))
/// is defined the same way. Without a dispersion the state is returned as it is.
///
/// # Invariants
/// - `chief` and `deputy` at the same epoch, and `chief` must define a RIC frame.
///
/// # Errors
/// - Sampling errors from [`sample_distribution`].
/// - [`DcmError`](rpo_core::elements::eci_ric_dcm::DcmError) if the chief defines no RIC frame.
pub(crate) fn add_ric_error<R: Rng>(
    chief: &StateVector,
    deputy: &StateVector,
    dispersion: Option<&StateDispersion>,
    rng: &mut R,
) -> Result<StateVector, MonteCarloError> {
    let Some(dispersion) = dispersion else {
        return Ok(*deputy);
    };
    let position_error_km = Vector3::new(
        sample_distribution(&dispersion.position_radial_km, rng)?,
        sample_distribution(&dispersion.position_intrack_km, rng)?,
        sample_distribution(&dispersion.position_crosstrack_km, rng)?,
    );
    let velocity_error_km_s = Vector3::new(
        sample_distribution(&dispersion.velocity_radial_km_s, rng)?,
        sample_distribution(&dispersion.velocity_intrack_km_s, rng)?,
        sample_distribution(&dispersion.velocity_crosstrack_km_s, rng)?,
    );
    let exact = eci_to_ric_relative(chief, deputy)?;
    Ok(ric_to_eci_state(
        chief,
        &RICState {
            position_ric_km: exact.position_ric_km + position_error_km,
            velocity_ric_km_s: exact.velocity_ric_km_s + velocity_error_km_s,
        },
    )?)
}

/// Apply magnitude and pointing errors to a commanded Δv.
///
/// Same model as the covariance
/// ([`update_covariance_at_maneuver`](rpo_core::propagation::covariance::update_covariance_at_maneuver)):
/// `pointing_sigma_rad` is the standard deviation about each of the two axes
/// perpendicular to the burn.
///
/// # Invariants
/// - `dispersion.magnitude_sigma >= 0` and `dispersion.pointing_sigma_rad >= 0`
/// - Zero-norm `commanded_dv` (below [`DV_NORM_ZERO_THRESHOLD_KM_S`]) returns zero.
///
/// # Algorithm
/// 1. Scale by `1 + N(0, magnitude_sigma)`.
/// 2. Rotate by a rotation vector perpendicular to the burn, with two independent
///    components `N(0, pointing_sigma_rad)`.
///
/// # Errors
/// Returns [`CoreMonteCarloError::NegativeSigma`] if a sigma is negative.
pub(crate) fn disperse_maneuver<R: Rng>(
    commanded_dv: &Vector3<f64>,
    dispersion: &ManeuverDispersion,
    rng: &mut R,
) -> Result<Vector3<f64>, MonteCarloError> {
    if commanded_dv.norm() < DV_NORM_ZERO_THRESHOLD_KM_S {
        return Ok(Vector3::zeros());
    }
    let magnitude = Distribution::Gaussian { sigma: dispersion.magnitude_sigma };
    let pointing = Distribution::Gaussian { sigma: dispersion.pointing_sigma_rad };

    let scale = 1.0 + sample_distribution(&magnitude, rng)?;

    // The coordinate axis farthest from the burn is never parallel to it.
    let farthest = Vector3::ith_axis(commanded_dv.iamin());
    let first_axis = commanded_dv.cross(&farthest).normalize();
    let second_axis = commanded_dv.normalize().cross(&first_axis);
    let rotation_rad = first_axis * sample_distribution(&pointing, rng)?
        + second_axis * sample_distribution(&pointing, rng)?;

    Ok(Rotation3::from_scaled_axis(rotation_rad) * commanded_dv * scale)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::statistics::compute_percentile_stats;
    use rand::SeedableRng;
    use rand_chacha::ChaCha20Rng;
    use rpo_core::elements::mean_osculating::mean_to_state;
    use rpo_core::test_helpers::{iss_like_elements, test_epoch};

    /// Tolerance for Gaussian mean convergence: 100k samples of N(0,1)
    /// should have mean within 2% of zero with high probability.
    const GAUSSIAN_MEAN_TOL: f64 = 0.02;

    /// Tolerance for sigma scaling ratio: 10k samples give ~1% std error
    /// on estimated std dev, so 5% tolerance is conservative.
    const SIGMA_RATIO_TOL: f64 = 0.05;

    /// Tolerance for magnitude ratio in maneuver dispersion: 10k samples,
    /// 1% magnitude sigma → expect mean ratio within 2% of 1.0.
    const MAGNITUDE_RATIO_TOL: f64 = 0.02;

    /// Tolerance for pointing-only magnitude preservation: the
    /// rotation is exact, so magnitude change should be at machine epsilon.
    const POINTING_MAGNITUDE_TOL: f64 = 1e-14;

    #[test]
    fn gaussian_mean_converges() {
        let mut rng = ChaCha20Rng::seed_from_u64(42);
        let dist = Distribution::Gaussian { sigma: 1.0 };
        let n = 100_000_u32;
        let sum: f64 = (0..n)
            .map(|_| sample_distribution(&dist, &mut rng).unwrap())
            .sum();
        let mean = sum / f64::from(n);
        assert!(
            mean.abs() < GAUSSIAN_MEAN_TOL,
            "gaussian mean should be near 0, got {mean}"
        );
    }

    #[test]
    fn gaussian_sigma_scales() {
        let mut rng = ChaCha20Rng::seed_from_u64(42);
        let n = 10_000_u32;

        let dist_1 = Distribution::Gaussian { sigma: 1.0 };
        let mut samples_1: Vec<f64> = (0..n)
            .map(|_| sample_distribution(&dist_1, &mut rng).unwrap())
            .collect();
        let std_1 = compute_percentile_stats(&mut samples_1).unwrap().std_dev;

        let mut rng2 = ChaCha20Rng::seed_from_u64(99);
        let dist_half = Distribution::Gaussian { sigma: 0.5 };
        let mut samples_half: Vec<f64> = (0..n)
            .map(|_| sample_distribution(&dist_half, &mut rng2).unwrap())
            .collect();
        let std_half = compute_percentile_stats(&mut samples_half).unwrap().std_dev;

        let ratio = std_half / std_1;
        assert!(
            (ratio - 0.5).abs() < SIGMA_RATIO_TOL,
            "sigma ratio should be ~0.5, got {ratio}"
        );
    }

    #[test]
    fn uniform_bounded() {
        let mut rng = ChaCha20Rng::seed_from_u64(42);
        let dist = Distribution::Uniform { half_width: 0.5 };
        for _ in 0..10_000 {
            let v = sample_distribution(&dist, &mut rng).unwrap();
            assert!(
                (-0.5..=0.5).contains(&v),
                "uniform sample {v} out of bounds"
            );
        }
    }

    #[test]
    fn deterministic_seed() {
        let dist = Distribution::Gaussian { sigma: 1.0 };
        let mut rng1 = ChaCha20Rng::seed_from_u64(42);
        let mut rng2 = ChaCha20Rng::seed_from_u64(42);
        for _ in 0..100 {
            let a = sample_distribution(&dist, &mut rng1).unwrap();
            let b = sample_distribution(&dist, &mut rng2).unwrap();
            // Deterministic RNG: same seed must produce bitwise-identical f64.
            assert_eq!(a.to_bits(), b.to_bits(), "same seed should produce identical values");
        }
    }

    #[test]
    fn different_seeds_differ() {
        let dist = Distribution::Gaussian { sigma: 1.0 };
        let mut rng1 = ChaCha20Rng::seed_from_u64(42);
        let mut rng2 = ChaCha20Rng::seed_from_u64(99);
        let a = sample_distribution(&dist, &mut rng1).unwrap();
        let b = sample_distribution(&dist, &mut rng2).unwrap();
        // Distinct seeds must diverge in the first sample (bitwise).
        assert_ne!(a.to_bits(), b.to_bits(), "different seeds should produce different values");
    }

    #[test]
    fn maneuver_magnitude_mean() {
        let mut rng = ChaCha20Rng::seed_from_u64(42);
        let nominal = Vector3::new(0.001, 0.0, 0.0);
        let disp = ManeuverDispersion {
            magnitude_sigma: 0.01,
            pointing_sigma_rad: 0.0,
        };
        let n = 10_000_u32;
        let sum_mag: f64 = (0..n)
            .map(|_| disperse_maneuver(&nominal, &disp, &mut rng).unwrap().norm())
            .sum();
        let mean_mag = sum_mag / f64::from(n);
        let ratio = mean_mag / nominal.norm();
        assert!(
            (ratio - 1.0).abs() < MAGNITUDE_RATIO_TOL,
            "mean magnitude ratio should be ~1.0, got {ratio}"
        );
    }

    #[test]
    fn maneuver_pointing_preserves_magnitude() {
        let mut rng = ChaCha20Rng::seed_from_u64(42);
        let nominal = Vector3::new(0.001, 0.0, 0.0);
        let disp = ManeuverDispersion {
            magnitude_sigma: 0.0,
            pointing_sigma_rad: 0.01,
        };
        let nominal_mag = nominal.norm();
        for _ in 0..1000 {
            let dispersed = disperse_maneuver(&nominal, &disp, &mut rng).unwrap();
            let diff = (dispersed.norm() - nominal_mag).abs();
            assert!(
                diff < POINTING_MAGNITUDE_TOL,
                "pointing-only: magnitude changed by {diff}"
            );
        }
    }

    #[test]
    fn maneuver_zero_dv_identity() {
        let mut rng = ChaCha20Rng::seed_from_u64(42);
        let zero_dv = Vector3::zeros();
        let disp = ManeuverDispersion::default();
        let result = disperse_maneuver(&zero_dv, &disp, &mut rng).unwrap();
        assert_eq!(result, Vector3::zeros(), "zero Δv should return zero");
    }

    /// Both axes perpendicular to the burn get the full pointing sigma, and the
    /// burn axis the magnitude sigma, as in `Q_dv` of the covariance.
    #[test]
    fn maneuver_errors_match_the_covariance_model() {
        let disp = ManeuverDispersion { magnitude_sigma: 0.02, pointing_sigma_rad: 0.01 };
        for nominal in [
            Vector3::new(0.001, 0.0, 0.0),
            Vector3::new(0.0, 0.0, -0.001),
            Vector3::new(0.0004, -0.0007, 0.0002),
        ] {
            let mut rng = ChaCha20Rng::seed_from_u64(42);
            let n = 10_000_u32;
            let sum = (0..n).fold(nalgebra::Matrix3::zeros(), |sum, _| {
                let error = disperse_maneuver(&nominal, &disp, &mut rng).unwrap() - nominal;
                sum + error * error.transpose()
            });
            let along = nominal * nominal.transpose();
            let across = nalgebra::Matrix3::identity() * nominal.norm_squared() - along;
            let expected = along * disp.magnitude_sigma.powi(2)
                + across * disp.pointing_sigma_rad.powi(2);
            let relative = (sum / f64::from(n) - expected).norm() / expected.norm();
            assert!(relative < SIGMA_RATIO_TOL, "{nominal:?}: {relative}");
        }
    }

    /// A position error alone leaves the RIC velocity as it is. Added in inertial
    /// axes instead, it would change it by the rotation rate times the error.
    #[test]
    fn position_error_keeps_the_ric_velocity() {
        // Rounding of 7000 km and 7.5 km/s in f64.
        const ROUNDING_TOL: f64 = 1e-12;
        let position = Distribution::Gaussian { sigma: 0.1 };
        let none = Distribution::Gaussian { sigma: 0.0 };
        let disp = StateDispersion {
            position_radial_km: position,
            position_intrack_km: position,
            position_crosstrack_km: position,
            velocity_radial_km_s: none,
            velocity_intrack_km_s: none,
            velocity_crosstrack_km_s: none,
        };
        let chief = mean_to_state(&iss_like_elements(), test_epoch()).unwrap();
        let mut rng = ChaCha20Rng::seed_from_u64(42);
        let moved = add_ric_error(&chief, &chief, Some(&disp), &mut rng).unwrap();
        let ric = eci_to_ric_relative(&chief, &moved).unwrap();
        assert!(ric.position_ric_km.norm() > 0.01);
        assert!(ric.velocity_ric_km_s.norm() < ROUNDING_TOL, "{:?}", ric.velocity_ric_km_s);
    }
}
