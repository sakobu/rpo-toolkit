//! Chance that a normally distributed position lies inside a sphere.
//!
//! # Method
//!
//! In the principal axes of the covariance the three coordinates are
//! independent, and the probability is a nested integral over the sphere,
//!
//! ```text
//! P = int f1(x1) int f2(x2) P(|x3| <= sqrt(R^2 - x1^2 - x2^2)) dx2 dx1
//! ```
//!
//! with `f1`, `f2` normal densities. The innermost probability is a difference of
//! two error functions, taken along the widest axis, where it varies slowest. The
//! other two are Gauss-Legendre sums over the part of the axis that holds
//! the density, in the angle `x = R sin(t)`, which removes the square root at the
//! rim of the sphere.
//!
//! # References
//! - Abramowitz and Stegun, "Handbook of Mathematical Functions", 1964,
//!   Eq. 25.4.30 (Gauss-Legendre quadrature), Eq. 26.2.29 (normal distribution
//!   in terms of the error function)
//!
//! # Validity
//! - Any covariance, flat ones included. Absolute error below 1e-6, see the tests.
//! - Probabilities below about 1e-9 are returned as zero, see [`WINDOW_SIGMA`].

use std::cmp::Ordering;
use std::f64::consts::{FRAC_1_SQRT_2, PI};

use nalgebra::{Matrix3, Vector3};

/// Half-width of the part of a normal density that is integrated, in standard
/// deviations. The two tails beyond it hold 8e-11.
const WINDOW_SIGMA: f64 = 6.5;

/// Smallest standard deviation along an axis, as a fraction of the radius. A
/// flat covariance is blurred by this much, 10 um for a radius of 100 m.
const MIN_SIGMA_FRACTION: f64 = 1.0e-7;

/// Positive nodes and weights of the 32-point Gauss-Legendre rule on `[-1, 1]`.
#[rustfmt::skip]
const GAUSS_LEGENDRE_32: [(f64, f64); 16] = [
    (0.997_263_861_849_481_6, 0.007_018_610_009_470_096),
    (0.985_611_511_545_268_4, 0.016_274_394_730_905_67),
    (0.964_762_255_587_506_4, 0.025_392_065_309_262_06),
    (0.934_906_075_937_739_7, 0.034_273_862_913_021_43),
    (0.896_321_155_766_052_1, 0.042_835_898_022_226_68),
    (0.849_367_613_732_57, 0.050_998_059_262_376_175),
    (0.794_483_795_967_942_4, 0.058_684_093_478_535_544),
    (0.732_182_118_740_289_7, 0.065_822_222_776_361_85),
    (0.663_044_266_930_215_2, 0.072_345_794_108_848_5),
    (0.587_715_757_240_762_3, 0.078_193_895_787_070_31),
    (0.506_899_908_932_229_4, 0.083_311_924_226_946_75),
    (0.421_351_276_130_635_33, 0.087_652_093_004_403_81),
    (0.331_868_602_282_127_67, 0.091_173_878_695_763_89),
    (0.239_287_362_252_137_06, 0.093_844_399_080_804_57),
    (0.144_471_961_582_796_5, 0.095_638_720_079_274_86),
    (0.048_307_665_687_738_32, 0.096_540_088_514_727_8),
];

/// Probability that a normally distributed position is within `radius_km` of the
/// origin.
///
/// # Invariants
/// - `covariance_km2` is symmetric positive semi-definite, give or take rounding
/// - the two lengths and the covariance use one unit and frame
///
/// # Arguments
/// * `mean_km`: expected position (km)
/// * `covariance_km2`: covariance of the position (km^2)
/// * `radius_km`: radius of the sphere around the origin (km). Zero or less
///   holds no probability.
pub(crate) fn probability_inside_sphere(
    mean_km: &Vector3<f64>,
    covariance_km2: &Matrix3<f64>,
    radius_km: f64,
) -> f64 {
    if radius_km <= 0.0 {
        return 0.0;
    }
    // Principal axes, lengths in radii
    let principal = covariance_km2.symmetric_eigen();
    let mean = principal.eigenvectors.transpose() * mean_km / radius_km;
    let mut axes = [0, 1, 2].map(|i| Axis {
        mean: mean[i],
        sigma: (principal.eigenvalues[i].max(0.0).sqrt() / radius_km).max(MIN_SIGMA_FRACTION),
    });
    axes.sort_by(|a, b| a.sigma.total_cmp(&b.sigma));
    if is_out_of_reach(&axes) {
        return 0.0;
    }
    let [first, second, widest] = axes;

    first.integrate(1.0, |half_disk| {
        second.integrate(half_disk, |half_chord| widest.probability_within(half_chord))
    })
}

/// Normal distribution along one principal axis, in radii of the sphere.
#[derive(Clone, Copy)]
struct Axis {
    mean: f64,
    sigma: f64,
}

impl Axis {
    /// Integral of the density times `inner` over `|x| <= half_width`, where
    /// `inner` is a function of `sqrt(half_width^2 - x^2)`.
    fn integrate(&self, half_width: f64, inner: impl Fn(f64) -> f64) -> f64 {
        let reach = WINDOW_SIGMA * self.sigma;
        let angle = |x: f64| (x / half_width).clamp(-1.0, 1.0).asin();
        let (from, to) = (angle(self.mean - reach), angle(self.mean + reach));
        let (center, half_span) = (0.5 * (from + to), 0.5 * (to - from));
        // Also true for a sphere section of no width
        if half_span.partial_cmp(&0.0) != Some(Ordering::Greater) {
            return 0.0;
        }
        let value_at = |t: f64| {
            let (sin, cos) = t.sin_cos();
            let z = (half_width * sin - self.mean) / self.sigma;
            (-0.5 * z * z).exp() * cos * inner(half_width * cos)
        };
        let sum: f64 = GAUSS_LEGENDRE_32
            .iter()
            .map(|(node, weight)| {
                weight * (value_at(center - half_span * node) + value_at(center + half_span * node))
            })
            .sum();
        sum * half_span * half_width / (self.sigma * (2.0 * PI).sqrt())
    }

    /// Probability of `|x| <= half_width`. Complementary error functions keep
    /// the digits of a small probability.
    fn probability_within(&self, half_width: f64) -> f64 {
        let scale = FRAC_1_SQRT_2 / self.sigma;
        let mean = self.mean.abs();
        0.5 * (libm::erfc((mean - half_width) * scale) - libm::erfc((mean + half_width) * scale))
    }
}

/// Whether a plane keeps the sphere more than [`WINDOW_SIGMA`] from the mean.
/// The plane is tangent to the covariance ellipsoid through the origin.
fn is_out_of_reach(axes: &[Axis; 3]) -> bool {
    let (mut distance, mut normal_sq, mut variance) = (0.0, 0.0, 0.0);
    for Axis { mean, sigma } in axes {
        let normal = mean / (sigma * sigma);
        distance += normal * mean;
        normal_sq += normal * normal;
        variance += (normal * sigma).powi(2);
    }
    distance - normal_sq.sqrt() > WINDOW_SIGMA * variance.sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Rotation3, Unit};
    use rand::SeedableRng;
    use rand_chacha::ChaCha8Rng;
    use rand_distr::{Distribution, StandardNormal};

    /// Error the module promises, far below the 0.01 percent that is displayed.
    const ACCURACY: f64 = 1.0e-6;

    fn normal_cdf(x: f64) -> f64 {
        0.5 * libm::erfc(-x * FRAC_1_SQRT_2)
    }

    /// Closed form for equal spread `s` on all axes and a center at distance `m`:
    /// integral of the noncentral chi density with three degrees of freedom.
    fn equal_spread(m: f64, s: f64, r: f64) -> f64 {
        let density = |x: f64| (-0.5 * x * x).exp() / (2.0 * PI).sqrt();
        normal_cdf((r - m) / s) - normal_cdf((-r - m) / s)
            - s / m * (density((r - m) / s) - density((r + m) / s))
    }

    /// From far inside to far outside, and from a spread far below the radius to
    /// one far above it, with the center along an axis and off all of them.
    #[test]
    fn equal_spread_matches_the_closed_form() {
        let directions = [Vector3::x(), Vector3::y(), Vector3::z(), Vector3::new(1.0, -2.0, 0.5)];
        for s in [1.0e-3, 0.03, 0.2, 1.0, 5.0] {
            for m in [1.0e-2, 0.5, 0.95, 1.0, 1.002, 1.1, 2.0, 6.0] {
                for direction in directions {
                    let p = probability_inside_sphere(
                        &(direction.normalize() * m),
                        &(Matrix3::identity() * s * s),
                        1.0,
                    );
                    let expected = equal_spread(m, s, 1.0);
                    assert!((p - expected).abs() < ACCURACY, "m {m} s {s}: {p}, expected {expected}");
                }
            }
        }
    }

    /// No closed form, so count random positions. Five standard errors of a
    /// count of 400,000 are at most 0.004.
    #[test]
    fn unequal_spread_matches_random_positions() {
        const COUNT: u32 = 400_000;
        let tilt = Rotation3::from_euler_angles(0.4, -1.1, 2.0);
        let cases = [
            (Vector3::new(0.9, 0.3, -0.2), Vector3::new(0.05, 0.4, 2.0)),
            (Vector3::new(0.1, 1.5, 0.3), Vector3::new(0.3, 1.0, 0.02)),
            (Vector3::new(0.0, 0.0, 0.99), Vector3::new(1.5, 0.001, 0.2)),
        ];
        let mut rng = ChaCha8Rng::seed_from_u64(7);
        for (mean, sigmas) in cases {
            let root = tilt.matrix() * Matrix3::from_diagonal(&sigmas);
            let inside = (0..COUNT)
                .filter(|_| {
                    let z = Vector3::from_fn(|_, _| StandardNormal.sample(&mut rng));
                    (mean + root * z).norm() <= 1.0
                })
                .count();
            let counted = f64::from(u32::try_from(inside).unwrap()) / f64::from(COUNT);
            let p = probability_inside_sphere(&mean, &(root * root.transpose()), 1.0);
            assert!((p - counted).abs() < 0.004, "{sigmas:?}: {p}, counted {counted}");
        }
    }

    /// Spread along one line only: the share of it on the chord. Spread in no
    /// direction: inside or not.
    #[test]
    fn flat_covariance() {
        let along = Unit::new_normalize(Vector3::new(1.0, 1.0, 0.2)).into_inner();
        let across = along.cross(&Vector3::z()).normalize();
        let sigma = 0.7;
        let p = probability_inside_sphere(
            &(across * 0.6 + along * 0.3),
            &(along * along.transpose() * sigma * sigma),
            1.0,
        );
        let expected = normal_cdf((0.8 - 0.3) / sigma) - normal_cdf((-0.8 - 0.3) / sigma);
        assert!((p - expected).abs() < ACCURACY, "{p}, expected {expected}");

        let certain = |m: f64| probability_inside_sphere(&(along * m), &Matrix3::zeros(), 1.0);
        assert!((certain(0.9) - 1.0).abs() < ACCURACY);
        assert!(certain(1.1).abs() < ACCURACY);
        assert!((certain(0.0) - 1.0).abs() < ACCURACY);
    }

    #[test]
    fn sphere_without_volume_holds_nothing() {
        let p = |r| probability_inside_sphere(&Vector3::zeros(), &Matrix3::identity(), r);
        assert!(p(0.0).abs() < f64::EPSILON);
        assert!(p(-1.0).abs() < f64::EPSILON);
    }

    /// The rule integrates polynomials up to degree 63 exactly.
    #[test]
    fn quadrature_rule_is_exact_for_polynomials() {
        for power in [0_u8, 2, 30, 62] {
            let sum: f64 =
                GAUSS_LEGENDRE_32.iter().map(|(x, w)| 2.0 * w * x.powi(i32::from(power))).sum();
            assert!((sum - 2.0 / f64::from(power + 1)).abs() < 1.0e-14, "x^{power}: {sum}");
        }
    }
}
