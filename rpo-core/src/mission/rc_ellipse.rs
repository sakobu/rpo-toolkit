//! Relative orbit seen along the flight direction: an ellipse in the
//! radial/cross-track plane.
//!
//! Under D'Amico Eqs. 2.17 and 2.18 the radial and cross-track position of the
//! deputy, in units of the chief semi-major axis, is
//!
//! ```text
//! r_R / a = da - dex cos u - dey sin u
//! r_C / a =      dix sin u - diy cos u
//! ```
//!
//! Over one revolution of `u` this draws an ellipse around `(da, 0)`. The
//! smallest radial/cross-track separation (the minimum of Eq. 2.21) is the
//! distance from the chief at the origin to that ellipse. For `da = 0` the ellipse
//! is centered on the chief and the distance is its semi-minor axis, which is
//! Eq. 2.22. With `da != 0` Eq. 2.22 does not apply: the ellipse is shifted and
//! can pass through the chief even with parallel e/i vectors (D'Amico Sec. 2.2.2).
//!
//! # References
//! - D'Amico Eqs. 2.17, 2.20 to 2.23
//! - Eberly, "Distance from a Point to an Ellipse, an Ellipsoid, or a
//!   Hyperellipsoid", Geometric Tools, 2013 (robust root finding)

use nalgebra::{Matrix2, Vector2};

use crate::types::QuasiNonsingularROE;

/// Semi-minor axis, relative to the semi-major one, below which the ellipse is a
/// line segment. At this ratio a 1 km ellipse is a picometer wide.
const SEGMENT_AXIS_RATIO: f64 = 1.0e-15;

/// Bisection steps that exhaust the 53 bit mantissa from any starting bracket
/// that occurs here. The loop ends earlier once the bracket cannot shrink.
const MAX_BISECTION_STEPS: u32 = 200;

/// Smallest radial/cross-track separation over one revolution, in units of the
/// chief semi-major axis (minimum of D'Amico Eq. 2.21 over `u`).
///
/// # Validity regime
/// That of Eq. 2.17: near-circular chief and a separation small against the
/// orbit. Holds for any `da`, `e/i` vectors of any size, zero included.
pub(crate) fn min_rc_separation(roe: &QuasiNonsingularROE) -> f64 {
    // Columns: the position at u = 0 and at u = 90 deg, from the center.
    let axes = Matrix2::new(-roe.dex, -roe.dey, -roe.diy, roe.dix);
    // D'Amico Eq. 2.22 in the form of the smaller singular value: with
    // S = de^2 + di^2 and |det| = |de . di|, the semi-axes are
    // sqrt((S +- |de + di| |de - di|) / 2).
    let svd = axes.svd_unordered(true, false);
    let Some(directions) = svd.u else {
        // Not reached: the left vectors were asked for.
        debug_assert!(false, "SVD without left singular vectors");
        return 0.0;
    };
    let chief_from_center = (directions.transpose() * Vector2::new(-roe.da, 0.0)).abs();
    let semi_axes = svd.singular_values;
    if semi_axes.x >= semi_axes.y {
        distance_to_ellipse(semi_axes.x, semi_axes.y, chief_from_center.x, chief_from_center.y)
    } else {
        distance_to_ellipse(semi_axes.y, semi_axes.x, chief_from_center.y, chief_from_center.x)
    }
}

/// Distance from a point to an ellipse around the origin with its axes along the
/// coordinate axes.
///
/// The closest point `x` satisfies `p = x + t grad` for one `t`, which makes
/// `x_k = e_k^2 p_k / (t + e_k^2)`. Putting that on the ellipse leaves one
/// equation with one root to the right of `-e_1^2` (Eberly 2013).
///
/// # Invariants
/// - `semi_major >= semi_minor >= 0`
/// - `along_major >= 0` and `along_minor >= 0`, by symmetry
fn distance_to_ellipse(semi_major: f64, semi_minor: f64, along_major: f64, along_minor: f64) -> f64 {
    if semi_minor <= SEGMENT_AXIS_RATIO * semi_major {
        return (along_major - semi_major).max(0.0).hypot(along_minor);
    }
    // In units of the minor axis, which is then 1.
    let ratio = semi_major / semi_minor;
    let (p0, p1) = (along_major / semi_minor, along_minor / semi_minor);
    let distance = if p1 > 0.0 {
        distance_off_major_axis(ratio, p0, p1)
    } else {
        distance_on_major_axis(ratio, p0)
    };
    distance * semi_minor
}

/// Point on the major axis, ellipse with semi-axes `ratio >= 1` and 1.
fn distance_on_major_axis(ratio: f64, p0: f64) -> f64 {
    let focal_sq = ratio * ratio - 1.0;
    if ratio * p0 < focal_sq {
        // Inside the evolute: the closest point lies off the axis.
        let cos = ratio * p0 / focal_sq;
        (ratio * cos - p0).hypot((1.0 - cos * cos).sqrt())
    } else {
        (p0 - ratio).abs()
    }
}

/// Point off the major axis (`p1 > 0`), ellipse with semi-axes `ratio >= 1` and 1.
fn distance_off_major_axis(ratio: f64, p0: f64, p1: f64) -> f64 {
    let ratio_sq = ratio * ratio;
    // With s = t + 1 > 0: (ratio p0 / (s + ratio^2 - 1))^2 + (p1 / s)^2 = 1,
    // where the left side falls with s.
    let excess = |s: f64| {
        (ratio * p0 / (s + ratio_sq - 1.0)).powi(2) + (p1 / s).powi(2) - 1.0
    };
    let mut lo = p1;
    let mut hi = (ratio * p0).hypot(p1);
    for _ in 0..MAX_BISECTION_STEPS {
        let mid = lo + 0.5 * (hi - lo);
        if mid <= lo || mid >= hi {
            break;
        }
        if excess(mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let s = lo + 0.5 * (hi - lo);
    let x0 = ratio_sq * p0 / (s + ratio_sq - 1.0);
    let x1 = p1 / s;
    (x0 - p0).hypot(x1 - p1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::{Rng, SeedableRng};

    /// Steps of the brute-force scan over one revolution.
    const SCAN_STEPS: u32 = 20_000;
    /// Near its minimum the separation grows at most like `size * (step/2)`, at
    /// a crossing of zero, which is `1.6e-4` of the size of the ellipse.
    const SCAN_TOL: f64 = 2.0e-4;
    /// Rounding of the closed forms, relative to the size of the ellipse.
    const ROUNDING_TOL: f64 = 1.0e-13;

    /// D'Amico Eq. 2.21.
    fn separation_at(roe: &QuasiNonsingularROE, u: f64) -> f64 {
        let (sin_u, cos_u) = u.sin_cos();
        (roe.da - roe.dex * cos_u - roe.dey * sin_u).hypot(roe.dix * sin_u - roe.diy * cos_u)
    }

    /// D'Amico Eq. 2.22.
    fn eq_2_22(roe: &QuasiNonsingularROE) -> f64 {
        let sum = (roe.dex + roe.dix).hypot(roe.dey + roe.diy);
        let difference = (roe.dex - roe.dix).hypot(roe.dey - roe.diy);
        let dot = (roe.dex * roe.dix + roe.dey * roe.diy).abs();
        let squares = roe.de_magnitude().powi(2) + roe.di_magnitude().powi(2);
        std::f64::consts::SQRT_2 * dot / (squares + sum * difference).sqrt()
    }

    fn random_roe(rng: &mut impl Rng) -> QuasiNonsingularROE {
        let mut component = || rng.gen_range(-1.0..1.0);
        QuasiNonsingularROE {
            da: component(),
            dlambda: component(),
            dex: component(),
            dey: component(),
            dix: component(),
            diy: component(),
        }
    }

    #[test]
    fn matches_a_scan_of_eq_2_21() {
        let mut rng = rand_chacha::ChaCha8Rng::seed_from_u64(221);
        for _ in 0..200 {
            let roe = random_roe(&mut rng);
            let scanned = (0..SCAN_STEPS)
                .map(|k| {
                    let u = std::f64::consts::TAU * f64::from(k) / f64::from(SCAN_STEPS);
                    separation_at(&roe, u)
                })
                .fold(f64::INFINITY, f64::min);
            let found = min_rc_separation(&roe);
            assert!(found <= scanned + ROUNDING_TOL, "{roe:?}: {found} above scan {scanned}");
            assert!(scanned - found < SCAN_TOL, "{roe:?}: {found} below scan {scanned}");
        }
    }

    #[test]
    fn without_semi_major_axis_offset_it_is_eq_2_22() {
        let mut rng = rand_chacha::ChaCha8Rng::seed_from_u64(222);
        for _ in 0..1000 {
            let roe = QuasiNonsingularROE { da: 0.0, ..random_roe(&mut rng) };
            let (found, published) = (min_rc_separation(&roe), eq_2_22(&roe));
            assert!((found - published).abs() < ROUNDING_TOL, "{roe:?}: {found} vs {published}");
        }
    }

    /// A circle of parallel e/i vectors loses exactly the offset, until the
    /// chief is on the circle, and is clear again once the chief is outside.
    #[test]
    fn offset_moves_a_circle_toward_the_chief() {
        for (da, expected) in [(0.0, 1.0), (0.3, 0.7), (-0.3, 0.7), (1.0, 0.0), (2.5, 1.5)] {
            let roe = QuasiNonsingularROE { da, dey: 1.0, diy: 1.0, ..Default::default() };
            let found = min_rc_separation(&roe);
            assert!((found - expected).abs() < ROUNDING_TOL, "da {da}: {found} vs {expected}");
        }
    }

    /// Without e/i vectors the separation is the height difference, and with one
    /// vector only the ellipse is a line.
    #[test]
    fn degenerate_ellipses() {
        let cases = [
            (QuasiNonsingularROE::default(), 0.0),
            (QuasiNonsingularROE { da: -0.5, ..Default::default() }, 0.5),
            (QuasiNonsingularROE { da: 0.5, dey: 1.0, ..Default::default() }, 0.0),
            (QuasiNonsingularROE { da: 1.5, dey: 1.0, ..Default::default() }, 0.5),
            (QuasiNonsingularROE { da: 0.5, dix: 1.0, ..Default::default() }, 0.5),
            (QuasiNonsingularROE { dex: 1.0, diy: 1.0, ..Default::default() }, 0.0),
        ];
        for (roe, expected) in cases {
            let found = min_rc_separation(&roe);
            assert!((found - expected).abs() < ROUNDING_TOL, "{roe:?}: {found} vs {expected}");
        }
    }
}
