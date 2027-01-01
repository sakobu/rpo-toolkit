//! Passively safe relative orbits around a near-circular chief, in closed form.
//!
//! With parallel or anti-parallel e/i vectors, D'Amico Eq. 2.18 without a
//! semi-major axis offset reads
//!
//! ```text
//! r_R / a = -de cos w,   r_C / a = +-di sin w,   w = u - phi
//! ```
//!
//! an ellipse around the chief with the semi-axes `de` (radial) and `di`
//! (cross-track). The separation is the smaller of the two (Eq. 2.23).
//!
//! # References
//! - D'Amico Eqs. 2.17, 2.18, 2.23 and 2.32

use nalgebra::Vector3;

use super::AppliedEiAlignment;
use crate::types::QuasiNonsingularROE;

/// Semi-axes of a relative ellipse with parallel or anti-parallel e/i vectors,
/// in any one unit of length.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct SemiAxes {
    /// Radial, `a |de|`.
    pub(super) radial: f64,
    /// Cross-track, `a |di|`.
    pub(super) cross_track: f64,
}

/// Smallest ellipse around the chief through a point of the radial/cross-track
/// plane, with no semi-axis below `min_semi_axis`.
///
/// Smallest in `|de|^2 + |di|^2`. An ellipse through `(R, C)` has
/// `R^2 / de^2 + C^2 / di^2 = 1`. Without the lower limit, the smallest has
/// `de^2 = |R| (|R| + |C|)` and `di^2 = |C| (|R| + |C|)`. If one of them is below
/// the limit it is raised to it, and the other follows from the condition.
///
/// No ellipse around the chief through the point keeps farther away than the
/// point itself. A larger `min_semi_axis` therefore gives the circle through it.
pub(super) fn smallest_through(radial: f64, cross_track: f64, min_semi_axis: f64) -> SemiAxes {
    let (r, c) = (radial.abs(), cross_track.abs());
    let distance = r.hypot(c);
    if min_semi_axis >= distance {
        return SemiAxes { radial: distance, cross_track: distance };
    }
    let limit_sq = min_semi_axis * min_semi_axis;
    if c * (r + c) < limit_sq {
        // c < min_semi_axis here, so the root is real.
        SemiAxes { radial: r / (1.0 - c * c / limit_sq).sqrt(), cross_track: min_semi_axis }
    } else if r * (r + c) < limit_sq {
        SemiAxes { radial: min_semi_axis, cross_track: c / (1.0 - r * r / limit_sq).sqrt() }
    } else {
        SemiAxes { radial: (r * (r + c)).sqrt(), cross_track: (c * (r + c)).sqrt() }
    }
}

/// ROE of the ellipse that is at a RIC position when the chief is at mean
/// argument of latitude `u_rad`, without a semi-major axis offset.
///
/// # Arguments
/// * `position` - RIC position in units of the chief semi-major axis
/// * `axes` - From [`smallest_through`] for that position, in the same unit
/// * `alignment` - Direction of the i-vector against the e-vector
/// * `u_rad` - Mean argument of latitude of the chief (rad)
#[allow(clippy::similar_names)] // dex/dey and dix/diy are standard QNS ROE component names
pub(super) fn roe_at_position(
    position: &Vector3<f64>,
    axes: SemiAxes,
    alignment: AppliedEiAlignment,
    u_rad: f64,
) -> QuasiNonsingularROE {
    let sign = match alignment {
        AppliedEiAlignment::Parallel => 1.0,
        AppliedEiAlignment::AntiParallel => -1.0,
    };
    // Both are zero for a point on the flight path, where any phase will do.
    let sin_w = if axes.cross_track > 0.0 { sign * position.z / axes.cross_track } else { 0.0 };
    let cos_w = if axes.radial > 0.0 { -position.x / axes.radial } else { 1.0 };
    let (sin_phase, cos_phase) = (u_rad - sin_w.atan2(cos_w)).sin_cos();
    QuasiNonsingularROE {
        da: 0.0,
        dlambda: position.y - 2.0 * axes.radial * sin_w,
        dex: axes.radial * cos_phase,
        dey: axes.radial * sin_phase,
        dix: sign * axes.cross_track * cos_phase,
        diy: sign * axes.cross_track * sin_phase,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::rc_ellipse::min_rc_separation;
    use std::f64::consts::{FRAC_PI_4, TAU};

    /// Rounding of the closed forms at sizes of order one.
    const ROUNDING_TOL: f64 = 1.0e-12;
    /// Points in the plane: on each axis, in each quadrant, at the chief.
    const POINTS: [(f64, f64); 7] =
        [(1.0, 0.0), (0.0, -1.0), (0.3, 0.4), (-2.0, 0.1), (0.05, -3.0), (-0.7, -0.7), (0.0, 0.0)];

    /// D'Amico Eq. 2.17 for the position, in units of the semi-major axis.
    fn position_at(roe: &QuasiNonsingularROE, u: f64) -> Vector3<f64> {
        let (sin_u, cos_u) = u.sin_cos();
        Vector3::new(
            roe.da - roe.dex * cos_u - roe.dey * sin_u,
            roe.dlambda + 2.0 * roe.dex * sin_u - 2.0 * roe.dey * cos_u,
            roe.dix * sin_u - roe.diy * cos_u,
        )
    }

    #[test]
    fn ellipse_passes_through_the_point_with_the_asked_separation() {
        for (radial, cross_track) in POINTS {
            let point = Vector3::new(radial, 5.0, cross_track);
            let distance = radial.hypot(cross_track);
            for min_semi_axis in [0.1, 0.5, 2.0] {
                let axes = smallest_through(radial, cross_track, min_semi_axis);
                for alignment in [AppliedEiAlignment::Parallel, AppliedEiAlignment::AntiParallel] {
                    for u in [0.0, 1.0, FRAC_PI_4 * 7.0] {
                        let roe = roe_at_position(&point, axes, alignment, u);
                        let miss = (position_at(&roe, u) - point).norm();
                        assert!(miss < ROUNDING_TOL, "{point:?}, {min_semi_axis}: miss {miss}");
                        let separation = min_rc_separation(&roe);
                        assert!(
                            separation >= min_semi_axis.min(distance) - ROUNDING_TOL,
                            "{point:?}, {min_semi_axis}: {separation}"
                        );
                    }
                }
            }
        }
    }

    /// No ellipse through the point that respects the limit is smaller. The scan
    /// runs over the phase `w` of the point on the ellipse.
    #[test]
    fn no_smaller_ellipse_exists() {
        const STEPS: u32 = 100_000;
        let size_sq = |axes: SemiAxes| axes.radial.powi(2) + axes.cross_track.powi(2);
        for (radial, cross_track) in [(0.3, 0.4), (-2.0, 0.1), (0.05, -3.0), (-0.7, -0.7)] {
            for min_semi_axis in [0.1, 0.45] {
                let scanned = (1..STEPS)
                    .map(|k| (TAU / 4.0 * f64::from(k) / f64::from(STEPS)).sin_cos())
                    .map(|(sin_w, cos_w)| SemiAxes {
                        radial: f64::abs(radial) / cos_w,
                        cross_track: f64::abs(cross_track) / sin_w,
                    })
                    .filter(|axes| axes.radial.min(axes.cross_track) >= min_semi_axis)
                    .map(size_sq)
                    .fold(f64::INFINITY, f64::min);
                let found = size_sq(smallest_through(radial, cross_track, min_semi_axis));
                assert!(found <= scanned + ROUNDING_TOL, "({radial}, {cross_track}): {found}");
                // The scan steps past the limit by at most 1e-4 of the size.
                assert!(found >= scanned * (1.0 - 1.0e-3), "({radial}, {cross_track}): {found}");
            }
        }
    }
}
