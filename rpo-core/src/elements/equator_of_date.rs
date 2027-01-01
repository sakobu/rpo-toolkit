//! Direction of Earth's axis, and the equatorial frame that goes with it.
//!
//! ECI states in this crate are on the J2000 axes, but J2 is symmetric about the
//! axis Earth turns about now. Precession separates the two by about 20 arcsec
//! per year, 0.13 deg in 2024. Applying J2 about the J2000 `+Z` axis misplaces
//! the kilometers-sized short-period motion by several meters. For two
//! spacecraft 50 km apart that is up to 3 m of false along-track drift per orbit.
//!
//! # Method
//!
//! The axis is the Celestial Intermediate Pole. Its coordinates `X`, `Y` are the
//! polynomial part of IERS Eq. 5.16, and the matrix is the transpose of
//! IERS Eq. 5.10,
//!
//! ```text
//!        | 1 - aX^2   -aXY       X                |
//! Q(t) = | -aXY       1 - aY^2   Y                |,   a = 1 / (1 + Z)
//!        | -X         -Y         1 - a(X^2 + Y^2) |
//! ```
//!
//! This is the smallest rotation that takes one pole to the other, so the node
//! of an orbit is measured from nearly the same direction as in J2000.
//!
//! # Validity
//!
//! - Nutation is left out: at most 10 arcsec, or 2 percent of the correction in
//!   2024. So is the locator `s`, under 0.01 arcsec in this century, which only
//!   shifts the origin of the node.
//! - Centuries around J2000. No singularities there.
//!
//! # Reference
//!
//! Petit and Luzum (eds.), *IERS Conventions (2010)*, Technical Note 36, Ch. 5.

use hifitime::Epoch;
use nalgebra::{Matrix3, Vector3};

/// Coefficients of `X` in powers of Julian centuries (arcsec), IERS Eq. 5.16.
/// Fourth and higher powers are under 1e-5 arcsec in this century.
const POLE_X_ARCSEC: [f64; 4] = [-0.016_617, 2_004.191_898, -0.429_782_9, -0.198_618_34];

/// Coefficients of `Y` in powers of Julian centuries (arcsec), IERS Eq. 5.16.
/// Fourth and higher powers are under 2e-3 arcsec in this century.
const POLE_Y_ARCSEC: [f64; 4] = [-0.006_951, -0.025_896, -22.407_274_7, 0.001_900_59];

/// Evaluate a polynomial in arcseconds and return radians.
fn arcsec_polynomial_rad(coefficients: &[f64], t: f64) -> f64 {
    (coefficients.iter().rev().fold(0.0, |sum, c| sum * t + c) / 3600.0).to_radians()
}

/// Unit vector along Earth's axis at `epoch`, on the J2000 axes.
#[must_use]
pub fn earth_pole_eci(epoch: Epoch) -> Vector3<f64> {
    let t = epoch.to_tt_centuries_j2k();
    let x = arcsec_polynomial_rad(&POLE_X_ARCSEC, t);
    let y = arcsec_polynomial_rad(&POLE_Y_ARCSEC, t);
    Vector3::new(x, y, (1.0 - x * x - y * y).sqrt())
}

/// Rotation from the J2000 axes to the equatorial axes of `epoch`, whose `+Z` is
/// [`earth_pole_eci`].
///
/// # Invariants
/// - Result is orthonormal with `det = +1`
#[must_use]
pub fn dcm_eci_to_equator_of_date(epoch: Epoch) -> Matrix3<f64> {
    let pole = earth_pole_eci(epoch);
    let (x, y, z) = (pole.x, pole.y, pole.z);
    let a = 1.0 / (1.0 + z);
    Matrix3::new(
        1.0 - a * x * x, -a * x * y,      -x,
        -a * x * y,      1.0 - a * y * y, -y,
        x,               y,               z,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_helpers::{j2000_epoch, test_epoch};

    /// Orthonormality and pole alignment: rounding of a few products.
    const DCM_TOL: f64 = 1e-15;
    /// Agreement with ERFA (rad), 1e-3 arcsec. ERFA derives the pole from
    /// precession angles, which agree with the polynomials to about 1e-4 arcsec.
    const ERFA_TOL_RAD: f64 = 5e-9;
    /// The published constant terms (rad): the offset of the J2000 mean pole
    /// from the frame axis is below 0.02 arcsec.
    const J2000_POLE_TOL_RAD: f64 = 1e-7;

    /// Reference: bias-precession matrix `pmat06` of ERFA 2.0 at
    /// 2024-01-01T00:00:00 UTC, bottom row.
    #[test]
    fn pole_matches_erfa() {
        let epoch = Epoch::from_gregorian_utc_at_midnight(2024, 1, 1);
        let pole = earth_pole_eci(epoch);
        assert!((pole.x - 2.331_636_494_244_728e-3).abs() < ERFA_TOL_RAD, "{pole}");
        assert!((pole.y + 6.319_622_274_597_592e-6).abs() < ERFA_TOL_RAD, "{pole}");
    }

    #[test]
    fn j2000_axes_are_recovered_at_j2000() {
        let dcm = dcm_eci_to_equator_of_date(j2000_epoch());
        assert!((dcm - Matrix3::identity()).norm() < 2.0 * J2000_POLE_TOL_RAD, "{dcm}");
    }

    #[test]
    fn dcm_is_a_rotation_that_takes_the_pole_to_z() {
        let dcm = dcm_eci_to_equator_of_date(test_epoch());
        assert!((dcm * dcm.transpose() - Matrix3::identity()).norm() < DCM_TOL);
        assert!((dcm.determinant() - 1.0).abs() < DCM_TOL);
        assert!((dcm * earth_pole_eci(test_epoch()) - Vector3::z()).norm() < DCM_TOL);
    }
}
