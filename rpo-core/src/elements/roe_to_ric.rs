//! Exact mapping between relative orbital elements and the RIC frame.
//!
//! The quasi-nonsingular ROE (Koenig Eq. 2) are differences of *mean* elements.
//! The relative state in the RIC frame is a difference of *actual* positions and
//! velocities. This module goes from one to the other without approximating the
//! geometry:
//!
//! ```text
//! chief mean elements ─┬──────────────────────────> chief ECI state ──┬─> RIC
//!                      └─ + ROE ─> deputy mean ───> deputy ECI state ─┘
//! ```
//!
//! Every arrow is a closed-form inverse pair: [`compute_roe`] and
//! [`deputy_from_roe`], [`state_to_mean`] and [`mean_to_state`],
//! [`eci_to_ric_relative`] and [`ric_to_eci_state`].
//!
//! The linear map of D'Amico Eq. 2.17 is the limit of this one for a circular
//! chief, no J2 and zero separation. Its error is of first order in each of the
//! three: with a 5 km separation, an eccentricity of 0.001 and J2 in LEO, it is
//! several meters. Formation design still uses it, where its structure is
//! what makes the e/i geometry solvable by hand.
//!
//! # Validity
//!
//! - Any eccentricity in [0, 1) and any separation, up to the first order in J2
//!   of [`crate::elements::mean_osculating`].
//! - Equatorial chiefs are rejected: `δiy = (Ω_d - Ω_c) sin i` cannot hold the
//!   node of the deputy there.

use hifitime::Epoch;
use nalgebra::{SMatrix, SVector, Vector3};

use crate::constants::JD_J2000;
use crate::elements::eci_ric_dcm::{eci_to_ric_relative, ric_to_eci_state};
use crate::elements::keplerian_conversions::ConversionError;
use crate::elements::mean_osculating::{mean_to_state, state_to_mean};
use crate::elements::roe::{compute_roe, deputy_from_roe};
use crate::types::{MeanElements, QuasiNonsingularROE, RICState, StateVector};

/// Step of the central differences over the ROE (dimensionless).
///
/// About 70 m in LEO. The truncation error relative to the derivative is of
/// order `step^2 = 1e-10`, and so is rounding: positions carry about 1e-12 km.
const ROE_DIFFERENCE_STEP: f64 = 1e-5;

/// Largest change of the minimum-norm ROE between iterations at which it has
/// converged (dimensionless). About 10 micrometers in LEO.
const MINIMUM_NORM_TOL: f64 = 1e-12;

/// Iteration limit of the minimum-norm ROE. Each pass shrinks the error by about
/// the separation over the orbit radius, so proximity operations take 3 or 4.
const MINIMUM_NORM_MAX_ITER: usize = 30;

/// Errors from finding the ROE of a RIC position.
#[derive(Debug, Clone, thiserror::Error)]
pub enum RicError {
    /// The position Jacobian has lost rank; no minimum-norm ROE exists.
    #[error("RIC position does not determine a minimum-norm ROE: the position Jacobian is singular")]
    SingularPositionMatrix,
    /// The position is too far from the chief for the iteration to settle.
    #[error("no minimum-norm ROE found after {iterations} iterations; RIC position error = {position_error_km:.3e} km")]
    MinimumNormNoConvergence {
        /// Number of iterations completed.
        iterations: usize,
        /// Distance between the wanted position and the last iterate (km).
        position_error_km: f64,
    },
    /// The chief or deputy orbit has no valid elements.
    #[error("invalid orbital elements: {0}")]
    Conversion(#[from] ConversionError),
}

/// Actual states of two spacecraft at one instant, on J2000 inertial axes.
#[derive(Debug, Clone, Copy)]
pub(crate) struct SpacecraftPair {
    pub chief: StateVector,
    pub deputy: StateVector,
}

/// Epoch at which [`states_from_roe`] gives its states.
///
/// The epoch only sets how the equator of date is tilted, which turns both states
/// alike and cancels in the relative state. At J2000 there is no tilt.
fn untilted_epoch() -> Epoch {
    Epoch::from_jde_utc(JD_J2000)
}

/// ECI state of the chief alone, as in [`states_from_roe`].
fn chief_state(chief: &MeanElements) -> Result<StateVector, ConversionError> {
    chief.validate()?;
    mean_to_state(chief, untilted_epoch())
}

/// ECI state of the deputy alone, as in [`states_from_roe`].
///
/// # Invariants
/// - `chief` has passed [`MeanElements::validate`]
fn deputy_state(
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
) -> Result<StateVector, ConversionError> {
    mean_to_state(&deputy_from_roe(chief, roe)?, untilted_epoch())
}

/// ECI states of the chief and of the deputy with the given ROE.
pub(crate) fn states_from_roe(
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
) -> Result<SpacecraftPair, ConversionError> {
    Ok(SpacecraftPair {
        chief: chief_state(chief)?,
        deputy: deputy_state(roe, chief)?,
    })
}

/// RIC relative state of the deputy with the given ROE.
///
/// # Arguments
/// * `roe` - Quasi-nonsingular relative orbital elements
/// * `chief` - Chief mean elements at the same instant
///
/// # Invariants
/// - `chief.a_km > 0`, `0 <= chief.e < 1`, and a chief that is not equatorial
/// - `roe` and `chief` at the same instant
///
/// # Errors
/// - [`ConversionError::KeplerFailure`] if the chief or deputy has `a <= 0` or
///   `e` outside [0, 1)
/// - [`ConversionError::EquatorialChief`] if the chief orbit is equatorial
pub fn roe_to_ric(
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
) -> Result<RICState, ConversionError> {
    let states = states_from_roe(roe, chief)?;
    Ok(eci_to_ric_relative(&states.chief, &states.deputy)?)
}

/// ROE of the deputy with the given RIC relative state.
///
/// Inverse of [`roe_to_ric`].
///
/// # Invariants
/// - `chief.a_km > 0`, `0 <= chief.e < 1`, and a chief that is not equatorial
/// - `ric` and `chief` at the same instant
///
/// # Errors
/// - [`ConversionError`] as for [`roe_to_ric`]
/// - [`ConversionError::UnboundOrbit`] if the deputy is on an escape trajectory
pub fn ric_to_roe(
    ric: &RICState,
    chief: &MeanElements,
) -> Result<QuasiNonsingularROE, ConversionError> {
    let chief_state = chief_state(chief)?;
    let deputy = state_to_mean(&ric_to_eci_state(&chief_state, ric)?)?;
    compute_roe(chief, &deputy)
}

/// Derivative of the RIC state with respect to the ROE, at the given ROE.
///
/// Rows are `[r_R, r_I, r_C, v_R, v_I, v_C]` (km, km/s), columns
/// `[δa, δλ, δex, δey, δix, δiy]`. Maps small deviations, such as a covariance,
/// from one to the other. Evaluated by central differences of [`roe_to_ric`], so
/// it contains every effect that the map does.
///
/// # Errors
/// As for [`roe_to_ric`].
pub fn roe_to_ric_jacobian(
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
) -> Result<SMatrix<f64, 6, 6>, ConversionError> {
    let center = roe.to_vector();
    let chief_state = chief_state(chief)?;
    let ric_at = |roe: SVector<f64, 6>| -> Result<RICState, ConversionError> {
        let deputy = deputy_state(&QuasiNonsingularROE::from_vector(&roe), chief)?;
        Ok(eci_to_ric_relative(&chief_state, &deputy)?)
    };
    let mut jacobian = SMatrix::<f64, 6, 6>::zeros();
    for j in 0..6 {
        let mut step = SVector::<f64, 6>::zeros();
        step[j] = ROE_DIFFERENCE_STEP;
        let above = ric_at(center + step)?;
        let below = ric_at(center - step)?;
        let position = (above.position_ric_km - below.position_ric_km) / (2.0 * ROE_DIFFERENCE_STEP);
        let velocity =
            (above.velocity_ric_km_s - below.velocity_ric_km_s) / (2.0 * ROE_DIFFERENCE_STEP);
        jacobian.fixed_view_mut::<3, 1>(0, j).copy_from(&position);
        jacobian.fixed_view_mut::<3, 1>(3, j).copy_from(&velocity);
    }
    Ok(jacobian)
}

/// ROE of smallest norm that puts the deputy at a RIC position.
///
/// A position fixes three of the six ROE. Of the orbits that are left, this is
/// the one closest to the chief's.
///
/// # Algorithm
/// Repeats the pseudo-inverse solution of the linearized constraint,
/// `δα ← T⁺ (r - r(δα) + T δα)` with `T = d r / d δα`, until `δα` settles. At
/// the fixed point `r(δα) = r` and `δα` lies in the row space of `T`, which are
/// the conditions for a minimum of `‖δα‖` on the constraint.
///
/// # Errors
/// - [`RicError::SingularPositionMatrix`] if `T·Tᵀ` is singular
/// - [`RicError::MinimumNormNoConvergence`] if the position is so far away that
///   the iteration does not settle
/// - [`RicError::Conversion`] as for [`roe_to_ric`]
pub fn ric_position_to_roe(
    position_ric_km: &Vector3<f64>,
    chief: &MeanElements,
) -> Result<QuasiNonsingularROE, RicError> {
    let mut roe = QuasiNonsingularROE::default();
    for _ in 0..MINIMUM_NORM_MAX_ITER {
        let reached = roe_to_ric(&roe, chief)?.position_ric_km;
        let jacobian = roe_to_ric_jacobian(&roe, chief)?;
        let t_pos: SMatrix<f64, 3, 6> = jacobian.fixed_rows::<3>(0).into();
        let gram_inv =
            (t_pos * t_pos.transpose()).try_inverse().ok_or(RicError::SingularPositionMatrix)?;
        let next =
            t_pos.transpose() * gram_inv * (position_ric_km - reached + t_pos * roe.to_vector());
        let change = (next - roe.to_vector()).norm();
        roe = QuasiNonsingularROE::from_vector(&next);
        if change <= MINIMUM_NORM_TOL {
            return Ok(roe);
        }
    }
    let reached = roe_to_ric(&roe, chief)?.position_ric_km;
    Err(RicError::MinimumNormNoConvergence {
        iterations: MINIMUM_NORM_MAX_ITER,
        position_error_km: (position_ric_km - reached).norm(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_helpers::{
        iss_like_elements, koenig_table2_case1, koenig_table2_case2, koenig_table2_case3,
    };
    use crate::types::KeplerError;

    /// Position and velocity agreement of exact inverses (km, km/s). Rounding of
    /// ECI positions is about 1e-12 km, and the mean-element iteration stops at
    /// about 1e-9 km.
    const INVERSE_TOL: f64 = 1e-8;
    /// Relative agreement of the Jacobian with a finite change of 1e-6.
    const JACOBIAN_RELATIVE_TOL: f64 = 1e-4;
    /// Agreement with D'Amico Eq. 2.17 relative to the semi-major axis, for a
    /// circular chief. J2 R^2/a^2 is 1e-3, with coefficients up to about 6.
    const NEAR_CIRCULAR_TOL: f64 = 1e-2;
    /// Part of the minimum-norm ROE outside the row space of the Jacobian,
    /// relative to its size.
    const ROW_SPACE_TOL: f64 = 1e-8;

    fn chiefs() -> [MeanElements; 4] {
        [iss_like_elements(), koenig_table2_case1(), koenig_table2_case2(), koenig_table2_case3()]
    }

    fn sample_roe() -> QuasiNonsingularROE {
        QuasiNonsingularROE {
            da: 1e-4,
            dlambda: 2e-3,
            dex: 3e-4,
            dey: -2e-4,
            dix: 4e-4,
            diy: 1e-4,
        }
    }

    #[test]
    fn zero_roe_is_the_chief_itself() {
        for chief in chiefs() {
            let ric = roe_to_ric(&QuasiNonsingularROE::default(), &chief).unwrap();
            assert!(ric.position_ric_km.norm() < INVERSE_TOL);
            assert!(ric.velocity_ric_km_s.norm() < INVERSE_TOL);
        }
    }

    #[test]
    fn ric_to_roe_inverts_roe_to_ric() {
        for chief in chiefs() {
            let ric = roe_to_ric(&sample_roe(), &chief).unwrap();
            let recovered = ric_to_roe(&ric, &chief).unwrap();
            let error = (recovered.to_vector() - sample_roe().to_vector()).norm();
            assert!(error * chief.a_km < INVERSE_TOL, "e = {}: {error}", chief.e);
        }
    }

    /// D'Amico Eq. 2.17 is the limit for a circular chief and no separation.
    /// Position rows, and velocity rows from their time derivative.
    #[test]
    fn jacobian_tends_to_damico_eq217_for_a_circular_chief() {
        for k in 0..8 {
            let chief = MeanElements {
                e: 0.0,
                mean_anomaly_rad: f64::from(k) * std::f64::consts::FRAC_PI_4,
                ..iss_like_elements()
            };
            let (s, c) = chief.mean_arg_of_lat().sin_cos();
            #[rustfmt::skip]
            let damico = SMatrix::<f64, 6, 6>::from_row_slice(&[
                1.0,  0.0, -c,       -s,       0.0, 0.0,
                0.0,  1.0, 2.0 * s,  -2.0 * c, 0.0, 0.0,
                0.0,  0.0, 0.0,      0.0,      s,   -c,
                0.0,  0.0, s,        -c,       0.0, 0.0,
                -1.5, 0.0, 2.0 * c,  2.0 * s,  0.0, 0.0,
                0.0,  0.0, 0.0,      0.0,      c,   s,
            ]);
            let mut exact = roe_to_ric_jacobian(&QuasiNonsingularROE::default(), &chief).unwrap();
            let a = chief.a_km;
            let n = chief.mean_motion().unwrap();
            exact.fixed_rows_mut::<3>(0).scale_mut(1.0 / a);
            exact.fixed_rows_mut::<3>(3).scale_mut(1.0 / (a * n));
            let worst = (exact - damico).amax();
            assert!(worst < NEAR_CIRCULAR_TOL, "u = {k}/8 turn: {worst}");
        }
    }

    #[test]
    fn jacobian_predicts_a_small_change() {
        let change = SVector::<f64, 6>::new(1e-6, -2e-6, 1e-6, 2e-6, -1e-6, 1e-6);
        for chief in chiefs() {
            let moved = QuasiNonsingularROE::from_vector(&(sample_roe().to_vector() + change));
            let actual = roe_to_ric(&moved, &chief).unwrap().position_ric_km
                - roe_to_ric(&sample_roe(), &chief).unwrap().position_ric_km;
            let jacobian = roe_to_ric_jacobian(&sample_roe(), &chief).unwrap();
            let predicted = jacobian.fixed_rows::<3>(0) * change;
            let error = (actual - predicted).norm() / actual.norm();
            assert!(error < JACOBIAN_RELATIVE_TOL, "e = {}: {error}", chief.e);
        }
    }

    /// The result must be at the position, and have no part that could be taken
    /// away without leaving it.
    #[test]
    fn minimum_norm_roe_reaches_the_position_and_is_minimal() {
        for chief in chiefs() {
            for position in [Vector3::new(1.0, 5.0, 0.5), Vector3::new(0.0, 50.0, 0.0)] {
                let roe = ric_position_to_roe(&position, &chief).unwrap();
                let reached = roe_to_ric(&roe, &chief).unwrap().position_ric_km;
                assert!((reached - position).norm() < INVERSE_TOL, "e = {}", chief.e);

                let jacobian = roe_to_ric_jacobian(&roe, &chief).unwrap();
                let t_pos: SMatrix<f64, 3, 6> = jacobian.fixed_rows::<3>(0).into();
                let gram_inv = (t_pos * t_pos.transpose()).try_inverse().unwrap();
                let in_row_space = t_pos.transpose() * gram_inv * t_pos * roe.to_vector();
                let excess = (roe.to_vector() - in_row_space).norm() / roe.to_vector().norm();
                assert!(excess < ROW_SPACE_TOL, "e = {}: {excess}", chief.e);
            }
        }
    }

    #[test]
    fn rejects_chiefs_without_relative_elements() {
        let below_zero = MeanElements { a_km: -100.0, ..iss_like_elements() };
        assert!(matches!(
            roe_to_ric(&sample_roe(), &below_zero),
            Err(ConversionError::KeplerFailure(KeplerError::InvalidSemiMajorAxis { .. }))
        ));
        let equatorial = MeanElements { i_rad: 0.0, ..iss_like_elements() };
        assert!(matches!(
            roe_to_ric(&sample_roe(), &equatorial),
            Err(ConversionError::EquatorialChief { .. })
        ));
    }
}
