//! Effect of an impulsive burn on the relative orbital elements.
//!
//! A burn changes the velocity of the deputy and nothing else. Its effect on the
//! ROE is therefore found by taking the deputy to its actual state, adding the
//! delta-v along the chief's RIC axes, and reading the elements back. No
//! linearization in the delta-v, the eccentricity or the separation is involved.
//!
//! Gauss' variational equations in the form of D'Amico Eq. 2.38 are the limit of
//! this for a small burn by a deputy next to a circular chief. They use the
//! deputy's distance, speed and axes as if they were the chief's, which for a
//! 1 m/s burn in LEO costs several meters of along-track drift per orbit.
//!
//! # Validity
//!
//! - Any burn that leaves the deputy on a bound orbit, any eccentricity in
//!   [0, 1) and any separation, up to the first order in J2 of
//!   [`crate::elements::mean_osculating`].
//! - Equatorial chiefs are rejected, as in [`roe_to_ric`](mod@crate::elements::roe_to_ric).

use nalgebra::{SMatrix, SVector, Vector3};

use crate::elements::eci_ric_dcm::ric_to_eci_dv;
use crate::elements::keplerian_conversions::ConversionError;
use crate::elements::mean_osculating::state_to_mean;
use crate::elements::roe_to_ric::{states_from_roe, SpacecraftPair};
use crate::elements::roe::compute_roe;
use crate::types::{MeanElements, QuasiNonsingularROE, StateVector};

/// Step of the central differences over the delta-v (km/s), 1 cm/s.
///
/// Small against orbital speed, so truncation is about 1e-12 of the derivative,
/// and large against the 1e-12 km/s that the mean-element iteration resolves.
const DV_DIFFERENCE_STEP_KM_S: f64 = 1e-5;

/// ROE after an impulsive burn by the deputy.
///
/// # Arguments
/// * `roe` - ROE before the burn
/// * `dv_ric_km_s` - Delta-v on the chief's RIC axes (km/s)
/// * `chief` - Chief mean elements at the burn
///
/// # Invariants
/// - `chief.a_km > 0`, `0 <= chief.e < 1`, and a chief that is not equatorial
/// - `roe` and `chief` at the same instant
///
/// # Errors
/// - [`ConversionError::KeplerFailure`] if the chief or deputy elements are
///   invalid
/// - [`ConversionError::EquatorialChief`] if the chief orbit is equatorial
/// - [`ConversionError::UnboundOrbit`] if the burn puts the deputy on an escape
///   trajectory
pub fn apply_maneuver(
    roe: &QuasiNonsingularROE,
    dv_ric_km_s: &Vector3<f64>,
    chief: &MeanElements,
) -> Result<QuasiNonsingularROE, ConversionError> {
    roe_after_burn(&states_from_roe(roe, chief)?, dv_ric_km_s, chief)
}

/// [`apply_maneuver`] for states that are already known.
fn roe_after_burn(
    before: &SpacecraftPair,
    dv_ric_km_s: &Vector3<f64>,
    chief: &MeanElements,
) -> Result<QuasiNonsingularROE, ConversionError> {
    let after = StateVector {
        velocity_eci_km_s: before.deputy.velocity_eci_km_s
            + ric_to_eci_dv(dv_ric_km_s, &before.chief)?,
        ..before.deputy
    };
    compute_roe(chief, &state_to_mean(&after)?)
}

/// Derivative of the post-burn ROE with respect to the delta-v (s/km).
///
/// Maps the execution error of a burn to ROE. The columns are the RIC axes.
///
/// # Invariants
/// - `chief.a_km > 0`, `0 <= chief.e < 1`, and a chief that is not equatorial
/// - `roe` and `chief` at the same instant
///
/// # Errors
/// As for [`apply_maneuver`].
pub fn maneuver_jacobian(
    roe: &QuasiNonsingularROE,
    dv_ric_km_s: &Vector3<f64>,
    chief: &MeanElements,
) -> Result<SMatrix<f64, 6, 3>, ConversionError> {
    let before = states_from_roe(roe, chief)?;
    let mut jacobian = SMatrix::<f64, 6, 3>::zeros();
    for j in 0..3 {
        let mut step = Vector3::zeros();
        step[j] = DV_DIFFERENCE_STEP_KM_S;
        let above = roe_after_burn(&before, &(dv_ric_km_s + step), chief)?;
        let below = roe_after_burn(&before, &(dv_ric_km_s - step), chief)?;
        let column: SVector<f64, 6> =
            (above.to_vector() - below.to_vector()) / (2.0 * DV_DIFFERENCE_STEP_KM_S);
        jacobian.set_column(j, &column);
    }
    Ok(jacobian)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::elements::eci_ric_dcm::eci_to_ric_dv;
    use crate::test_helpers::{
        iss_like_elements, koenig_table2_case1, koenig_table2_case2, koenig_table2_case3,
    };

    /// Agreement of states that must be equal (km, km/s). The mean-element
    /// iteration stops at about 1e-9 km.
    const STATE_TOL: f64 = 1e-8;
    /// Agreement with D'Amico Eq. 2.38 relative to `1/(n a)`, next to a circular
    /// chief. J2 R^2/a^2 is 1e-3, with coefficients up to about 6.
    const NEAR_CIRCULAR_TOL: f64 = 1e-2;
    /// Relative agreement of the Jacobian with a finite change of 1 mm/s.
    const JACOBIAN_RELATIVE_TOL: f64 = 1e-4;

    fn chiefs() -> [MeanElements; 4] {
        [iss_like_elements(), koenig_table2_case1(), koenig_table2_case2(), koenig_table2_case3()]
    }

    fn sample_roe() -> QuasiNonsingularROE {
        QuasiNonsingularROE { dlambda: 3e-3, dex: 2e-4, diy: 2e-4, ..Default::default() }
    }

    /// What a burn is: the same position, and a velocity that differs by the
    /// delta-v on the chief's axes.
    #[test]
    fn changes_the_velocity_by_the_delta_v_and_nothing_else() {
        let dv = Vector3::new(0.002, -0.003, 0.001);
        for chief in chiefs() {
            let after_roe = apply_maneuver(&sample_roe(), &dv, &chief).unwrap();
            let before = states_from_roe(&sample_roe(), &chief).unwrap();
            let after = states_from_roe(&after_roe, &chief).unwrap();
            let moved_km = after.deputy.position_eci_km - before.deputy.position_eci_km;
            assert!(moved_km.norm() < STATE_TOL, "e = {}: {} km", chief.e, moved_km.norm());
            let gained = eci_to_ric_dv(
                &(after.deputy.velocity_eci_km_s - before.deputy.velocity_eci_km_s),
                &before.chief,
            )
            .unwrap();
            assert!((gained - dv).norm() < STATE_TOL, "e = {}: {gained}", chief.e);
        }
    }

    #[test]
    fn opposite_burn_undoes_it() {
        let dv = Vector3::new(0.002, -0.003, 0.001);
        for chief in chiefs() {
            let there = apply_maneuver(&sample_roe(), &dv, &chief).unwrap();
            let back = apply_maneuver(&there, &-dv, &chief).unwrap();
            let error = (back.to_vector() - sample_roe().to_vector()).norm();
            assert!(error * chief.a_km < STATE_TOL, "e = {}: {error}", chief.e);
        }
    }

    #[test]
    fn jacobian_tends_to_damico_eq238_next_to_a_circular_chief() {
        for k in 0..8 {
            let chief = MeanElements {
                e: 0.0,
                mean_anomaly_rad: f64::from(k) * std::f64::consts::FRAC_PI_4,
                ..iss_like_elements()
            };
            let (s, c) = chief.mean_arg_of_lat().sin_cos();
            #[rustfmt::skip]
            let damico = SMatrix::<f64, 6, 3>::from_row_slice(&[
                0.0,  2.0,     0.0,
                -2.0, 0.0,     0.0,
                s,    2.0 * c, 0.0,
                -c,   2.0 * s, 0.0,
                0.0,  0.0,     c,
                0.0,  0.0,     s,
            ]);
            let exact = maneuver_jacobian(&QuasiNonsingularROE::default(), &Vector3::zeros(), &chief)
                .unwrap()
                * (chief.mean_motion().unwrap() * chief.a_km);
            let worst = (exact - damico).amax();
            assert!(worst < NEAR_CIRCULAR_TOL, "u = {k}/8 turn: {worst}");
        }
    }

    #[test]
    fn jacobian_predicts_a_small_change() {
        let dv = Vector3::new(0.002, -0.003, 0.001);
        let change = Vector3::new(1e-6, 1e-6, -1e-6);
        for chief in chiefs() {
            let actual = apply_maneuver(&sample_roe(), &(dv + change), &chief).unwrap().to_vector()
                - apply_maneuver(&sample_roe(), &dv, &chief).unwrap().to_vector();
            let predicted = maneuver_jacobian(&sample_roe(), &dv, &chief).unwrap() * change;
            let error = (actual - predicted).norm() / actual.norm();
            assert!(error < JACOBIAN_RELATIVE_TOL, "e = {}: {error}", chief.e);
        }
    }

    #[test]
    fn rejects_a_burn_to_escape() {
        let dv = Vector3::new(0.0, 5.0, 0.0);
        assert!(matches!(
            apply_maneuver(&sample_roe(), &dv, &iss_like_elements()),
            Err(ConversionError::UnboundOrbit { .. })
        ));
    }
}
