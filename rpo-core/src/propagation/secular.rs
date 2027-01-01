//! Relative motion under J2, propagated through the mean elements.
//!
//! Mean elements have a simple flow: `a`, `e` and `i` are constant and the three
//! angles advance at the rates of Koenig Eq. 13. Advancing the chief and the
//! deputy each at their own rates gives the relative motion without linearizing
//! in the separation.
//!
//! The state transition matrix of Koenig Eq. A6
//! ([`compute_stm`](crate::propagation::stm::compute_stm)) is the derivative of
//! this flow at zero separation. Its error grows with the square of the
//! separation: for a relative semi-major axis of 1 km in LEO, the next term of
//! the drift, `15/8 n δa²`, is 1.6 m per orbit. The matrix is the right tool for
//! small deviations, such as a covariance; this module is for the path itself.

use crate::constants::TWO_PI;
use crate::elements::roe::{compute_roe, deputy_from_roe};
use crate::propagation::j2_params::{compute_j2_params, J2Params};
use crate::propagation::propagator::PropagationError;
use crate::types::{MeanElements, QuasiNonsingularROE};

/// Propagate the ROE and the chief by `tau_s` under J2.
///
/// # Arguments
/// * `roe` - Quasi-nonsingular ROE at the start
/// * `chief_mean` - Chief mean elements at the start
/// * `tau_s` - Propagation time (seconds), may be negative
///
/// # Invariants
/// - `chief_mean.a_km > 0`, `0 <= chief_mean.e < 1`, and a chief that is not
///   equatorial
/// - `roe` and `chief_mean` at the same instant
///
/// # Validity
/// Secular rates are of first order in J2. Any eccentricity in [0, 1) and any
/// separation.
///
/// # Errors
/// Returns `PropagationError` if the chief or deputy elements are out of range,
/// or if the chief orbit is equatorial.
pub fn propagate_roe_j2(
    roe: &QuasiNonsingularROE,
    chief_mean: &MeanElements,
    tau_s: f64,
) -> Result<(QuasiNonsingularROE, MeanElements), PropagationError> {
    let deputy_mean = deputy_from_roe(chief_mean, roe)?;
    let chief = advance_mean(chief_mean, &compute_j2_params(chief_mean)?, tau_s);
    let deputy = advance_mean(&deputy_mean, &compute_j2_params(&deputy_mean)?, tau_s);
    Ok((compute_roe(&chief, &deputy)?, chief))
}

/// Advance the mean elements of one spacecraft at its secular J2 rates.
///
/// # Invariants
/// - `j2p` must correspond to `mean` (caller responsibility)
/// - `tau_s` must be finite
#[must_use]
pub fn advance_mean(mean: &MeanElements, j2p: &J2Params, tau_s: f64) -> MeanElements {
    MeanElements {
        raan_rad: (mean.raan_rad + j2p.raan_dot_rad_s * tau_s).rem_euclid(TWO_PI),
        aop_rad: (mean.aop_rad + j2p.aop_dot_rad_s * tau_s).rem_euclid(TWO_PI),
        mean_anomaly_rad: (mean.mean_anomaly_rad + j2p.m_dot_rad_s * tau_s).rem_euclid(TWO_PI),
        ..*mean
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::elements::roe_to_ric::roe_to_ric;
    use crate::propagation::stm::compute_stm;
    use crate::test_helpers::{
        iss_like_elements, koenig_table2_case1, koenig_table2_case2, koenig_table2_case3,
    };

    /// Position recovered by propagating forward and back (km). The flow is its
    /// own inverse, so only rounding of the wrapped angles is left.
    const ROUNDTRIP_TOL_KM: f64 = 1e-7;
    /// Spread allowed on the quadratic scaling of the STM error, which has
    /// cubic terms of relative size `‖δα‖`.
    const QUADRATIC_RATIO_TOL: f64 = 0.05;

    /// J2 changes the second-order drift by a fraction of this size.
    const SECOND_ORDER_RELATIVE_TOL: f64 = 0.01;

    fn chiefs() -> [MeanElements; 4] {
        [iss_like_elements(), koenig_table2_case1(), koenig_table2_case2(), koenig_table2_case3()]
    }

    fn sample_roe(a_km: f64) -> QuasiNonsingularROE {
        QuasiNonsingularROE {
            da: 1.0 / a_km,
            dlambda: 0.001,
            dex: 0.0001,
            dey: 0.0001,
            dix: 0.0005,
            diy: 0.0003,
        }
    }

    #[test]
    fn forward_then_back_returns_to_the_start() {
        for chief in chiefs() {
            let roe = sample_roe(chief.a_km);
            let (there, chief_there) = propagate_roe_j2(&roe, &chief, 7200.0).unwrap();
            let (back, chief_back) = propagate_roe_j2(&there, &chief_there, -7200.0).unwrap();
            let miss = roe_to_ric(&back, &chief_back).unwrap().position_ric_km
                - roe_to_ric(&roe, &chief).unwrap().position_ric_km;
            assert!(miss.norm() < ROUNDTRIP_TOL_KM, "e = {}: {} km", chief.e, miss.norm());
        }
    }

    /// The STM is the first-order part of this flow, so what it misses must drop
    /// by four when the separation is halved.
    #[test]
    fn stm_error_is_quadratic_in_the_separation() {
        for chief in chiefs() {
            let tau_s = chief.period().unwrap();
            let stm = compute_stm(&chief, tau_s).unwrap();
            let stm_error = |scale: f64| {
                let roe = sample_roe(chief.a_km).to_vector() * scale;
                let exact = propagate_roe_j2(&QuasiNonsingularROE::from_vector(&roe), &chief, tau_s)
                    .unwrap()
                    .0
                    .to_vector();
                (stm * roe - exact).norm()
            };
            let ratio = stm_error(1.0) / stm_error(0.5);
            assert!((ratio / 4.0 - 1.0).abs() < QUADRATIC_RATIO_TOL, "e = {}: {ratio}", chief.e);
        }
    }

    /// The drift of a semi-major axis offset, to the second order that the
    /// module documentation quotes.
    #[test]
    fn semi_major_axis_offset_drifts_at_second_order() {
        let chief = iss_like_elements();
        let da = 1.0 / chief.a_km;
        let drift = |da: f64| {
            let roe = QuasiNonsingularROE { da, ..Default::default() };
            propagate_roe_j2(&roe, &chief, chief.period().unwrap()).unwrap().0.dlambda
        };
        // The even part of the drift is the second-order term: 15/8 n da^2 T.
        let second_order = f64::midpoint(drift(da), drift(-da));
        let expected = 15.0 / 8.0 * TWO_PI * da * da;
        assert!((second_order / expected - 1.0).abs() < SECOND_ORDER_RELATIVE_TOL, "{second_order} vs {expected}");
    }
}
