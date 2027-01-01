//! Differential drag added to the relative motion under J2 (Koenig Sec. VIII).
//!
//! Koenig's density-model-free formulation augments the ROE with the time
//! derivatives that drag causes and treats those as constant (Eqs. 74 to 77).
//! Real drag is not constant along an orbit: density changes with altitude, so a
//! spacecraft loses more energy near perigee. The constant rates are right once
//! per revolution and wrong in between, which leaves a false semi-major axis at
//! any other point of the orbit and with it a false along-track drift.
//!
//! This module keeps Koenig's plant and adds the variation along the orbit as a
//! Fourier series in the mean anomaly:
//!
//! ```text
//! b(M) = mean + sum_k [ cos_k cos(k M) + sin_k sin(k M) ]
//! ```
//!
//! # Method
//!
//! In the primed ROE, whose eccentricity vector is turned into the perigee frame
//! of the chief, the motion is `d(roe')/dt = A roe' + b'(M(t))`. The plant `A` is
//! constant and `A A = 0`, so `exp(A t) = I + A t` and the displacement after
//! `tau`, starting from zero, is
//!
//! ```text
//! roe'(tau) = B1 + A B2,   B1 = integral of b',   B2 = integral of B1
//! ```
//!
//! With constant rates `B1 = b' tau` and `B2 = b' tau^2 / 2`, which is Koenig
//! Eq. D2. The harmonics integrate in closed form as well.
//!
//! # Validity
//!
//! - Rates belong to the chief orbit, the two spacecraft and the atmosphere they
//!   were measured with ([`fit_drag_rates`]). They repeat every revolution, so
//!   the decay of the orbit must stay small against the density scale height
//!   (about 60 km at 400 km altitude).
//! - Density is taken at the chief. A deputy some kilometers higher or lower
//!   feels a few percent less or more drag.
//! - Drag does not change the J2 motion of the separation itself; that product
//!   of two small quantities is neglected.
//!
//! # References
//!
//! - Koenig, Guffanti, D'Amico, JGCD 2017: Eq. 74 (rates), Eqs. 76 and 77
//!   (drag-only STM and its integral), Eq. A6 (J2 plant), Eq. D2 (result)

use nalgebra::Vector6;
use serde::{Deserialize, Serialize};

use crate::propagation::j2_params::{compute_j2_params, J2Params};
use crate::propagation::propagator::PropagationError;
use crate::propagation::secular::propagate_roe_j2;
use crate::types::{Matrix6, MeanElements, QuasiNonsingularROE};

mod fit;

pub use fit::{drag_sampling, fit_drag_rates, DragFitError, DragSampling};

/// Time derivatives of the quasi-nonsingular ROE (1/s).
///
/// The eccentricity components are Koenig's primed ones (Eq. 74): `x` points to
/// the perigee of the chief and `y` is 90 degrees ahead of it. All the others are
/// those of [`QuasiNonsingularROE`].
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RoeRates {
    /// Relative semi-major axis rate (1/s).
    pub da_dot: f64,
    /// Relative mean longitude rate (1/s), without the drift that follows from `da`.
    pub dlambda_dot: f64,
    /// Relative eccentricity rate toward the perigee of the chief (1/s).
    pub dex_dot: f64,
    /// Relative eccentricity rate 90 degrees ahead of the perigee (1/s).
    pub dey_dot: f64,
    /// Relative inclination vector rate, x-component (1/s).
    pub dix_dot: f64,
    /// Relative inclination vector rate, y-component (1/s).
    pub diy_dot: f64,
}

impl RoeRates {
    fn to_vector(self) -> Vector6<f64> {
        Vector6::new(
            self.da_dot,
            self.dlambda_dot,
            self.dex_dot,
            self.dey_dot,
            self.dix_dot,
            self.diy_dot,
        )
    }

    fn from_vector(v: &Vector6<f64>) -> Self {
        Self {
            da_dot: v[0],
            dlambda_dot: v[1],
            dex_dot: v[2],
            dey_dot: v[3],
            dix_dot: v[4],
            diy_dot: v[5],
        }
    }
}

/// One harmonic of the drag rates in the mean anomaly of the chief.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RoeRateHarmonic {
    /// Amplitude of `cos(k M)`.
    pub cos: RoeRates,
    /// Amplitude of `sin(k M)`.
    pub sin: RoeRates,
}

/// Differential drag between two spacecraft: the ROE rates that it causes.
///
/// Usually measured on a full-physics arc and fitted with [`fit_drag_rates`].
/// Without harmonics this is the constant-rate model of Koenig Sec. VIII.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DragConfig {
    /// Rates averaged over a revolution.
    pub mean: RoeRates,
    /// Variation along the orbit. The first entry is the once-per-revolution
    /// harmonic, `k = 1`.
    pub harmonics: Vec<RoeRateHarmonic>,
}

impl DragConfig {
    /// No differential drag.
    #[must_use]
    pub fn zero() -> Self {
        Self::default()
    }
}

/// Propagate the ROE under J2 and differential drag.
///
/// The J2 motion comes from [`propagate_roe_j2`], without linearization in the
/// separation. [`drag_displacement`] adds what drag changes, which does not
/// depend on the ROE.
///
/// Returns the propagated ROE and the propagated chief mean elements. Those
/// follow J2 alone: the decay of the chief itself is not modeled.
///
/// # Arguments
/// * `roe` - Initial quasi-nonsingular ROE
/// * `chief_mean` - Chief mean elements at the start
/// * `drag` - Differential drag rates
/// * `tau_s` - Propagation time (seconds), may be negative
///
/// # Errors
/// As for [`propagate_roe_j2`].
pub fn propagate_roe_j2_drag(
    roe: &QuasiNonsingularROE,
    chief_mean: &MeanElements,
    drag: &DragConfig,
    tau_s: f64,
) -> Result<(QuasiNonsingularROE, MeanElements), PropagationError> {
    let (j2_roe, chief) = propagate_roe_j2(roe, chief_mean, tau_s)?;
    let displacement = drag_displacement(&compute_j2_params(chief_mean)?, chief_mean, drag, tau_s);
    let with_drag = j2_roe.to_vector() + displacement.to_vector();
    Ok((QuasiNonsingularROE::from_vector(&with_drag), chief))
}

/// ROE that differential drag builds up in `tau_s`, starting from none.
///
/// # Invariants
/// - `j2p` must correspond to `chief_mean` (caller responsibility)
/// - `tau_s` must be finite
#[must_use]
pub fn drag_displacement(
    j2p: &J2Params,
    chief_mean: &MeanElements,
    drag: &DragConfig,
    tau_s: f64,
) -> QuasiNonsingularROE {
    let integrals = integrate_rates(drag, chief_mean.mean_anomaly_rad, j2p.m_dot_rad_s, tau_s);
    let primed = integrals.first + primed_plant(j2p, chief_mean.e) * integrals.second;
    let aop_f_rad = chief_mean.aop_rad + j2p.aop_dot_rad_s * tau_s;
    QuasiNonsingularROE::from_vector(&rotate_eccentricity(&primed, aop_f_rad))
}

/// First and second time integral of the rates.
struct RateIntegrals {
    first: Vector6<f64>,
    second: Vector6<f64>,
}

/// Integrate the rates from mean anomaly `m0_rad`, advancing at `m_dot_rad_s`.
///
/// # Invariants
/// - `m_dot_rad_s > 0`
fn integrate_rates(
    drag: &DragConfig,
    m0_rad: f64,
    m_dot_rad_s: f64,
    tau_s: f64,
) -> RateIntegrals {
    let mean = drag.mean.to_vector();
    let mut integrals = RateIntegrals { first: mean * tau_s, second: mean * (0.5 * tau_s * tau_s) };
    let mut k = 0.0;
    for harmonic in &drag.harmonics {
        k += 1.0;
        let w = k * m_dot_rad_s;
        let (sin_0, cos_0) = (k * m0_rad).sin_cos();
        let (sin_f, cos_f) = (k * m0_rad + w * tau_s).sin_cos();
        let (c, s) = (harmonic.cos.to_vector(), harmonic.sin.to_vector());

        // Integral of cos(k M) and sin(k M), and the integral of those.
        let cos_1 = (sin_f - sin_0) / w;
        let sin_1 = (cos_0 - cos_f) / w;
        let cos_2 = (sin_1 - sin_0 * tau_s) / w;
        let sin_2 = (cos_0 * tau_s - cos_1) / w;
        integrals.first += c * cos_1 + s * sin_1;
        integrals.second += c * cos_2 + s * sin_2;
    }
    integrals
}

/// Plant of the primed ROE under Keplerian motion and J2, `d(roe')/dt = A roe'`.
///
/// Koenig Eq. A6 is `J(aop_f)^-1 (I + A tau) J(aop_i)` with `J` the rotation into
/// the perigee frame. Only `da`, `dex'` and `dix` drive anything, and nothing
/// drives those, so `A A = 0`.
fn primed_plant(j2p: &J2Params, e: f64) -> Matrix6 {
    let kappa = j2p.kappa;
    let (big_e, big_f, big_g) = (j2p.big_e, j2p.big_f, j2p.big_g);
    let (big_p, big_q) = (j2p.big_p, j2p.big_q);
    let (big_s, big_t) = (j2p.big_s, j2p.big_t);

    let mut plant = Matrix6::zeros();
    // dlambda
    plant[(1, 0)] = -(1.5 * j2p.n_rad_s + 3.5 * kappa * big_e * big_p);
    plant[(1, 2)] = kappa * e * big_f * big_g * big_p;
    plant[(1, 4)] = -kappa * big_f * big_s;
    // dey'
    plant[(3, 0)] = -3.5 * kappa * e * big_q;
    plant[(3, 2)] = 4.0 * kappa * e * e * big_g * big_q;
    plant[(3, 4)] = -5.0 * kappa * e * big_s;
    // diy
    plant[(5, 0)] = 3.5 * kappa * big_s;
    plant[(5, 2)] = -4.0 * kappa * e * big_g * big_s;
    plant[(5, 4)] = 2.0 * kappa * big_t;
    plant
}

/// Turn the eccentricity components of a ROE vector by `angle_rad`. The argument
/// of perigee takes primed ROE to unprimed ones, and its negative takes them back.
fn rotate_eccentricity(roe: &Vector6<f64>, angle_rad: f64) -> Vector6<f64> {
    let (sin, cos) = angle_rad.sin_cos();
    let mut rotated = *roe;
    rotated[2] = cos * roe[2] - sin * roe[3];
    rotated[3] = sin * roe[2] + cos * roe[3];
    rotated
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::propagation::secular::advance_mean;
    use crate::propagation::stm::compute_stm;
    use crate::test_helpers::{
        iss_like_elements, koenig_table2_case1, koenig_table2_case2, koenig_table2_case3,
        test_drag_config,
    };

    /// Agreement of two expressions for the same closed form, relative to the
    /// largest component. Only rounding is left.
    const CLOSED_FORM_RELATIVE_TOL: f64 = 1e-11;
    /// Agreement with a fourth-order integration of the same equations, relative
    /// to the largest component. Its own error with [`RK4_STEPS`] is about 1e-10.
    const INTEGRATION_RELATIVE_TOL: f64 = 1e-8;
    const RK4_STEPS: u32 = 4000;

    fn chiefs() -> [MeanElements; 4] {
        [iss_like_elements(), koenig_table2_case1(), koenig_table2_case2(), koenig_table2_case3()]
    }

    fn rates(values: [f64; 6]) -> RoeRates {
        RoeRates::from_vector(&Vector6::from_row_slice(&values))
    }

    /// Constant rates only, one axis at a time.
    fn unit_rate(axis: usize) -> DragConfig {
        let mut values = [0.0; 6];
        values[axis] = 1.0;
        DragConfig { mean: rates(values), harmonics: Vec::new() }
    }

    fn assert_close(actual: &Vector6<f64>, expected: &Vector6<f64>, relative_tol: f64, what: &str) {
        let error = (actual - expected).amax() / expected.amax();
        assert!(error < relative_tol, "{what}: {actual} vs {expected}, relative error {error:e}");
    }

    fn displacement(chief: &MeanElements, drag: &DragConfig, tau_s: f64) -> Vector6<f64> {
        drag_displacement(&compute_j2_params(chief).unwrap(), chief, drag, tau_s).to_vector()
    }

    /// Without harmonics the displacement is the drag block of the 9x9 STM that
    /// Koenig prints in Eq. D2, here transcribed column by column.
    #[test]
    #[allow(clippy::similar_names)]
    fn constant_rates_reproduce_koenig_eq_d2() {
        for chief in chiefs() {
            let p = compute_j2_params(&chief).unwrap();
            let (n, k, e) = (p.n_rad_s, p.kappa, chief.e);
            let tau = 5.0 * chief.period().unwrap();
            let tau2 = tau * tau;
            let omega_f = chief.aop_rad + p.aop_dot_rad_s * tau;
            let (ex_f, ey_f) = (e * omega_f.cos(), e * omega_f.sin());

            let da = Vector6::new(
                tau,
                -(0.75 * n + 1.75 * k * p.big_e * p.big_p) * tau2,
                1.75 * k * ey_f * p.big_q * tau2,
                -1.75 * k * ex_f * p.big_q * tau2,
                0.0,
                1.75 * k * p.big_s * tau2,
            );
            let dex = Vector6::new(
                0.0,
                0.5 * k * e * p.big_f * p.big_g * p.big_p * tau2,
                omega_f.cos() * tau - 2.0 * k * e * ey_f * p.big_g * p.big_q * tau2,
                omega_f.sin() * tau + 2.0 * k * e * ex_f * p.big_g * p.big_q * tau2,
                0.0,
                -2.0 * k * e * p.big_g * p.big_s * tau2,
            );
            let dey = Vector6::new(0.0, 0.0, -omega_f.sin() * tau, omega_f.cos() * tau, 0.0, 0.0);

            for (axis, expected) in [(0, da), (2, dex), (3, dey)] {
                let actual = displacement(&chief, &unit_rate(axis), tau);
                assert_close(&actual, &expected, CLOSED_FORM_RELATIVE_TOL, "Eq. D2");
            }
        }
    }

    /// The plant is the one inside the J2 STM of Koenig Eq. A6.
    #[test]
    fn plant_reproduces_the_j2_stm() {
        for chief in chiefs() {
            let p = compute_j2_params(&chief).unwrap();
            let tau_s = 3.0 * chief.period().unwrap();
            let stm = compute_stm(&chief, tau_s).unwrap();
            let step = Matrix6::identity() + primed_plant(&p, chief.e) * tau_s;
            for axis in 0..6 {
                let start = Vector6::ith(axis, 1.0);
                let primed = step * rotate_eccentricity(&start, -chief.aop_rad);
                let end = rotate_eccentricity(&primed, chief.aop_rad + p.aop_dot_rad_s * tau_s);
                assert_close(&end, &(stm * start), CLOSED_FORM_RELATIVE_TOL, "Eq. A6");
            }
        }
    }

    /// The closed form solves `d(roe')/dt = A roe' + b'(M(t))`.
    #[test]
    fn displacement_solves_the_equations_of_motion() {
        let drag = test_drag_config();
        for chief in chiefs() {
            let p = compute_j2_params(&chief).unwrap();
            let plant = primed_plant(&p, chief.e);
            let rate = |t: f64, x: &Vector6<f64>| {
                let m = chief.mean_anomaly_rad + p.m_dot_rad_s * t;
                let mut k = 0.0;
                let b = drag.harmonics.iter().fold(drag.mean.to_vector(), |sum, h| {
                    k += 1.0;
                    sum + h.cos.to_vector() * (k * m).cos() + h.sin.to_vector() * (k * m).sin()
                });
                plant * x + b
            };
            let tau_s = 2.3 * chief.period().unwrap();
            let h = tau_s / f64::from(RK4_STEPS);
            let mut x = Vector6::zeros();
            for step in 0..RK4_STEPS {
                let t = f64::from(step) * h;
                let k1 = rate(t, &x);
                let k2 = rate(t + 0.5 * h, &(x + k1 * (0.5 * h)));
                let k3 = rate(t + 0.5 * h, &(x + k2 * (0.5 * h)));
                let k4 = rate(t + h, &(x + k3 * h));
                x += (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (h / 6.0);
            }
            let expected = rotate_eccentricity(&x, chief.aop_rad + p.aop_dot_rad_s * tau_s);
            let actual = displacement(&chief, &drag, tau_s);
            assert_close(&actual, &expected, INTEGRATION_RELATIVE_TOL, "integration");
        }
    }

    /// Flying on from an intermediate point is the same as flying through, so a
    /// mission may be cut into legs anywhere. Also holds backward in time.
    #[test]
    fn two_arcs_compose_into_one() {
        let drag = test_drag_config();
        for chief in chiefs() {
            let p = compute_j2_params(&chief).unwrap();
            for (first_s, second_s) in [(2000.0, 7000.0), (9000.0, -9000.0)] {
                let middle = advance_mean(&chief, &p, first_s);
                let carried = compute_stm(&middle, second_s).unwrap()
                    * displacement(&chief, &drag, first_s);
                let composed = carried + displacement(&middle, &drag, second_s);
                let direct = displacement(&chief, &drag, first_s + second_s);
                let error = (composed - direct).amax() / carried.amax();
                assert!(error < CLOSED_FORM_RELATIVE_TOL, "e = {}: {error:e}", chief.e);
            }
        }
    }

    #[test]
    fn no_drag_leaves_the_j2_motion() {
        let chief = iss_like_elements();
        let roe = QuasiNonsingularROE { da: 1e-4, dex: 2e-4, diy: 3e-4, ..Default::default() };
        let j2 = propagate_roe_j2(&roe, &chief, 3600.0).unwrap().0.to_vector();
        let drag = propagate_roe_j2_drag(&roe, &chief, &DragConfig::zero(), 3600.0)
            .unwrap()
            .0
            .to_vector();
        assert_close(&drag, &j2, f64::EPSILON, "zero drag");
    }

    #[test]
    fn drag_config_survives_json() {
        let config = test_drag_config();
        let json = serde_json::to_string(&config).unwrap();
        assert_eq!(serde_json::from_str::<DragConfig>(&json).unwrap(), config);
    }
}
