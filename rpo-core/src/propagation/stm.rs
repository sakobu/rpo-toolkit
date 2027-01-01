//! J2-perturbed quasi-nonsingular state transition matrix (Koenig Eq. A6).
//!
//! Implements the closed-form STM for small deviations of the relative orbital
//! elements under J2-perturbed motion, directly from the Koenig et al. (JGCD 2017)
//! Appendix A formulas.

use crate::propagation::j2_params::{compute_j2_params, J2Params};
use crate::propagation::propagator::PropagationError;
use crate::types::{MeanElements, Matrix6};

/// Compute the closed-form J2-perturbed QNS STM (Koenig Eq. A6).
///
/// Directly implements the state transition matrix `Φ_J2^qns` from the paper's
/// Appendix A, using substitutions from Eqs. A1-A2 and auxiliaries from Eqs. 14-16.
///
/// # Arguments
/// * `chief_mean` - Chief mean elements at epoch
/// * `tau_s` - Propagation time (seconds)
///
/// # Invariants
/// - `chief_mean.a_km > 0`
/// - `0 <= chief_mean.e < 1`
/// - `tau_s` must be finite
///
/// # Singularities and regime boundaries
/// - **No classical singularities:** The QNS formulation (Koenig Eq. A6) avoids
///   the e = 0 and i = 0 singularities present in classical orbital elements.
///   The STM is well-defined for all valid inputs (0 ≤ e < 1, any i).
/// - **Near-parabolic (e → 1):** STM entries involving κ and G grow rapidly
///   (see [`compute_j2_params`] regime boundary notes). The STM remains
///   algebraically valid but downstream linearization error increases.
/// - **Near-equatorial (i → 0 or π):** S = sin(2i) → 0 decouples the
///   inclination vector from other ROE components. The STM becomes
///   block-diagonal between in-plane {δa, δλ, δex, δey} and
///   out-of-plane {δix, δiy}.
/// - **Large τ:** Secular terms in the STM grow linearly with τ. For
///   propagation over many orbits, accumulated linearization error may
///   exceed the tolerance of the application. Accuracy is best validated
///   against full nonlinear propagation for multi-orbit arcs.
///
/// # Errors
/// Returns `PropagationError` if eccentricity or SMA are out of range.
pub fn compute_stm(chief_mean: &MeanElements, tau_s: f64) -> Result<Matrix6, PropagationError> {
    let j2p = compute_j2_params(chief_mean)?;
    Ok(compute_stm_with_params(&j2p, chief_mean, tau_s))
}

/// Compute the J2-perturbed QNS STM using pre-computed [`J2Params`] (Koenig Eq. A6).
///
/// Use this variant when you already have [`J2Params`] to avoid recomputing them.
///
/// # Arguments
/// * `j2p` - Pre-computed J2 perturbation parameters
/// * `chief_mean` - Chief mean elements at epoch
/// * `tau_s` - Propagation time (seconds)
///
/// # Invariants
/// - `j2p` must correspond to `chief_mean` (caller responsibility)
/// - `tau_s` must be finite
///
/// # Singularities and regime boundaries
/// See [`compute_stm`] — identical regime behavior. This variant skips
/// input validation, so the caller must ensure `chief_mean` is within the
/// valid regime (0 ≤ e < 1, a > 0).
#[must_use]
#[allow(clippy::similar_names)]
pub fn compute_stm_with_params(j2p: &J2Params, chief_mean: &MeanElements, tau_s: f64) -> Matrix6 {
    let n = j2p.n_rad_s;
    let kappa = j2p.kappa;
    let e = chief_mean.e;
    let big_e = j2p.big_e;
    let big_f = j2p.big_f; // F = 4 + 3η
    let big_g = j2p.big_g; // G = 1/η²
    let big_p = j2p.big_p; // P = 3cos²i - 1
    let big_q = j2p.big_q; // Q = 5cos²i - 1
    let big_s = j2p.big_s; // S = sin(2i)
    let big_t = j2p.big_t; // T = sin²(i)

    // Eq. A1: secular angle rates and propagated angles
    let omega_dot = j2p.aop_dot_rad_s; // ω̇ = κQ
    let omega_i = chief_mean.aop_rad;
    let omega_f = omega_i + omega_dot * tau_s;
    let d_omega = omega_dot * tau_s; // ω̇τ

    // Eq. A2: eccentricity vector components at initial and final times
    let ex_i = j2p.ex;
    let ey_i = j2p.ey;
    let ex_f = e * omega_f.cos();
    let ey_f = e * omega_f.sin();

    // Build the STM (Eq. A6)
    let mut phi = Matrix6::zeros();

    // Row 0: δa is constant
    phi[(0, 0)] = 1.0;

    // Row 1: δλ (relative mean longitude)
    phi[(1, 0)] = -(1.5 * n + 3.5 * kappa * big_e * big_p) * tau_s;
    phi[(1, 1)] = 1.0;
    phi[(1, 2)] = kappa * ex_i * big_f * big_g * big_p * tau_s;
    phi[(1, 3)] = kappa * ey_i * big_f * big_g * big_p * tau_s;
    phi[(1, 4)] = -kappa * big_f * big_s * tau_s;
    phi[(1, 5)] = 0.0;

    // Row 2: δex (relative eccentricity vector x)
    phi[(2, 0)] = 3.5 * kappa * ey_f * big_q * tau_s;
    phi[(2, 1)] = 0.0;
    phi[(2, 2)] = d_omega.cos() - 4.0 * kappa * ex_i * ey_f * big_g * big_q * tau_s;
    phi[(2, 3)] = -d_omega.sin() - 4.0 * kappa * ey_i * ey_f * big_g * big_q * tau_s;
    phi[(2, 4)] = 5.0 * kappa * ey_f * big_s * tau_s;
    phi[(2, 5)] = 0.0;

    // Row 3: δey (relative eccentricity vector y)
    phi[(3, 0)] = -3.5 * kappa * ex_f * big_q * tau_s;
    phi[(3, 1)] = 0.0;
    phi[(3, 2)] = d_omega.sin() + 4.0 * kappa * ex_i * ex_f * big_g * big_q * tau_s;
    phi[(3, 3)] = d_omega.cos() + 4.0 * kappa * ey_i * ex_f * big_g * big_q * tau_s;
    phi[(3, 4)] = -5.0 * kappa * ex_f * big_s * tau_s;
    phi[(3, 5)] = 0.0;

    // Row 4: δix is constant
    phi[(4, 4)] = 1.0;

    // Row 5: δiy (relative inclination vector y)
    phi[(5, 0)] = 3.5 * kappa * big_s * tau_s;
    phi[(5, 1)] = 0.0;
    phi[(5, 2)] = -4.0 * kappa * ex_i * big_g * big_s * tau_s;
    phi[(5, 3)] = -4.0 * kappa * ey_i * big_g * big_s * tau_s;
    phi[(5, 4)] = 2.0 * kappa * big_t * tau_s;
    phi[(5, 5)] = 1.0;

    phi
}

#[cfg(test)]
mod tests {
    // Tests intentionally mirror Koenig paper symbols (eccentricity vector
    // components at initial/final epochs, e.g. `ex_f`/`ey_f`) for equation
    // traceability; renaming to satisfy `similar_names` would break the
    // paper-to-code mapping required by Codebase Published-method fidelity
    // and Traceability rules.
    #![allow(clippy::similar_names)]

    use super::*;
    use crate::elements::{compute_roe, deputy_from_roe};
    use crate::propagation::secular::advance_mean;
    use crate::types::QuasiNonsingularROE;
    use crate::test_helpers::{
        iss_like_elements, koenig_table2_case1, koenig_table2_case2, koenig_table2_case3,
    };


    /// STM at tau=0 should be near identity. 1e-10 is conservative given
    /// J2 auxiliary computations operate on O(1e3) quantities with machine-
    /// epsilon precision (~1e-16 × 1e3 = 1e-13).
    const STM_IDENTITY_TOL: f64 = 1e-10;

    /// Machine-precision tolerance for STM entries that are structurally
    /// exact (0 or 1), e.g. row 0 and row 4 of the J2 STM.
    const STM_EXACT_ENTRY_TOL: f64 = 1e-14;

    /// Tolerance for STM coefficients computed from Koenig Eq. A6 against
    /// hand-computed values. Limited by trig function composition and
    /// J2 auxiliary precision. Entries like phi[1,0], phi[5,0], phi[2,3], etc.
    const STM_COEFFICIENT_TOL: f64 = 1e-6;

    /// Tolerance for STM entries that should be near-zero because a
    /// multiplicative factor (e.g. `ey_i` ≈ 0 at aop=180°) kills the term.
    const STM_NEAR_ZERO_TOL: f64 = 1e-12;

    /// Tolerance for comparing an STM entry to its leading-order cosine
    /// approximation. The omitted secular term contributes O(1e-4) residual.
    const STM_COS_APPROX_TOL: f64 = 1e-4;

    /// Minimum STM entry magnitude to confirm a "substantial" contribution
    /// (i.e. the entry is not spuriously near-zero due to geometry).
    const SUBSTANTIAL_ENTRY_FLOOR: f64 = 1e-3;

    /// Step of the ROE central differences (dimensionless). Truncation is of
    /// order `1e-10` relative, rounding of order `1e-16 / 1e-5`.
    const ROE_STEP: f64 = 1e-5;
    /// Agreement with central differences, relative to the largest entry of the
    /// row. The step leaves about 1e-9.
    const STM_DERIVATIVE_TOL: f64 = 1e-6;

    /// Every entry of Eq. A6 is the derivative of the final ROE with respect to
    /// the initial ROE when chief and deputy both advance at the secular rates of
    /// Eq. 13. Independent of the printed matrix, so it catches a wrong factor.
    #[test]
    fn stm_is_the_derivative_of_the_secular_motion() {
        let advance = |mean: &MeanElements, tau_s: f64| {
            advance_mean(mean, &compute_j2_params(mean).unwrap(), tau_s)
        };
        for chief in [
            iss_like_elements(),
            koenig_table2_case1(),
            koenig_table2_case2(),
            koenig_table2_case3(),
        ] {
            let tau_s = 10.0 * chief.period().unwrap();
            let stm = compute_stm(&chief, tau_s).unwrap();
            let chief_final = advance(&chief, tau_s);
            for column in 0..6 {
                let final_roe = |step: f64| {
                    let mut roe = nalgebra::Vector6::zeros();
                    roe[column] = step;
                    let deputy =
                        deputy_from_roe(&chief, &QuasiNonsingularROE::from_vector(&roe))
                            .unwrap();
                    compute_roe(&chief_final, &advance(&deputy, tau_s)).unwrap().to_vector()
                };
                let derivative = (final_roe(ROE_STEP) - final_roe(-ROE_STEP)) / (2.0 * ROE_STEP);
                for row in 0..6 {
                    let error = (stm[(row, column)] - derivative[row]).abs();
                    let scale = stm.row(row).amax();
                    assert!(
                        error < STM_DERIVATIVE_TOL * scale,
                        "e = {}, entry ({row}, {column}): {} vs {}",
                        chief.e, stm[(row, column)], derivative[row]
                    );
                }
            }
        }
    }

    #[test]
    fn zero_tau_gives_near_identity() {
        let chief = iss_like_elements();
        let stm = compute_stm(&chief, 0.0).unwrap();
        let identity = Matrix6::identity();

        let diff = (stm - identity).norm();
        assert!(
            diff < STM_IDENTITY_TOL,
            "STM at tau=0 should be near identity, diff={diff}"
        );
    }

    // --- Paper-traced regression tests (Koenig Eq. A6) ---

    /// Koenig Eq. A6: STM structure for Table 2 Case 1 (i=30°, e=0.005), tau = 1 period.
    /// Validates row 0/row 4 identity structure and key matrix entries against
    /// hand-computed values from Eq. A6 using precomputed `J2Params`.
    #[test]
    fn koenig_eqa6_stm_elements_case1() {
        let chief = koenig_table2_case1();
        let period = chief.period().unwrap();
        let j2p = compute_j2_params(&chief).unwrap();
        let stm = compute_stm(&chief, period).unwrap();

        // Row 0: δa is conserved → phi[0,0]=1, all others = 0
        assert!((stm[(0, 0)] - 1.0).abs() < STM_EXACT_ENTRY_TOL, "phi[0,0] should be 1.0");
        for c in 1..6 {
            assert!(stm[(0, c)].abs() < STM_EXACT_ENTRY_TOL, "phi[0,{c}] should be 0, got {}", stm[(0, c)]);
        }

        // Row 4: δix is conserved → phi[4,4]=1, all others = 0
        assert!((stm[(4, 4)] - 1.0).abs() < STM_EXACT_ENTRY_TOL, "phi[4,4] should be 1.0");
        for c in 0..6 {
            if c != 4 {
                assert!(stm[(4, c)].abs() < STM_EXACT_ENTRY_TOL, "phi[4,{c}] should be 0, got {}", stm[(4, c)]);
            }
        }

        // phi[1,0] = -(1.5·n + 3.5·κ·E·P)·τ
        let expected_10 = -(1.5 * j2p.n_rad_s + 3.5 * j2p.kappa * j2p.big_e * j2p.big_p) * period;
        assert!(
            (stm[(1, 0)] - expected_10).abs() < STM_COEFFICIENT_TOL,
            "phi[1,0]: got {}, expected {expected_10}", stm[(1, 0)]
        );

        // phi[5,0] = 3.5·κ·S·τ
        let expected_50 = 3.5 * j2p.kappa * j2p.big_s * period;
        assert!(
            (stm[(5, 0)] - expected_50).abs() < STM_COEFFICIENT_TOL,
            "phi[5,0]: got {}, expected {expected_50}", stm[(5, 0)]
        );

        // phi[2,2] ≈ cos(ω̇·τ) at leading order (ey_i ≈ 0 so secular term vanishes)
        let d_omega = j2p.aop_dot_rad_s * period;
        assert!(
            (stm[(2, 2)] - d_omega.cos()).abs() < STM_COS_APPROX_TOL,
            "phi[2,2]: got {}, expected ~cos(dω)={}", stm[(2, 2)], d_omega.cos()
        );

        // phi[1,3] ≈ 0 because ey_i ≈ 0 at aop=180°
        assert!(
            stm[(1, 3)].abs() < STM_NEAR_ZERO_TOL,
            "phi[1,3] should be ~0 (ey_i≈0), got {}", stm[(1, 3)]
        );

        // --- Velocity block entries (Eq. A6 rows 2-3, 5) ---

        // phi[2,3] = -sin(ω̇τ) - 4κ·ey_i·ey_f·G·Q·τ
        // Since ey_i ≈ 0 (aop=180°), the secular term vanishes: phi[2,3] ≈ -sin(dω)
        let omega_dot = j2p.aop_dot_rad_s;
        let omega_f = chief.aop_rad + omega_dot * period;
        let ey_f = chief.e * omega_f.sin();
        let ex_f = chief.e * omega_f.cos();

        let expected_23 = -d_omega.sin()
            - 4.0 * j2p.kappa * j2p.ey * ey_f * j2p.big_g * j2p.big_q * period;
        assert!(
            (stm[(2, 3)] - expected_23).abs() < STM_COEFFICIENT_TOL,
            "phi[2,3]: got {}, expected {expected_23}", stm[(2, 3)]
        );

        // phi[3,2] = sin(ω̇τ) + 4κ·ex_i·ex_f·G·Q·τ
        let expected_32 = d_omega.sin()
            + 4.0 * j2p.kappa * j2p.ex * ex_f * j2p.big_g * j2p.big_q * period;
        assert!(
            (stm[(3, 2)] - expected_32).abs() < STM_COEFFICIENT_TOL,
            "phi[3,2]: got {}, expected {expected_32}", stm[(3, 2)]
        );

        // phi[3,3] = cos(ω̇τ) + 4κ·ey_i·ex_f·G·Q·τ
        let expected_33 = d_omega.cos()
            + 4.0 * j2p.kappa * j2p.ey * ex_f * j2p.big_g * j2p.big_q * period;
        assert!(
            (stm[(3, 3)] - expected_33).abs() < STM_COEFFICIENT_TOL,
            "phi[3,3]: got {}, expected {expected_33}", stm[(3, 3)]
        );

        // phi[5,5] = 1.0 (δiy diagonal, identity)
        assert!(
            (stm[(5, 5)] - 1.0).abs() < STM_EXACT_ENTRY_TOL,
            "phi[5,5] should be 1.0, got {}", stm[(5, 5)]
        );

        // phi[5,2] = -4κ·ex_i·G·S·τ
        let expected_52 = -4.0 * j2p.kappa * j2p.ex * j2p.big_g * j2p.big_s * period;
        assert!(
            (stm[(5, 2)] - expected_52).abs() < STM_COEFFICIENT_TOL,
            "phi[5,2]: got {}, expected {expected_52}", stm[(5, 2)]
        );

        // phi[5,3] = -4κ·ey_i·G·S·τ ≈ 0 (ey_i ≈ 0)
        let expected_53 = -4.0 * j2p.kappa * j2p.ey * j2p.big_g * j2p.big_s * period;
        assert!(
            (stm[(5, 3)] - expected_53).abs() < STM_NEAR_ZERO_TOL,
            "phi[5,3]: got {}, expected ~0 (ey_i≈0)", stm[(5, 3)]
        );
    }

    /// Koenig Eq. A6: STM for Table 2 Case 2 (e=0.2, aop=120°).
    /// Nonzero `ey_i` = 0.2·sin(120°) ≈ 0.1732 makes phi[1,3] substantial.
    #[test]
    fn koenig_eqa6_stm_elements_case2() {
        let chief = koenig_table2_case2();
        let period = chief.period().unwrap();
        let j2p = compute_j2_params(&chief).unwrap();
        let stm = compute_stm(&chief, period).unwrap();

        // Verify ey_i is substantial (nonzero aop)
        assert!(
            j2p.ey.abs() > 0.17,
            "ey_i should be ~0.1732, got {}", j2p.ey
        );

        // phi[1,3] = κ·ey_i·F·G·P·τ should be nonzero
        let expected_13 = j2p.kappa * j2p.ey * j2p.big_f * j2p.big_g * j2p.big_p * period;
        assert!(
            (stm[(1, 3)] - expected_13).abs() < STM_COEFFICIENT_TOL,
            "phi[1,3]: got {}, expected {expected_13}", stm[(1, 3)]
        );

        // phi[1,2] = κ·ex_i·F·G·P·τ should also be nonzero (ex_i = -0.1)
        let expected_12 = j2p.kappa * j2p.ex * j2p.big_f * j2p.big_g * j2p.big_p * period;
        assert!(
            (stm[(1, 2)] - expected_12).abs() < STM_COEFFICIENT_TOL,
            "phi[1,2]: got {}, expected {expected_12}", stm[(1, 2)]
        );

        // Both ex and ey columns contribute substantially
        assert!(
            stm[(1, 2)].abs() > SUBSTANTIAL_ENTRY_FLOOR,
            "phi[1,2] should be substantial, got {}", stm[(1, 2)]
        );
        assert!(
            stm[(1, 3)].abs() > SUBSTANTIAL_ENTRY_FLOOR,
            "phi[1,3] should be substantial, got {}", stm[(1, 3)]
        );
    }
}
