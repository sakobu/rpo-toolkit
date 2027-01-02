//! Covariance propagation kernel functions.
//!
//! Core algorithms for STM-based covariance propagation (P₁ = Φ P₀ Φᵀ),
//! RIC↔ROE covariance conversion, maneuver covariance updates, and
//! Mahalanobis distance computation.

use nalgebra::{Matrix3, SMatrix, Vector3};

use crate::constants::DV_NORM_ZERO_THRESHOLD_KM_S;
use crate::elements::gve::maneuver_jacobian;
use crate::elements::roe_to_ric::roe_to_ric_jacobian;
use crate::propagation::stm::compute_stm;
use crate::types::{Matrix6, MeanElements, QuasiNonsingularROE};

use super::types::{ManeuverUncertainty, NavigationAccuracy};
use super::CovarianceError;

/// Convert diagonal RIC navigation accuracy to ROE-space covariance.
///
/// Constructs a diagonal 6×6 RIC covariance from per-axis sigmas,
/// then maps to ROE space: `P_roe` = T⁻¹ × `P_ric` × (T⁻¹)ᵀ.
///
/// T is the derivative of the exact ROE to RIC map at the nominal state
/// ([`roe_to_ric_jacobian`]).
///
/// # Invariants
/// - `chief.a_km > 0` and `0 <= chief.e < 1`
/// - Navigation sigma values must be positive (zero sigma produces singular covariance)
///
/// # Arguments
/// * `nav` - Navigation accuracy in RIC frame (1-sigma per axis)
/// * `roe` - Nominal ROE of the deputy, where T is evaluated
/// * `chief` - Chief mean elements at the same instant
///
/// # Errors
/// Returns `CovarianceError::SingularTMatrix` if T is not invertible.
/// Returns `CovarianceError::InvalidChiefElements` if chief elements are invalid.
pub fn ric_accuracy_to_roe_covariance(
    nav: &NavigationAccuracy,
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
) -> Result<Matrix6, CovarianceError> {
    // Build diagonal 6×6 P_ric from sigma² values
    let sigmas = [
        nav.position_sigma_ric_km[0],
        nav.position_sigma_ric_km[1],
        nav.position_sigma_ric_km[2],
        nav.velocity_sigma_ric_km_s[0],
        nav.velocity_sigma_ric_km_s[1],
        nav.velocity_sigma_ric_km_s[2],
    ];
    let p_ric = Matrix6::from_diagonal(&nalgebra::SVector::<f64, 6>::from_fn(|i, _| {
        sigmas[i] * sigmas[i]
    }));

    // T matrix: ROE → RIC
    let t = roe_to_ric_jacobian(roe, chief)?;
    let t_inv = t.try_inverse().ok_or(CovarianceError::SingularTMatrix)?;

    // P_roe = T⁻¹ × P_ric × (T⁻¹)ᵀ
    let p_roe = t_inv * p_ric * t_inv.transpose();
    Ok(symmetrize6(&p_roe))
}

/// Propagate ROE covariance through the J2 STM.
///
/// Implements P(t) = Φ(t) × P(0) × Φ(t)ᵀ using the 6×6 J2 STM
/// from `compute_stm()` in `propagation/stm.rs`.
///
/// Holds with differential drag as well: the drag rates are deterministic, so
/// they move the nominal path and leave the covariance as it is.
///
/// # Invariants
/// - `chief_mean.a_km > 0` and `0 <= chief_mean.e < 1`
/// - `covariance_roe` should be symmetric positive semi-definite (PSD)
/// - `tau_s` must be finite
///
/// # Arguments
/// * `covariance_roe` - Initial 6×6 ROE covariance (symmetric PSD)
/// * `chief_mean` - Chief mean elements at initial epoch
/// * `tau_s` - Propagation time (seconds)
///
/// # Errors
/// Returns `CovarianceError::StmFailure` if STM computation fails.
pub fn propagate_covariance(
    covariance_roe: &Matrix6,
    chief_mean: &MeanElements,
    tau_s: f64,
) -> Result<Matrix6, CovarianceError> {
    let phi = compute_stm(chief_mean, tau_s)?;
    let p1 = phi * covariance_roe * phi.transpose();
    Ok(symmetrize6(&p1))
}

/// Map ROE covariance to the 6×6 covariance of RIC position and velocity
/// (km, km/s).
///
/// `P_ric` = T × `P_roe` × Tᵀ with T from [`roe_to_ric_jacobian`] at the nominal
/// state. The velocity is the time derivative of the RIC position, as seen in
/// the rotating frame.
///
/// # Invariants
/// - `chief.a_km > 0` and `0 <= chief.e < 1`
/// - `covariance_roe` should be symmetric PSD
///
/// # Errors
/// Returns `CovarianceError::InvalidChiefElements` if the Jacobian cannot be computed.
pub(crate) fn roe_covariance_to_ric(
    covariance_roe: &Matrix6,
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
) -> Result<Matrix6, CovarianceError> {
    let jacobian = roe_to_ric_jacobian(roe, chief)?;
    Ok(symmetrize6(&(jacobian * covariance_roe * jacobian.transpose())))
}

/// Project ROE covariance to 3×3 RIC position covariance (km²).
///
/// The position block of `T × P_roe × Tᵀ`, with T the derivative of the exact
/// ROE to RIC map ([`roe_to_ric_jacobian`]) at the nominal state.
///
/// # Invariants
/// - `chief.a_km > 0` and `0 <= chief.e < 1`
/// - `covariance_roe` should be symmetric PSD
///
/// # Arguments
/// * `covariance_roe` - 6×6 ROE covariance
/// * `roe` - Nominal ROE of the deputy
/// * `chief` - Chief mean elements at the same instant
///
/// # Errors
/// Returns `CovarianceError::InvalidChiefElements` if the Jacobian cannot be computed.
pub fn roe_covariance_to_ric_position(
    covariance_roe: &Matrix6,
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
) -> Result<SMatrix<f64, 3, 3>, CovarianceError> {
    Ok(roe_covariance_to_ric(covariance_roe, roe, chief)?.fixed_view::<3, 3>(0, 0).into_owned())
}

/// Update covariance at a maneuver: add execution error covariance.
///
/// At each burn, the covariance receives an additive contribution from
/// maneuver execution uncertainty:
///
///   `P_post` = `P_pre` + B × `Q_dv` × Bᵀ
///
/// where B is the 6×3 derivative of the post-burn ROE with respect to the RIC
/// Δv ([`maneuver_jacobian`]) and `Q_dv` is the 3×3
/// Δv execution covariance in RIC frame.
///
/// `Q_dv` is constructed from the maneuver uncertainty model:
/// - Magnitude error: proportional to |Δv|, applied along the Δv direction
/// - Pointing error: cross-axis uncertainty perpendicular to Δv direction
///
/// # Invariants
/// - `chief.a_km > 0` and `0 <= chief.e < 1`
/// - `uncertainty.magnitude_sigma >= 0` and `uncertainty.pointing_sigma_rad >= 0`
/// - `covariance_roe` should be symmetric PSD
///
/// # Arguments
/// * `covariance_roe` - Pre-maneuver 6×6 ROE covariance
/// * `uncertainty` - Maneuver execution uncertainty model
/// * `nominal_dv_ric_km_s` - Nominal Δv vector in RIC frame
/// * `roe` - Nominal ROE before the burn
/// * `chief` - Chief mean elements at the burn
///
/// # Errors
/// Returns `CovarianceError::InvalidChiefElements` if B matrix computation fails.
pub fn update_covariance_at_maneuver(
    covariance_roe: &Matrix6,
    uncertainty: &ManeuverUncertainty,
    nominal_dv_ric_km_s: &Vector3<f64>,
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
) -> Result<Matrix6, CovarianceError> {
    let dv_norm = nominal_dv_ric_km_s.norm();
    if dv_norm < DV_NORM_ZERO_THRESHOLD_KM_S {
        return Ok(*covariance_roe);
    }

    // Unit direction of nominal Δv
    let d = nominal_dv_ric_km_s / dv_norm;

    // Direction-dependent 3×3 Δv execution covariance
    let sigma_mag = uncertainty.magnitude_sigma * dv_norm;
    let sigma_point = uncertainty.pointing_sigma_rad * dv_norm;
    let d_dt = d * d.transpose(); // outer product: d × dᵀ
    let q_dv =
        sigma_mag * sigma_mag * d_dt + sigma_point * sigma_point * (Matrix3::identity() - d_dt);

    // B matrix: Δv → ΔROE
    let b = maneuver_jacobian(roe, nominal_dv_ric_km_s, chief)?;

    // P_post = P_pre + B × Q_dv × Bᵀ
    let p_post = covariance_roe + b * q_dv * b.transpose();
    Ok(symmetrize6(&p_post))
}

/// Compute Mahalanobis distance between the nominal deputy RIC position
/// and the chief (origin).
///
/// d = sqrt(xᵀ × P⁻¹ × x) where x is the nominal RIC position and P
/// is the 3×3 RIC position covariance. This measures how many
/// "sigma-equivalents" separate the deputy from the chief, accounting
/// for the shape and orientation of the covariance ellipsoid.
///
/// If the covariance is not positive definite (an axis without spread, give or
/// take rounding), returns `f64::INFINITY`.
///
/// # Invariants
/// - `covariance_ric_pos` should be symmetric PSD (singular case handled gracefully)
///
/// # Arguments
/// * `ric_position_km` - Nominal deputy position in RIC frame (km)
/// * `covariance_ric_pos` - 3×3 RIC position covariance (km²)
#[must_use]
pub fn compute_mahalanobis_distance(
    ric_position_km: &Vector3<f64>,
    covariance_ric_pos: &SMatrix<f64, 3, 3>,
) -> f64 {
    // P = L Lᵀ gives d² = |L⁻¹ x|², which cannot turn negative by rounding.
    covariance_ric_pos
        .cholesky()
        .and_then(|cholesky| cholesky.l().solve_lower_triangular(ric_position_km))
        .map_or(f64::INFINITY, |whitened| whitened.norm())
}

/// Force symmetry on a 6×6 matrix: P = (P + Pᵀ) / 2.
pub(super) fn symmetrize6(m: &Matrix6) -> Matrix6 {
    (m + m.transpose()) * 0.5
}

// ── Tests ───────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constants::COVARIANCE_SYMMETRY_TOL;
    use crate::test_helpers::iss_like_elements;


    /// PSD eigenvalue floor: eigenvalues below this are numerical noise,
    /// not a true PSD violation. 1e-10 is ~100× above machine epsilon
    /// for the O(1e-8) covariance diagonal values in these tests.
    const PSD_EIGENVALUE_FLOOR: f64 = -1e-10;

    /// Relative error tolerance for roundtrip and scaling tests.
    /// T and T⁻¹ are ~O(1e3) for ISS-like elements, so two T-matrix
    /// multiplications introduce ~O(1e-12) relative error. 1e-10 is
    /// conservative with margin.
    const ROUNDTRIP_RELATIVE_TOL: f64 = 1e-10;

    /// Serde roundtrip tolerance: f64 → JSON → f64 should be lossless
    /// within printing precision. 1e-14 is conservative.
    const SERDE_ROUNDTRIP_TOL: f64 = 1e-14;

    /// Build a simple diagonal ROE covariance for testing.
    fn test_covariance() -> Matrix6 {
        Matrix6::from_diagonal(&nalgebra::SVector::<f64, 6>::new(
            1e-8, 1e-8, 1e-8, 1e-8, 1e-8, 1e-8,
        ))
    }

    /// Deputy 5 km ahead of the chief.
    fn nominal_roe() -> QuasiNonsingularROE {
        QuasiNonsingularROE { dlambda: 5.0 / iss_like_elements().a_km, ..Default::default() }
    }

    /// ISS orbital period in seconds (≈ 92.5 min).
    fn iss_period_s() -> f64 {
        let chief = iss_like_elements();
        let n = (crate::constants::MU_EARTH / chief.a_km.powi(3)).sqrt();
        crate::constants::TWO_PI / n
    }

    #[test]
    fn zero_covariance_stays_zero() {
        // Phi * 0 * Phi^T = 0 exactly in floating-point arithmetic
        let chief = iss_like_elements();
        let p0 = Matrix6::zeros();
        let p1 = propagate_covariance(&p0, &chief, 3600.0).unwrap();
        assert!(
            p1.norm() < COVARIANCE_SYMMETRY_TOL,
            "P(zero) should remain zero after propagation: norm={}",
            p1.norm()
        );
    }

    #[test]
    fn identity_covariance_at_zero_tau() {
        let chief = iss_like_elements();
        let p0 = test_covariance();
        let p1 = propagate_covariance(&p0, &chief, 0.0).unwrap();
        let diff = (p1 - p0).norm();
        assert!(
            diff < COVARIANCE_SYMMETRY_TOL,
            "P(τ=0) differs from P(0) by {diff}"
        );
    }

    #[test]
    fn covariance_stays_symmetric() {
        let chief = iss_like_elements();
        let p0 = test_covariance();
        let p1 = propagate_covariance(&p0, &chief, iss_period_s()).unwrap();
        let asym = (p1 - p1.transpose()).norm();
        assert!(
            asym < COVARIANCE_SYMMETRY_TOL,
            "Asymmetry after propagation: {asym}"
        );
    }

    #[test]
    fn covariance_stays_positive_semidefinite() {
        let chief = iss_like_elements();
        let p0 = test_covariance();
        let p1 = propagate_covariance(&p0, &chief, iss_period_s()).unwrap();
        let eig = p1.symmetric_eigenvalues();
        let min_eig = eig.min();
        assert!(
            min_eig > PSD_EIGENVALUE_FLOOR,
            "Negative eigenvalue after propagation: {min_eig}"
        );
    }

    #[test]
    fn covariance_grows_with_time() {
        let chief = iss_like_elements();
        let p0 = test_covariance();
        let p1 = propagate_covariance(&p0, &chief, iss_period_s()).unwrap();
        assert!(
            p1.trace() > p0.trace(),
            "Covariance should grow: trace(P1)={} ≤ trace(P0)={}",
            p1.trace(),
            p0.trace()
        );
    }

    #[test]
    fn ric_projection_diagonal_dominance() {
        let chief = iss_like_elements();
        let nav = NavigationAccuracy::default();
        let p_roe = ric_accuracy_to_roe_covariance(&nav, &nominal_roe(), &chief).unwrap();
        let p_ric_pos = roe_covariance_to_ric_position(&p_roe, &nominal_roe(), &chief).unwrap();

        // Diagonal elements should dominate off-diagonal elements
        for i in 0..3 {
            for j in 0..3 {
                if i != j {
                    assert!(
                        p_ric_pos[(i, i)].abs() > p_ric_pos[(i, j)].abs(),
                        "Diagonal not dominant: P[{i},{i}]={} vs P[{i},{j}]={}",
                        p_ric_pos[(i, i)],
                        p_ric_pos[(i, j)]
                    );
                }
            }
        }
    }

    #[test]
    fn roundtrip_ric_roe_ric() {
        let chief = iss_like_elements();
        let nav = NavigationAccuracy::default();

        // RIC → ROE
        let p_roe = ric_accuracy_to_roe_covariance(&nav, &nominal_roe(), &chief).unwrap();

        // ROE → propagate(τ=0) → ROE (should be identity operation)
        let p_roe_prop = propagate_covariance(&p_roe, &chief, 0.0).unwrap();

        // ROE → RIC position
        let p_ric_pos = roe_covariance_to_ric_position(&p_roe_prop, &nominal_roe(), &chief).unwrap();

        // Original RIC position variances (sigma²)
        let expected_var = nav.position_sigma_ric_km[0] * nav.position_sigma_ric_km[0];

        // Diagonal should recover original variances within tolerance
        for i in 0..3 {
            let rel_err = (p_ric_pos[(i, i)] - expected_var).abs() / expected_var;
            assert!(
                rel_err < ROUNDTRIP_RELATIVE_TOL,
                "RIC roundtrip axis {i}: got {}, expected {expected_var}, rel_err={rel_err}",
                p_ric_pos[(i, i)]
            );
        }
    }

    #[test]
    fn maneuver_update_increases_trace() {
        let chief = iss_like_elements();
        let p_pre = test_covariance();
        let uncertainty = ManeuverUncertainty::default();
        let dv = Vector3::new(1e-4, 2e-4, 0.0); // small maneuver

        let p_post =
            update_covariance_at_maneuver(&p_pre, &uncertainty, &dv, &nominal_roe(), &chief).unwrap();

        assert!(
            p_post.trace() > p_pre.trace(),
            "Maneuver should increase trace: post={} ≤ pre={}",
            p_post.trace(),
            p_pre.trace()
        );
    }

    #[test]
    fn mahalanobis_zero_at_origin() {
        // sqrt(0^T * P^-1 * 0) = 0 exactly in floating-point
        let p = SMatrix::<f64, 3, 3>::identity();
        let x = Vector3::zeros();
        let d = compute_mahalanobis_distance(&x, &p);
        assert!(
            d.abs() < COVARIANCE_SYMMETRY_TOL,
            "Mahalanobis at origin should be ~0: got {d}"
        );
    }

    #[test]
    fn mahalanobis_scales_with_sigma() {
        let pos = Vector3::new(1.0, 0.0, 0.0);

        // σ = 1
        let p1 = SMatrix::<f64, 3, 3>::identity();
        let d1 = compute_mahalanobis_distance(&pos, &p1);

        // σ = 2 → variance = 4
        let p2 = SMatrix::<f64, 3, 3>::identity() * 4.0;
        let d2 = compute_mahalanobis_distance(&pos, &p2);

        // 2× sigma → d/2
        let rel_err = (d2 - d1 / 2.0).abs() / d1;
        assert!(
            rel_err < ROUNDTRIP_RELATIVE_TOL,
            "Mahalanobis scaling: d1={d1}, d2={d2}, expected d2={}, rel_err={rel_err}",
            d1 / 2.0
        );
    }

    /// Rounding can leave a flat covariance with a slightly negative
    /// eigenvalue. That is no spread at all along it, not a NaN distance.
    #[test]
    fn mahalanobis_of_a_flat_covariance_is_infinite() {
        let position = Vector3::new(0.0, 0.0, 1.0);
        for flat in [0.0, -1.0e-18] {
            let p = Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, flat));
            let d = compute_mahalanobis_distance(&position, &p);
            assert!(d.is_infinite() && d > 0.0, "{d}");
        }
    }

    #[test]
    fn covariance_report_serde_roundtrip() {
        use crate::mission::covariance::propagate_mission_covariance;
        use crate::mission::waypoints::plan_waypoint_mission;
        use crate::test_helpers::test_epoch;
        use crate::mission::config::MissionConfig;
        use crate::mission::types::Waypoint;
        use crate::propagation::covariance::types::MissionCovarianceReport;
        use crate::propagation::propagator::PropagationModel;
        use crate::types::DepartureState;

        let chief = iss_like_elements();
        let propagator = PropagationModel::J2Stm;
        let config = MissionConfig::default();
        let tof = chief.period().unwrap() * 0.75;

        let departure = DepartureState {
            roe: QuasiNonsingularROE::default(),
            chief,
            epoch: test_epoch(),
        };

        let waypoints = vec![Waypoint {
            position_ric_km: Vector3::new(0.0, 5.0, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(tof),
            cola: None,
        }];

        let mission = plan_waypoint_mission(&departure, &waypoints, &config, &propagator)
            .expect("single waypoint mission should succeed");

        let nav = NavigationAccuracy::default();
        let p0 = ric_accuracy_to_roe_covariance(&nav, &nominal_roe(), &chief).unwrap();
        let report =
            propagate_mission_covariance(&mission, &p0, &nav, None, &propagator, None, 10).unwrap();

        let json = serde_json::to_string(&report).expect("serialize should work");
        let deserialized: MissionCovarianceReport =
            serde_json::from_str(&json).expect("deserialize should work");

        assert_eq!(report.legs.len(), deserialized.legs.len());
        assert!(
            (report.max_sigma3_position_km - deserialized.max_sigma3_position_km).abs()
                < SERDE_ROUNDTRIP_TOL,
            "max_sigma3 should survive roundtrip"
        );
        // NavigationAccuracy is f64-bearing — compare per-component bit patterns
        // (serde roundtrip must be bitwise lossless).
        let nav_a = report.navigation_accuracy;
        let nav_b = deserialized.navigation_accuracy;
        assert_eq!(
            nav_a.position_sigma_ric_km.x.to_bits(),
            nav_b.position_sigma_ric_km.x.to_bits()
        );
        assert_eq!(
            nav_a.position_sigma_ric_km.y.to_bits(),
            nav_b.position_sigma_ric_km.y.to_bits()
        );
        assert_eq!(
            nav_a.position_sigma_ric_km.z.to_bits(),
            nav_b.position_sigma_ric_km.z.to_bits()
        );
        assert_eq!(
            nav_a.velocity_sigma_ric_km_s.x.to_bits(),
            nav_b.velocity_sigma_ric_km_s.x.to_bits()
        );
        assert_eq!(
            nav_a.velocity_sigma_ric_km_s.y.to_bits(),
            nav_b.velocity_sigma_ric_km_s.y.to_bits()
        );
        assert_eq!(
            nav_a.velocity_sigma_ric_km_s.z.to_bits(),
            nav_b.velocity_sigma_ric_km_s.z.to_bits()
        );

        // Terminal fields should survive serde roundtrip
        let diff_pos = (report.terminal_position_ric_km - deserialized.terminal_position_ric_km).norm();
        assert!(
            diff_pos < SERDE_ROUNDTRIP_TOL,
            "terminal_position_ric_km should survive roundtrip: diff={diff_pos}"
        );
        let diff_sig = (report.terminal_sigma3_position_ric_km
            - deserialized.terminal_sigma3_position_ric_km)
            .norm();
        assert!(
            diff_sig < SERDE_ROUNDTRIP_TOL,
            "terminal_sigma3_position_ric_km should survive roundtrip: diff={diff_sig}"
        );
    }
}
