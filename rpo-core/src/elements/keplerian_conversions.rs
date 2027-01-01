//! Conversions between ECI state vectors and Keplerian orbital elements.
//!
//! Implements the standard Keplerian↔ECI transformations from Vallado,
//! "Fundamentals of Astrodynamics and Applications", 4th ed., Algorithms 9 and 10.
//! Edge-case handling for circular and equatorial orbits follows Vallado Sec. 2.6.

use hifitime::Epoch;
use nalgebra::{Matrix3, Vector3};

use crate::constants::{ECC_TOL, INC_TOL, MIN_POSITION_NORM_KM, MU_EARTH, TWO_PI};
use crate::elements::eci_ric_dcm::DcmError;
use crate::types::{KeplerError, KeplerianElements, StateVector};

/// Errors from ECI ↔ Keplerian conversions.
#[derive(Debug, Clone, thiserror::Error)]
pub enum ConversionError {
    /// Position vector is zero; cannot compute orbital elements.
    #[error("position vector is zero")]
    ZeroPositionVector,
    /// Orbit is unbound (specific energy >= 0); semi-major axis would be negative.
    #[error("unbound orbit — specific energy = {energy_km2_s2:.6e} km²/s² (must be negative)")]
    UnboundOrbit {
        /// Specific orbital energy (km²/s²).
        energy_km2_s2: f64,
    },
    /// Kepler's equation solution or element validation failure.
    #[error(transparent)]
    KeplerFailure(#[from] KeplerError),
    /// The iteration from a state to its mean elements did not settle.
    #[error("mean elements did not converge after {iterations} iterations (last step {position_change_km:e} km); the orbit passes too close to Earth's center")]
    MeanElementsNoConvergence {
        /// Number of iterations completed.
        iterations: usize,
        /// Change of the mean position in the last iteration (km).
        position_change_km: f64,
    },
    /// The chief orbit is equatorial, where the relative inclination vector
    /// cannot describe the deputy's orbital plane.
    #[error("chief orbit is equatorial (inclination = {i_rad:.3e} rad); relative orbital elements are undefined")]
    EquatorialChief {
        /// Chief mean inclination (rad).
        i_rad: f64,
    },
    /// The chief state does not define a RIC frame.
    #[error(transparent)]
    Frame(#[from] DcmError),
}

/// Convert an ECI state vector to Keplerian orbital elements.
///
/// Handles edge cases:
/// - Near-circular orbits (e < `ECC_TOL`): ω set to 0, true anomaly measured from ascending node
/// - Near-equatorial orbits (i < `INC_TOL`): Ω set to 0, ω measured from x-axis
///
/// # Arguments
/// * `sv` — ECI state vector (position in km, velocity in km/s)
///
/// # Invariants
/// - `sv.position_eci_km` must be non-zero (zero position → division by zero)
/// - Orbit must be bound (`e < 1`); escape trajectories produce `Err(UnboundOrbit)`
/// - Kepler's equation inversion (via `true_anomaly()`) may not converge for `e` near 1
///
/// # Singularities
/// - **Near-circular** (`e < ECC_TOL`): ω is set to 0 and true anomaly is measured
///   from the ascending node. A branch discontinuity exists at `e = ECC_TOL`.
/// - **Near-equatorial** (`i < INC_TOL`): Ω is set to 0 and ω is measured from
///   the x-axis. A branch discontinuity exists at `i = INC_TOL`.
/// - **Near-parabolic** (`e → 1`): Kepler's equation convergence degrades;
///   delegated to `true_anomaly()` which may fail with `KeplerError`.
///
/// # Errors
/// Returns `ConversionError::ZeroPositionVector` if the position vector norm is < `MIN_POSITION_NORM_KM`.
/// Returns `ConversionError::UnboundOrbit` if specific energy >= 0 (escape trajectory).
///
/// # References
/// - Vallado, *Fundamentals of Astrodynamics and Applications*, 4e,
///   Algorithm 9 (state → classical elements). Edge-case handling for
///   circular and equatorial orbits follows Vallado Sec. 2.6.
#[allow(clippy::many_single_char_names)]
pub fn state_to_keplerian(sv: &StateVector) -> Result<KeplerianElements, ConversionError> {
    let r_vec = sv.position_eci_km;
    let v_vec = sv.velocity_eci_km_s;
    let r = r_vec.norm();
    let v = v_vec.norm();

    if r < MIN_POSITION_NORM_KM {
        return Err(ConversionError::ZeroPositionVector);
    }

    // Specific angular momentum
    let h_vec = r_vec.cross(&v_vec);
    let h = h_vec.norm();

    // Eccentricity vector
    let e_vec = ((v * v - MU_EARTH / r) * r_vec - r_vec.dot(&v_vec) * v_vec) / MU_EARTH;
    let e = e_vec.norm();

    // Semi-major axis (vis-viva)
    let energy = v * v / 2.0 - MU_EARTH / r;
    if energy >= 0.0 {
        return Err(ConversionError::UnboundOrbit { energy_km2_s2: energy });
    }
    let a = -MU_EARTH / (2.0 * energy);

    // Angles come from atan2, not from Vallado's arccosines, which lose half of
    // their digits (1e-8 rad, 0.1 m in LEO) near 0 and π.
    let i = h_vec.x.hypot(h_vec.y).atan2(h_vec.z);

    // RAAN from the node vector k × h = (-h_y, h_x, 0)
    let raan = if i.abs() < INC_TOL { 0.0 } else { h_vec.x.atan2(-h_vec.y).rem_euclid(TWO_PI) };

    // Angle in the orbital plane from the ascending node (from the x-axis when
    // equatorial, where RAAN is 0), positive along the motion.
    let node = Vector3::new(raan.cos(), raan.sin(), 0.0);
    let node_normal = h_vec.cross(&node) / h;
    let angle_from_node = |x: &Vector3<f64>| x.dot(&node_normal).atan2(x.dot(&node));

    // Argument of perigee; a circular orbit measures the anomaly from the node
    let aop =
        if e < ECC_TOL { 0.0 } else { angle_from_node(&e_vec).rem_euclid(TWO_PI) };
    let nu = (angle_from_node(&r_vec) - aop).rem_euclid(TWO_PI);

    // True anomaly → eccentric anomaly → mean anomaly
    let ea = 2.0
        * ((1.0 - e).sqrt() * (nu / 2.0).sin()).atan2((1.0 + e).sqrt() * (nu / 2.0).cos());
    let mean_anomaly = (ea - e * ea.sin()).rem_euclid(TWO_PI);

    Ok(KeplerianElements {
        a_km: a,
        e,
        i_rad: i,
        raan_rad: raan,
        aop_rad: aop,
        mean_anomaly_rad: mean_anomaly,
    })
}

/// Convert Keplerian orbital elements to an ECI state vector.
///
/// # Arguments
/// * `ke` — Keplerian orbital elements (validated via `ke.validate()`)
/// * `epoch` — epoch for the output state vector
///
/// # Invariants
/// - `ke.a_km > 0` (negative SMA produces invalid geometry)
/// - `0 <= ke.e < 1` (parabolic/hyperbolic elements are not supported)
/// - Delegates to `true_anomaly()` for Kepler's equation; see its invariants
///
/// # Errors
/// Returns `ConversionError::KeplerFailure` if `ke.a_km <= 0` or `ke.e` is outside [0, 1).
///
/// # References
/// - Vallado, *Fundamentals of Astrodynamics and Applications*, 4e,
///   Algorithm 10 (classical elements → state).
pub fn keplerian_to_state(ke: &KeplerianElements, epoch: Epoch) -> Result<StateVector, ConversionError> {
    ke.validate()?;

    let nu = ke.true_anomaly()?;
    let p = ke.a_km * (1.0 - ke.e * ke.e); // semi-latus rectum
    let r = p / (1.0 + ke.e * nu.cos());

    // Position and velocity in perifocal frame (PQW)
    let r_pqw = Vector3::new(r * nu.cos(), r * nu.sin(), 0.0);
    let v_pqw = Vector3::new(
        -(MU_EARTH / p).sqrt() * nu.sin(),
        (MU_EARTH / p).sqrt() * (ke.e + nu.cos()),
        0.0,
    );

    // Rotation matrix: perifocal → ECI
    // R = R3(-Ω) · R1(-i) · R3(-ω)
    let cos_o = ke.raan_rad.cos();
    let sin_o = ke.raan_rad.sin();
    let cos_i = ke.i_rad.cos();
    let sin_i = ke.i_rad.sin();
    let cos_w = ke.aop_rad.cos();
    let sin_w = ke.aop_rad.sin();

    let rot = Matrix3::new(
        cos_o * cos_w - sin_o * sin_w * cos_i,
        -cos_o * sin_w - sin_o * cos_w * cos_i,
        0.0,
        sin_o * cos_w + cos_o * sin_w * cos_i,
        -sin_o * sin_w + cos_o * cos_w * cos_i,
        0.0,
        sin_w * sin_i,
        cos_w * sin_i,
        0.0,
    );

    let position = rot * r_pqw;
    let velocity = rot * v_pqw;

    Ok(StateVector {
        epoch,
        position_eci_km: position,
        velocity_eci_km_s: velocity,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_helpers::{as_osculating, eccentric_elements, iss_like_elements, test_epoch};

    // Named tolerance constants for Keplerian↔ECI conversion tests

    /// ECI position roundtrip error (keplerian→ECI→keplerian→ECI).
    /// Two Kepler's equation solves accumulate ~O(1e-14) each;
    /// 1e-10 km = 0.1 µm is conservative.
    const POSITION_ROUNDTRIP_TOL_KM: f64 = 1e-10;

    /// ECI velocity roundtrip error. Same roundtrip path as position.
    /// 1e-10 km/s = 0.1 µm/s.
    const VELOCITY_ROUNDTRIP_TOL_KM_S: f64 = 1e-10;

    /// SMA roundtrip error. SMA extraction involves r and v norms;
    /// for 8000 km orbits, relative precision ~1e-12 gives ~1e-8 km.
    const SMA_ROUNDTRIP_TOL_KM: f64 = 1e-8;

    /// Angular element (e, i, Ω, ω, M) roundtrip error.
    /// atan2-based extraction introduces ~O(1e-15); 1e-10 rad is conservative.
    const ANGLE_ROUNDTRIP_TOL: f64 = 1e-10;

    #[test]
    fn roundtrip_eci_keplerian() {
        let epoch = test_epoch();
        let ke = as_osculating(iss_like_elements());
        let sv = keplerian_to_state(&ke, epoch).unwrap();
        let ke2 = state_to_keplerian(&sv).unwrap();
        let sv2 = keplerian_to_state(&ke2, sv.epoch).unwrap();

        let pos_err = (sv.position_eci_km - sv2.position_eci_km).norm();
        let vel_err = (sv.velocity_eci_km_s - sv2.velocity_eci_km_s).norm();

        assert!(
            pos_err < POSITION_ROUNDTRIP_TOL_KM,
            "Position roundtrip error: {pos_err} km"
        );
        assert!(
            vel_err < VELOCITY_ROUNDTRIP_TOL_KM_S,
            "Velocity roundtrip error: {vel_err} km/s"
        );
    }

    #[test]
    fn roundtrip_eccentric_orbit() {
        let epoch = test_epoch();
        let ke = as_osculating(eccentric_elements());
        let sv = keplerian_to_state(&ke, epoch).unwrap();
        let ke2 = state_to_keplerian(&sv).unwrap();
        let sv2 = keplerian_to_state(&ke2, epoch).unwrap();

        let pos_err = (sv.position_eci_km - sv2.position_eci_km).norm();
        let vel_err = (sv.velocity_eci_km_s - sv2.velocity_eci_km_s).norm();

        assert!(pos_err < POSITION_ROUNDTRIP_TOL_KM, "Position roundtrip error: {pos_err} km");
        assert!(vel_err < VELOCITY_ROUNDTRIP_TOL_KM_S, "Velocity roundtrip error: {vel_err} km/s");
    }

    #[test]
    fn roundtrip_circular_equatorial() {
        let epoch = test_epoch();
        let ke = KeplerianElements {
            a_km: 7000.0,
            e: 0.0,
            i_rad: 0.0,
            raan_rad: 0.0,
            aop_rad: 0.0,
            mean_anomaly_rad: 90.0_f64.to_radians(),
        };
        let sv = keplerian_to_state(&ke, epoch).unwrap();
        let ke2 = state_to_keplerian(&sv).unwrap();
        let sv2 = keplerian_to_state(&ke2, epoch).unwrap();

        let pos_err = (sv.position_eci_km - sv2.position_eci_km).norm();
        let vel_err = (sv.velocity_eci_km_s - sv2.velocity_eci_km_s).norm();

        assert!(pos_err < POSITION_ROUNDTRIP_TOL_KM, "Position roundtrip error: {pos_err} km");
        assert!(vel_err < VELOCITY_ROUNDTRIP_TOL_KM_S, "Velocity roundtrip error: {vel_err} km/s");
    }

    #[test]
    fn keplerian_elements_correct() {
        let epoch = test_epoch();
        let ke_orig = KeplerianElements {
            a_km: 8000.0,
            e: 0.1,
            i_rad: 30.0_f64.to_radians(),
            raan_rad: 60.0_f64.to_radians(),
            aop_rad: 90.0_f64.to_radians(),
            mean_anomaly_rad: 45.0_f64.to_radians(),
        };
        let sv = keplerian_to_state(&ke_orig, epoch).unwrap();
        let ke = state_to_keplerian(&sv).unwrap();

        assert!((ke.a_km - ke_orig.a_km).abs() < SMA_ROUNDTRIP_TOL_KM, "SMA mismatch");
        assert!((ke.e - ke_orig.e).abs() < ANGLE_ROUNDTRIP_TOL, "Eccentricity mismatch");
        assert!((ke.i_rad - ke_orig.i_rad).abs() < ANGLE_ROUNDTRIP_TOL, "Inclination mismatch");
        assert!((ke.raan_rad - ke_orig.raan_rad).abs() < ANGLE_ROUNDTRIP_TOL, "RAAN mismatch");
        assert!((ke.aop_rad - ke_orig.aop_rad).abs() < ANGLE_ROUNDTRIP_TOL, "AoP mismatch");
        assert!(
            (ke.mean_anomaly_rad - ke_orig.mean_anomaly_rad).abs() < ANGLE_ROUNDTRIP_TOL,
            "Mean anomaly mismatch"
        );
    }

    #[test]
    fn keplerian_to_state_negative_sma_returns_error() {
        let epoch = test_epoch();
        let ke = KeplerianElements {
            a_km: -100.0,
            e: 0.001,
            i_rad: 0.5,
            raan_rad: 0.0,
            aop_rad: 0.0,
            mean_anomaly_rad: 0.0,
        };
        let result = keplerian_to_state(&ke, epoch);
        assert!(
            matches!(result, Err(ConversionError::KeplerFailure(KeplerError::InvalidSemiMajorAxis { .. }))),
            "Negative SMA should return KeplerFailure(InvalidSemiMajorAxis), got {result:?}"
        );
    }

    #[test]
    fn keplerian_to_state_hyperbolic_returns_error() {
        let epoch = test_epoch();
        let ke = KeplerianElements {
            a_km: 7000.0,
            e: 1.5,
            i_rad: 0.5,
            raan_rad: 0.0,
            aop_rad: 0.0,
            mean_anomaly_rad: 0.0,
        };
        let result = keplerian_to_state(&ke, epoch);
        assert!(
            matches!(result, Err(ConversionError::KeplerFailure(KeplerError::InvalidEccentricity { .. }))),
            "e >= 1 should return KeplerFailure(InvalidEccentricity), got {result:?}"
        );
    }

    #[test]
    fn roundtrip_retrograde_orbit() {
        let epoch = test_epoch();
        let ke = KeplerianElements {
            a_km: 7200.0,
            e: 0.05,
            i_rad: 130.0_f64.to_radians(),
            raan_rad: 45.0_f64.to_radians(),
            aop_rad: 90.0_f64.to_radians(),
            mean_anomaly_rad: 60.0_f64.to_radians(),
        };
        let sv = keplerian_to_state(&ke, epoch).unwrap();
        let ke2 = state_to_keplerian(&sv).unwrap();
        let sv2 = keplerian_to_state(&ke2, sv.epoch).unwrap();

        let pos_err = (sv.position_eci_km - sv2.position_eci_km).norm();
        let vel_err = (sv.velocity_eci_km_s - sv2.velocity_eci_km_s).norm();
        assert!(pos_err < POSITION_ROUNDTRIP_TOL_KM, "retrograde pos err: {pos_err}");
        assert!(vel_err < VELOCITY_ROUNDTRIP_TOL_KM_S, "retrograde vel err: {vel_err}");
    }

    #[test]
    fn roundtrip_near_polar_orbit() {
        let epoch = test_epoch();
        let ke = KeplerianElements {
            a_km: 7000.0,
            e: 0.1,
            i_rad: 89.9_f64.to_radians(),
            raan_rad: 200.0_f64.to_radians(),
            aop_rad: 270.0_f64.to_radians(),
            mean_anomaly_rad: 30.0_f64.to_radians(),
        };
        let sv = keplerian_to_state(&ke, epoch).unwrap();
        let ke2 = state_to_keplerian(&sv).unwrap();
        let sv2 = keplerian_to_state(&ke2, sv.epoch).unwrap();

        let pos_err = (sv.position_eci_km - sv2.position_eci_km).norm();
        let vel_err = (sv.velocity_eci_km_s - sv2.velocity_eci_km_s).norm();
        assert!(pos_err < POSITION_ROUNDTRIP_TOL_KM, "near-polar pos err: {pos_err}");
        assert!(vel_err < VELOCITY_ROUNDTRIP_TOL_KM_S, "near-polar vel err: {vel_err}");
    }

    #[test]
    fn roundtrip_molniya_like() {
        let epoch = test_epoch();
        let ke = KeplerianElements {
            a_km: 26600.0,
            e: 0.74,
            i_rad: 63.4_f64.to_radians(),
            raan_rad: 280.0_f64.to_radians(),
            aop_rad: 270.0_f64.to_radians(),
            mean_anomaly_rad: 10.0_f64.to_radians(),
        };
        let sv = keplerian_to_state(&ke, epoch).unwrap();
        let ke2 = state_to_keplerian(&sv).unwrap();
        let sv2 = keplerian_to_state(&ke2, sv.epoch).unwrap();

        let pos_err = (sv.position_eci_km - sv2.position_eci_km).norm();
        let vel_err = (sv.velocity_eci_km_s - sv2.velocity_eci_km_s).norm();
        assert!(pos_err < POSITION_ROUNDTRIP_TOL_KM, "molniya pos err: {pos_err}");
        assert!(vel_err < VELOCITY_ROUNDTRIP_TOL_KM_S, "molniya vel err: {vel_err}");
    }

    #[test]
    fn unbound_orbit_returns_error() {
        let epoch = test_epoch();
        // Escape velocity at 7000 km altitude: v_escape = sqrt(2*mu/r) ≈ 10.7 km/s
        let sv = StateVector {
            epoch,
            position_eci_km: nalgebra::Vector3::new(7000.0, 0.0, 0.0),
            velocity_eci_km_s: nalgebra::Vector3::new(0.0, 15.0, 0.0), // well above escape velocity
        };
        let result = state_to_keplerian(&sv);
        assert!(
            matches!(result, Err(ConversionError::UnboundOrbit { .. })),
            "Escape trajectory should return UnboundOrbit, got {result:?}"
        );
    }
}
