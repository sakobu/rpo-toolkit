//! Shared test fixtures for unit tests.
//!
//! Exposed as `#[doc(hidden)] pub` so that `rpo-nyx` integration tests can
//! reuse fixtures. Not part of the public API.

#![allow(
    clippy::must_use_candidate,
    clippy::doc_markdown,
    clippy::missing_panics_doc,
    clippy::similar_names
)]

use hifitime::Epoch;
use nalgebra::Vector3;

use crate::constants::{J2, MU_EARTH, R_EARTH};
use crate::elements::equator_of_date::earth_pole_eci;
use crate::propagation::differential_drag::{DragConfig, RoeRateHarmonic, RoeRates};
use crate::types::{KeplerianElements, MeanElements, QuasiNonsingularROE, StateVector};

/// Standard test epoch: 2024-01-01 00:00:00 UTC.
pub fn test_epoch() -> Epoch {
    Epoch::from_gregorian_utc_hms(2024, 1, 1, 0, 0, 0)
}

/// J2000 UTC epoch: 2000-01-01 12:00:00 UTC.
///
/// At this epoch the Earth Rotation Angle is exactly `2π × ERA_CONSTANT_TURNS`
/// per IERS TN 36 Eq. 5.15 (with UT1 ≈ UTC).
pub fn j2000_epoch() -> Epoch {
    Epoch::from_gregorian_utc_hms(2000, 1, 1, 12, 0, 0)
}

/// ISS-like orbit: 408 km altitude, 51.6 deg inclination.
pub fn iss_like_elements() -> MeanElements {
    MeanElements {
        a_km: 6786.0,
        e: 0.0001,
        i_rad: 51.6_f64.to_radians(),
        raan_rad: 30.0_f64.to_radians(),
        aop_rad: 45.0_f64.to_radians(),
        mean_anomaly_rad: 60.0_f64.to_radians(),
    }
}

/// The same six numbers read as osculating elements, for two-body tests.
///
/// Not a conversion: it names a different orbit under J2.
pub fn as_osculating(elements: MeanElements) -> KeplerianElements {
    KeplerianElements {
        a_km: elements.a_km,
        e: elements.e,
        i_rad: elements.i_rad,
        raan_rad: elements.raan_rad,
        aop_rad: elements.aop_rad,
        mean_anomaly_rad: elements.mean_anomaly_rad,
    }
}

/// Circular equatorial test orbit (a = 7000 km, e = 0).
///
/// Useful for invariant checks where the orbit's geometry should reduce to a
/// pure circle in the ECI x-y plane (constant radius, zero z component).
pub fn circular_equatorial_elements() -> MeanElements {
    MeanElements {
        a_km: 7000.0,
        e: 0.0,
        i_rad: 0.0,
        raan_rad: 0.0,
        aop_rad: 0.0,
        mean_anomaly_rad: 0.0,
    }
}

/// Eccentric test orbit (e = 0.3).
pub fn eccentric_elements() -> MeanElements {
    MeanElements {
        a_km: 10000.0,
        e: 0.3,
        i_rad: 45.0_f64.to_radians(),
        raan_rad: 120.0_f64.to_radians(),
        aop_rad: 200.0_f64.to_radians(),
        mean_anomaly_rad: 150.0_f64.to_radians(),
    }
}

/// LEO 400 km altitude orbit for Lambert tests: ISS-like inclination, near-circular.
pub fn leo_400km_elements() -> MeanElements {
    MeanElements {
        a_km: R_EARTH + 400.0,
        e: 0.001,
        i_rad: 51.6_f64.to_radians(),
        raan_rad: 0.0,
        aop_rad: 0.0,
        mean_anomaly_rad: 0.0,
    }
}

/// LEO 800 km altitude target orbit for Lambert tests: coplanar with
/// `leo_400km_elements`, with a 150° initial mean-anomaly offset.
///
/// The 150° offset is empirically chosen so that, paired with a 2400 s
/// TOF (the consumer-test convention), the arrival drifts ~143° before
/// the Lambert problem is solved — placing r2 at ~293° in the orbital
/// plane and giving a Lambert short-way transfer angle of ~67°. With
/// `LambertConfig::default()` (ShortWay, single-rev → Gooding under the
/// hood, avoiding nyx 2.3.1's Izzo direction-collapse bug; see
/// `docs/nyx-lambert-bug-report.md`), this produces a Hohmann-class
/// transfer with Δv ≈ 0.26 km/s and a feasible periapsis altitude
/// ~+393 km — well above [`crate::constants::MIN_PERIAPSIS_ALTITUDE_KM`].
///
/// The previous 120° offset produced a sub-surface conic (periapsis at
/// −1208 km altitude). 150° keeps the pair coplanar and Hohmann-friendly
/// while staying clear of the Lambert 180°-transfer-angle degeneracy.
pub fn leo_800km_target_elements() -> MeanElements {
    MeanElements {
        a_km: R_EARTH + 800.0,
        e: 0.001,
        i_rad: 51.6_f64.to_radians(),
        raan_rad: 0.0,
        aop_rad: 0.0,
        mean_anomaly_rad: 150.0_f64.to_radians(),
    }
}

/// Canonical user-facing chief state for the `TransferPanel` far-field
/// geometry. The Rust value is the source of truth; the frontend sample
/// `rpo-app/public/samples/chief.json` mirrors this state.
///
/// Geometry: LEO-class ECI state at `test_epoch()` with `r ≈ 6786 km`
/// (408 km altitude), corresponding to an ISS-like orbit.
pub fn far_field_chief() -> StateVector {
    StateVector {
        epoch: test_epoch(),
        position_eci_km: Vector3::new(5_876.261, 3_392.661, 0.0),
        velocity_eci_km_s: Vector3::new(-2.380_512, 4.123_167, 6.006_917),
    }
}

/// Canonical user-facing deputy state for the `TransferPanel` far-field
/// geometry, paired with [`far_field_chief`]. The frontend sample
/// `rpo-app/public/samples/deputy-far-field.json` mirrors this state.
///
/// Geometry: LEO deputy offset from the chief by several thousand km so
/// the resulting Lambert arc has a sweep angle well below π and a sign of
/// `i_h.z` that the nyx 2.3.1 Izzo dispatch bug would otherwise collapse.
pub fn far_field_deputy() -> StateVector {
    StateVector {
        epoch: test_epoch(),
        position_eci_km: Vector3::new(5_199.839_421, 4_281.648_523, 1_398.070_066),
        velocity_eci_km_s: Vector3::new(-3.993_103, 2.970_313, 5.764_54),
    }
}

/// Drag rates with two harmonics and every element nonzero. The mean semi-major
/// axis rate is that of a 6U cubesat next to a 500 kg servicer at 400 km.
pub fn test_drag_config() -> DragConfig {
    let rates = |da_dot, dlambda_dot, dex_dot, dey_dot, dix_dot, diy_dot| RoeRates {
        da_dot,
        dlambda_dot,
        dex_dot,
        dey_dot,
        dix_dot,
        diy_dot,
    };
    DragConfig {
        mean: rates(-1e-10, 1e-13, -1e-11, 2e-12, -2e-12, 1e-12),
        harmonics: vec![
            RoeRateHarmonic {
                cos: rates(-4e-11, 1e-12, -1e-10, 1e-12, 1e-12, 2e-12),
                sin: rates(3e-12, -2e-12, 2e-12, -1e-10, 1e-13, 3e-13),
            },
            RoeRateHarmonic {
                cos: rates(-8e-12, 2e-13, -2e-11, 1e-13, -2e-12, 1e-12),
                sin: rates(1e-12, 3e-13, 1e-12, -2e-11, 1e-12, 2e-12),
            },
        ],
    }
}

/// Koenig Table 2 Case 1 chief orbit: a=6812 km, e=0.005, i=30°, Ω=60°, ω=180°, M=180°.
/// Used to validate J2 STM propagation errors and perturbation parameters.
pub fn koenig_table2_case1() -> MeanElements {
    MeanElements {
        a_km: 6812.0,
        e: 0.005,
        i_rad: 30.0_f64.to_radians(),
        raan_rad: 60.0_f64.to_radians(),
        aop_rad: 180.0_f64.to_radians(),
        mean_anomaly_rad: 180.0_f64.to_radians(),
    }
}

/// Koenig Table 2 Case 2 chief orbit: a=8348 km, e=0.2, i=1°, Ω=120°, ω=120°, M=180°.
/// Near-equatorial with moderate eccentricity; exercises nonzero ey component.
pub fn koenig_table2_case2() -> MeanElements {
    MeanElements {
        a_km: 8348.0,
        e: 0.2,
        i_rad: 1.0_f64.to_radians(),
        raan_rad: 120.0_f64.to_radians(),
        aop_rad: 120.0_f64.to_radians(),
        mean_anomaly_rad: 180.0_f64.to_radians(),
    }
}

/// Koenig Table 2 Case 3 chief orbit: a=13256 km, e=0.5, i=45°, Ω=80°, ω=60°, M=180°.
/// High eccentricity exercises large G and eta corrections.
pub fn koenig_table2_case3() -> MeanElements {
    MeanElements {
        a_km: 13256.0,
        e: 0.5,
        i_rad: 45.0_f64.to_radians(),
        raan_rad: 80.0_f64.to_radians(),
        aop_rad: 60.0_f64.to_radians(),
        mean_anomaly_rad: 180.0_f64.to_radians(),
    }
}

/// Koenig Table 2 Case 1 initial ROE: physical separations 200m in each component.
/// a·δex=200m, a·δey=-200m, a·δix=200m, a·δiy=-200m (a=6812 km).
pub fn koenig_table2_case1_roe() -> QuasiNonsingularROE {
    let a_km = 6812.0;
    QuasiNonsingularROE {
        da: 0.0,
        dlambda: 0.0,
        dex: 0.200 / a_km,
        dey: -0.200 / a_km,
        dix: 0.200 / a_km,
        diy: -0.200 / a_km,
    }
}

/// D'Amico Table 2.1 chief orbit: 700 km SSO (a=7078.135 km, e=0.001, i=98.19°).
/// Sun-synchronous orbit with ex=0.001, ey=0, u=0 (aop=M=0).
pub fn damico_table21_chief() -> MeanElements {
    MeanElements {
        a_km: 7078.135,
        e: 0.001,
        i_rad: 98.19_f64.to_radians(),
        raan_rad: 189.89086_f64.to_radians(),
        aop_rad: 0.0,
        mean_anomaly_rad: 0.0,
    }
}

/// D'Amico Table 2.1 Case 1 ROE: parallel e/i vectors along +y axis.
/// a·δey=400m, a·δiy=200m (all others zero); chief a=7078.135 km.
pub fn damico_table21_case1_roe() -> QuasiNonsingularROE {
    let a_km = 7078.135;
    QuasiNonsingularROE {
        da: 0.0,
        dlambda: 0.0,
        dex: 0.0,
        dey: 0.400 / a_km,
        dix: 0.0,
        diy: 0.200 / a_km,
    }
}

/// Koenig Table 2 Case 2 initial ROE: a=8348 km.
/// a·δa=25m, a·δλ=4000m, a·δex=-1000m, a·δey=1000m, a·δix=1000m, a·δiy=0m.
pub fn koenig_table2_case2_roe() -> QuasiNonsingularROE {
    let a_km = 8348.0;
    QuasiNonsingularROE {
        da: 0.025 / a_km,
        dlambda: 4.000 / a_km,
        dex: -1.000 / a_km,
        dey: 1.000 / a_km,
        dix: 1.000 / a_km,
        diy: 0.0,
    }
}

/// Koenig Table 2 Case 3 initial ROE: a=13256 km.
/// a·δa=100m, a·δλ=5000m, a·δex=5000m, a·δey=5000m, a·δix=-5000m, a·δiy=20000m.
pub fn koenig_table2_case3_roe() -> QuasiNonsingularROE {
    let a_km = 13256.0;
    QuasiNonsingularROE {
        da: 0.100 / a_km,
        dlambda: 5.000 / a_km,
        dex: 5.000 / a_km,
        dey: 5.000 / a_km,
        dix: -5.000 / a_km,
        diy: 20.000 / a_km,
    }
}

// =========================================================================
// Trajectory propagation helper
// =========================================================================

/// Propagate ROE state with J2 for testing.
///
/// Wraps `PropagationModel::J2Stm.propagate_with_steps()` with a default
/// epoch (2026-01-01 UTC) for tests that don't depend on epoch.
///
/// # Panics
/// Panics if propagation fails — test-only function.
pub fn propagate_test_trajectory(
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
    dt_s: f64,
    n_steps: usize,
) -> Vec<crate::propagation::propagator::PropagatedState> {
    let epoch = Epoch::from_gregorian_utc(2026, 1, 1, 0, 0, 0, 0);
    propagate_test_trajectory_at(roe, chief, epoch, dt_s, n_steps)
}

/// Propagate ROE state with J2 for testing at a specific epoch.
///
/// Same as [`propagate_test_trajectory`] but with caller-specified epoch.
/// Use when the test needs the epoch value (e.g., passing it to downstream functions).
///
/// # Panics
/// Panics if propagation fails — test-only function.
pub fn propagate_test_trajectory_at(
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
    epoch: Epoch,
    dt_s: f64,
    n_steps: usize,
) -> Vec<crate::propagation::propagator::PropagatedState> {
    crate::propagation::propagator::PropagationModel::J2Stm
        .propagate_with_steps(roe, chief, epoch, dt_s, n_steps)
        .expect("propagation should succeed")
}

/// Build an ECI position+velocity placed at apogee of an ellipse whose
/// perigee is at `r_p_km` and apogee at `r_apo_km`. Velocity is purely
/// tangential at apogee (vis-viva).
///
/// Used by [`crate::propagation::lambert::TransferFeasibility`] round-trip
/// tests — and any other site that needs an analytically-known periapsis
/// from `(r, v)` — to avoid duplicating the
/// `a = (r_p + r_apo) / 2; v = sqrt(μ · (2/r_apo − 1/a))` recipe.
///
/// Returns the position+velocity pair only (not a full `StateVector`) so
/// callers compose their own epoch.
pub fn ellipse_state_at_apogee(
    r_p_km: f64,
    r_apo_km: f64,
) -> (Vector3<f64>, Vector3<f64>) {
    let a = 0.5 * (r_p_km + r_apo_km);
    let v_apo_km_s = (MU_EARTH * (2.0 / r_apo_km - 1.0 / a)).sqrt();
    (Vector3::new(r_apo_km, 0.0, 0.0), Vector3::new(0.0, v_apo_km_s, 0.0))
}

// =========================================================================
// RK4 J2 Numerical Integrator (independent truth source for regression tests)
// =========================================================================

/// ECI acceleration: two-body + J2 zonal harmonic, symmetric about `pole`.
#[allow(clippy::doc_markdown)]
fn j2_acceleration(pos: &Vector3<f64>, pole: &Vector3<f64>) -> Vector3<f64> {
    let r2 = pos.dot(pos);
    let r = r2.sqrt();
    let r3 = r * r2;
    let r5 = r3 * r2;
    let z = pos.dot(pole);
    let z2_over_r2 = z * z / r2;

    // Two-body
    let a_2body = -MU_EARTH / r3 * pos;

    // J2 perturbation
    let j2_coeff = -1.5 * J2 * MU_EARTH * R_EARTH * R_EARTH / r5;
    let equatorial = pos - z * pole;
    let a_j2 = j2_coeff
        * (equatorial * (1.0 - 5.0 * z2_over_r2) + z * pole * (3.0 - 5.0 * z2_over_r2));

    a_2body + a_j2
}

/// Propagate an ECI state forward using RK4 with J2 gravity.
///
/// Nominal time step `dt` (seconds); the last step is shortened to land
/// exactly on `duration_s`. State = [pos; vel] in ECI.
/// This is a test-only utility providing an independent numerical truth source
/// with no shared code paths with the analytical STM.
pub fn rk4_j2_propagate(sv: &StateVector, duration_s: f64, dt: f64) -> StateVector {
    assert!(duration_s >= 0.0 && dt > 0.0, "duration and dt must be positive");

    let mut pos = sv.position_eci_km;
    let mut vel = sv.velocity_eci_km_s;
    let pole = earth_pole_eci(sv.epoch);
    let mut t = 0.0;

    while t < duration_s {
        let step = dt.min(duration_s - t);

        // RK4 for d(pos)/dt = vel, d(vel)/dt = accel(pos)
        let k1v = j2_acceleration(&pos, &pole);
        let k1r = vel;

        let pos2 = pos + 0.5 * step * k1r;
        let vel2 = vel + 0.5 * step * k1v;
        let k2v = j2_acceleration(&pos2, &pole);
        let k2r = vel2;

        let pos3 = pos + 0.5 * step * k2r;
        let vel3 = vel + 0.5 * step * k2v;
        let k3v = j2_acceleration(&pos3, &pole);
        let k3r = vel3;

        let pos4 = pos + step * k3r;
        let vel4 = vel + step * k3v;
        let k4v = j2_acceleration(&pos4, &pole);
        let k4r = vel4;

        pos += step / 6.0 * (k1r + 2.0 * k2r + 2.0 * k3r + k4r);
        vel += step / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
        t += step;
    }

    StateVector {
        epoch: sv.epoch + hifitime::Duration::from_seconds(duration_s),
        position_eci_km: pos,
        velocity_eci_km_s: vel,
    }
}
