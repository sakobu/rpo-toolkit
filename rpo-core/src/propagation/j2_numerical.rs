//! Numerical propagation of a single spacecraft under two-body gravity plus J2.
//!
//! The closed-form STMs in this crate propagate *relative* motion. Aiming a
//! far-field transfer needs each spacecraft's absolute position instead, at a
//! separation where linearized relative motion does not apply, so this module
//! integrates the osculating Cartesian state directly.
//!
//! # Validity
//!
//! - J2 is the only perturbation: no drag, third bodies, solar radiation
//!   pressure or higher harmonics. The symmetry axis is Earth's axis at the
//!   start of the arc ([`crate::elements::equator_of_date`]); it moves by less
//!   than 0.1 arcsec per day.
//! - Any conic is accepted, including hyperbolic arcs.
//! - Trajectories must stay more than [`MIN_RADIUS_KM`] from Earth's center.
//!
//! # Reference
//!
//! Vallado, *Fundamentals of Astrodynamics and Applications*, 4e, Sec. 8.6.1
//! (J2 acceleration) and Sec. 8.5 (Runge-Kutta integration). The sensitivity
//! equations are the standard variational equations, `d(Phi)/dt = A * Phi`.

use hifitime::Duration;
use nalgebra::{Matrix3, Vector3};

use crate::constants::{J2, MU_EARTH, R_EARTH};
use crate::elements::equator_of_date::earth_pole_eci;
use crate::propagation::propagator::PropagationError;
use crate::types::StateVector;

/// Integration step as a fraction of the local orbital time scale
/// `sqrt(r^3 / mu)`, which for a circular orbit is the angle per step (rad).
///
/// RK4 position error over an orbit is about `2 pi r * step^4 / 120`, or 4 mm
/// in LEO. Scaling the step with radius keeps that accuracy through the
/// periapsis of eccentric arcs without an error estimator.
const STEP_FRACTION: f64 = 0.01;

/// Closest approach to Earth's center that is integrated (km).
///
/// The J2 term grows as `1/r^4` and overtakes the central term at about 260 km,
/// inside of which the step size collapses. This is far below the surface, so it
/// only stops trajectories that have no physical meaning.
pub const MIN_RADIUS_KM: f64 = 500.0;

/// Sensitivity of a propagated state to its initial velocity.
#[derive(Debug, Clone, Copy)]
pub(crate) struct VelocitySensitivity {
    /// `d(final position) / d(initial velocity)` (s).
    pub position_s: Matrix3<f64>,
    /// `d(final velocity) / d(initial velocity)` (unitless).
    pub velocity: Matrix3<f64>,
}

/// End point of a propagation, with what an aiming solver needs to correct it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct AimedArc {
    /// State at the end of the arc.
    pub final_state: StateVector,
    /// Sensitivity of `final_state` to the initial velocity.
    pub sensitivity: VelocitySensitivity,
    /// Total angle swept about Earth's center (rad), not wrapped.
    pub swept_angle_rad: f64,
}

/// Integration variables. The sensitivity is carried only when aiming.
#[derive(Clone, Copy)]
struct Motion {
    position_km: Vector3<f64>,
    velocity_km_s: Vector3<f64>,
    sensitivity: Option<VelocitySensitivity>,
}

impl Motion {
    /// `self + rate * dt_s`.
    fn advance(&self, rate: &Self, dt_s: f64) -> Self {
        Self {
            position_km: self.position_km + rate.position_km * dt_s,
            velocity_km_s: self.velocity_km_s + rate.velocity_km_s * dt_s,
            sensitivity: self.sensitivity.zip(rate.sensitivity).map(|(s, r)| VelocitySensitivity {
                position_s: s.position_s + r.position_s * dt_s,
                velocity: s.velocity + r.velocity * dt_s,
            }),
        }
    }

    /// Time derivative. Fields hold the rate of the quantity they are named for.
    fn rate(&self, pole_eci: &Vector3<f64>) -> Self {
        Self {
            position_km: self.velocity_km_s,
            velocity_km_s: gravity_j2_km_s2(&self.position_km, pole_eci),
            sensitivity: self.sensitivity.map(|s| VelocitySensitivity {
                position_s: s.velocity,
                velocity: two_body_gradient_per_s2(&self.position_km) * s.position_s,
            }),
        }
    }

    /// Classical fourth-order Runge-Kutta step.
    fn step(&self, pole_eci: &Vector3<f64>, dt_s: f64) -> Self {
        let k1 = self.rate(pole_eci);
        let k2 = self.advance(&k1, 0.5 * dt_s).rate(pole_eci);
        let k3 = self.advance(&k2, 0.5 * dt_s).rate(pole_eci);
        let k4 = self.advance(&k3, dt_s).rate(pole_eci);
        self.advance(&k1, dt_s / 6.0)
            .advance(&k2, dt_s / 3.0)
            .advance(&k3, dt_s / 3.0)
            .advance(&k4, dt_s / 6.0)
    }
}

/// Two-body plus J2 acceleration (Vallado Eq. 8-30, with the `z` axis replaced by
/// the unit vector `pole_eci`).
fn gravity_j2_km_s2(position_km: &Vector3<f64>, pole_eci: &Vector3<f64>) -> Vector3<f64> {
    let r_sq = position_km.norm_squared();
    let two_body = -MU_EARTH / (r_sq * r_sq.sqrt());
    let oblateness = 1.5 * J2 * R_EARTH * R_EARTH / r_sq;
    let height_km = position_km.dot(pole_eci);
    let polar = 5.0 * height_km * height_km / r_sq;
    position_km * (two_body * (1.0 + oblateness * (1.0 - polar)))
        + pole_eci * (two_body * oblateness * 2.0 * height_km)
}

/// Gradient of the two-body acceleration, `mu/r^3 * (3 r r^T / r^2 - I)`.
///
/// J2 is left out of the gradient only, a relative error of order `J2`. That
/// costs an aiming solver part of its convergence rate, not accuracy, because
/// the miss itself is measured on the full J2 trajectory.
fn two_body_gradient_per_s2(position_km: &Vector3<f64>) -> Matrix3<f64> {
    let r_sq = position_km.norm_squared();
    (position_km * position_km.transpose() * (3.0 / r_sq) - Matrix3::identity())
        * (MU_EARTH / (r_sq * r_sq.sqrt()))
}

/// Integrate for `duration_s` with J2 symmetric about `pole_eci`, calling
/// `on_step` with the motion before and after every step.
fn integrate(
    initial: Motion,
    pole_eci: &Vector3<f64>,
    duration_s: f64,
    mut on_step: impl FnMut(&Motion, &Motion),
) -> Result<Motion, PropagationError> {
    let mut motion = initial;
    let mut elapsed_s = 0.0;
    while elapsed_s < duration_s {
        let radius_km = motion.position_km.norm();
        // A NaN radius is rejected too.
        if radius_km.is_nan() || radius_km <= MIN_RADIUS_KM {
            return Err(PropagationError::BelowMinimumRadius { radius_km });
        }
        let natural_step_s = STEP_FRACTION * (radius_km.powi(3) / MU_EARTH).sqrt();
        let remaining_s = duration_s - elapsed_s;
        let is_last = natural_step_s >= remaining_s;
        let next = motion.step(pole_eci, if is_last { remaining_s } else { natural_step_s });
        on_step(&motion, &next);
        motion = next;
        elapsed_s = if is_last { duration_s } else { elapsed_s + natural_step_s };
    }
    Ok(motion)
}

fn state_after(initial: &StateVector, motion: &Motion, elapsed_s: f64) -> StateVector {
    StateVector {
        epoch: initial.epoch + Duration::from_seconds(elapsed_s),
        position_eci_km: motion.position_km,
        velocity_eci_km_s: motion.velocity_km_s,
    }
}

/// Propagate an osculating ECI state under two-body gravity plus J2, producing
/// `n_steps + 1` evenly spaced states including both endpoints.
///
/// `n_steps` sets the output spacing only; the integration step is chosen
/// internally.
///
/// # Invariants
///
/// - `duration_s` must be finite and non-negative
///
/// # Errors
///
/// - [`PropagationError::ZeroSteps`] when `n_steps == 0`
/// - [`PropagationError::BelowMinimumRadius`] when the trajectory falls within
///   [`MIN_RADIUS_KM`] of Earth's center
pub fn propagate_j2_numerical(
    initial: &StateVector,
    duration_s: f64,
    n_steps: u32,
) -> Result<Vec<StateVector>, PropagationError> {
    if n_steps == 0 {
        return Err(PropagationError::ZeroSteps);
    }
    let spacing_s = duration_s / f64::from(n_steps);
    let pole_eci = earth_pole_eci(initial.epoch);
    let mut motion = Motion {
        position_km: initial.position_eci_km,
        velocity_km_s: initial.velocity_eci_km_s,
        sensitivity: None,
    };
    let mut states = Vec::with_capacity(n_steps as usize + 1); // u32 -> usize: always safe (usize >= 32 bits)
    states.push(*initial);
    for k in 1..=n_steps {
        motion = integrate(motion, &pole_eci, spacing_s, |_, _| {})?;
        states.push(state_after(initial, &motion, f64::from(k) * spacing_s));
    }
    Ok(states)
}

/// Propagate under J2 and report how the end point responds to the initial
/// velocity.
///
/// # Errors
///
/// [`PropagationError::BelowMinimumRadius`], as for [`propagate_j2_numerical`].
pub(crate) fn propagate_j2_aimed(
    initial: &StateVector,
    duration_s: f64,
) -> Result<AimedArc, PropagationError> {
    let identity = VelocitySensitivity {
        position_s: Matrix3::zeros(),
        velocity: Matrix3::identity(),
    };
    let start = Motion {
        position_km: initial.position_eci_km,
        velocity_km_s: initial.velocity_eci_km_s,
        sensitivity: Some(identity),
    };
    let mut swept_angle_rad = 0.0;
    let end = integrate(start, &earth_pole_eci(initial.epoch), duration_s, |before, after| {
        swept_angle_rad += before.position_km.angle(&after.position_km);
    })?;
    Ok(AimedArc {
        final_state: state_after(initial, &end, duration_s),
        sensitivity: end.sensitivity.unwrap_or(identity),
        swept_angle_rad,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constants::TWO_PI;
    use crate::elements::mean_osculating::mean_to_state;
    use crate::test_helpers::{eccentric_elements, iss_like_elements, rk4_j2_propagate, test_epoch};
    use crate::types::MeanElements;

    /// Step for the independent reference integrator (s). Its own error at this
    /// step is well below a millimeter over the arcs tested.
    const REFERENCE_STEP_S: f64 = 1.0;
    /// Agreement with the reference integrator (km): 10 cm, covering the
    /// documented 4 mm per orbit growing with the square of the arc length.
    const REFERENCE_TOL_KM: f64 = 1e-4;
    /// Relative conservation of the J2 energy integral over two orbits.
    const ENERGY_RELATIVE_TOL: f64 = 1e-9;
    /// Velocity offset for the finite-difference sensitivity check (km/s).
    const SENSITIVITY_OFFSET_KM_S: f64 = 1e-5;
    /// Relative agreement with finite differences. J2 is left out of the
    /// gradient, so agreement is of order J2 times the arc angle.
    const SENSITIVITY_RELATIVE_TOL: f64 = 0.02;

    fn state(elements: &MeanElements) -> StateVector {
        mean_to_state(elements, test_epoch()).unwrap()
    }

    /// Specific energy including the J2 potential, conserved because the field
    /// does not depend on time.
    fn j2_energy_km2_s2(s: &StateVector) -> f64 {
        let r = s.position_eci_km.norm();
        let sin_lat = s.position_eci_km.dot(&earth_pole_eci(test_epoch())) / r;
        let j2_term = J2 * (R_EARTH / r).powi(2) * 0.5 * (3.0 * sin_lat * sin_lat - 1.0);
        0.5 * s.velocity_eci_km_s.norm_squared() - MU_EARTH / r * (1.0 - j2_term)
    }

    #[test]
    fn matches_independent_integrator() {
        for elements in [iss_like_elements(), eccentric_elements()] {
            let initial = state(&elements);
            let duration_s = 2.0 * elements.period().unwrap();
            let end = *propagate_j2_numerical(&initial, duration_s, 7).unwrap().last().unwrap();
            let reference = rk4_j2_propagate(&initial, duration_s, REFERENCE_STEP_S);
            let error_km = (end.position_eci_km - reference.position_eci_km).norm();
            assert!(error_km < REFERENCE_TOL_KM, "e = {}: {error_km} km", elements.e);
            assert_eq!(end.epoch, reference.epoch);
        }
    }

    #[test]
    fn conserves_j2_energy() {
        let elements = eccentric_elements();
        let initial = state(&elements);
        let states =
            propagate_j2_numerical(&initial, 2.0 * elements.period().unwrap(), 100).unwrap();
        let expected = j2_energy_km2_s2(&initial);
        for s in &states {
            assert!(((j2_energy_km2_s2(s) - expected) / expected).abs() < ENERGY_RELATIVE_TOL);
        }
    }

    #[test]
    fn output_spacing_does_not_change_the_trajectory() {
        let initial = state(&iss_like_elements());
        let coarse = propagate_j2_numerical(&initial, 3600.0, 1).unwrap();
        let fine = propagate_j2_numerical(&initial, 3600.0, 255).unwrap();
        assert_eq!(fine.len(), 256);
        let gap_km = (coarse[1].position_eci_km - fine[255].position_eci_km).norm();
        assert!(gap_km < REFERENCE_TOL_KM, "{gap_km} km");
    }

    #[test]
    fn sensitivity_matches_finite_differences() {
        let initial = state(&iss_like_elements());
        let arc = propagate_j2_aimed(&initial, 3600.0).unwrap();
        let columns = [Vector3::x(), Vector3::y(), Vector3::z()].map(|axis| {
            let nudged = |sign: f64| {
                let start = StateVector {
                    velocity_eci_km_s: initial.velocity_eci_km_s
                        + axis * (sign * SENSITIVITY_OFFSET_KM_S),
                    ..initial
                };
                propagate_j2_aimed(&start, 3600.0).unwrap().final_state.position_eci_km
            };
            (nudged(1.0) - nudged(-1.0)) / (2.0 * SENSITIVITY_OFFSET_KM_S)
        });
        let expected = Matrix3::from_columns(&columns);
        let relative = (arc.sensitivity.position_s - expected).norm() / expected.norm();
        assert!(relative < SENSITIVITY_RELATIVE_TOL, "{relative}");
    }

    #[test]
    fn swept_angle_counts_full_revolutions() {
        let elements = iss_like_elements();
        let arc =
            propagate_j2_aimed(&state(&elements), 2.25 * elements.period().unwrap()).unwrap();
        // J2 changes the angular rate by about 0.1 percent.
        assert!((arc.swept_angle_rad / TWO_PI - 2.25).abs() < 0.01);
    }

    #[test]
    fn rejects_trajectories_through_the_center() {
        let initial = StateVector {
            velocity_eci_km_s: Vector3::zeros(),
            ..state(&iss_like_elements())
        };
        assert!(matches!(
            propagate_j2_numerical(&initial, 3600.0, 1),
            Err(PropagationError::BelowMinimumRadius { .. })
        ));
    }

    #[test]
    fn rejects_zero_steps() {
        assert!(matches!(
            propagate_j2_numerical(&state(&iss_like_elements()), 3600.0, 0),
            Err(PropagationError::ZeroSteps)
        ));
    }
}
