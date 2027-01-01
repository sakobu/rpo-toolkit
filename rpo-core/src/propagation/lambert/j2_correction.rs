//! Differential correction of a two-body Lambert transfer for J2.
//!
//! Lambert's problem has a closed-form solution only for two-body gravity. In
//! LEO, J2 moves the arrival point of such a transfer by kilometers, so the
//! Izzo solution is used as a first guess and the departure velocity is
//! corrected by Newton iteration until the J2 trajectory hits the target.
//!
//! # Reference
//!
//! Vallado, *Fundamentals of Astrodynamics and Applications*, 4e, Sec. 7.7
//! (targeting with perturbations); Battin, *An Introduction to the Mathematics
//! and Methods of Astrodynamics*, Sec. 9.7 (velocity correction through the
//! state transition matrix).

use crate::constants::{MU_EARTH, TWO_PI};
use crate::propagation::j2_numerical::propagate_j2_aimed;
use crate::types::StateVector;

use super::{
    LambertError, LambertTransfer, TransferDirection, TransferDynamics, TransferFeasibility,
};

/// Largest accepted distance between the J2 arrival point and the target (km).
///
/// 1 mm: well above integration round-off (`~1e-8 km`) and far below the
/// kilometers that the correction removes.
const ARRIVAL_TOL_KM: f64 = 1.0e-6;

/// Iteration cap. In a sweep of about 1,500 feasible LEO transfers with 0 to 3
/// revolutions, only targets within a degree of 180 deg needed more.
const MAX_ITERATIONS: u32 = 30;

/// Largest velocity change per iteration (km/s).
///
/// J2 changes a departure velocity by meters to tens of meters per second.
/// Larger steps come from a nearly singular sensitivity (transfer angles near a
/// multiple of 180 deg, or multi-revolution transfers near their minimum time)
/// and would leave the region where the linear step is meaningful.
const MAX_STEP_KM_S: f64 = 0.1;

/// Re-aim a two-body transfer so that it reaches the same arrival position at
/// the same time with J2 included.
///
/// Departure position, arrival position, time of flight, and the orbits before
/// departure and after arrival are unchanged. Both burns, the total delta-v,
/// energy and feasibility are recomputed from the corrected trajectory.
///
/// # Validity
///
/// `guess` must come from [`super::solve_lambert_with_config`] or an equivalent
/// two-body solution.
///
/// # Singularities
///
/// As in the two-body problem, the correction is ill-conditioned for transfer
/// angles near a multiple of 180 deg and for multi-revolution transfers near
/// their minimum time of flight. Those cases either converge or return an error.
///
/// # Errors
///
/// [`LambertError::J2CorrectionFailed`] when no nearby J2 transfer with the same
/// direction and revolution count is found.
pub fn correct_for_j2(guess: &LambertTransfer) -> Result<LambertTransfer, LambertError> {
    let target_km = guess.arrival_state.position_eci_km;
    let mut departure = guess.departure_state;
    let mut miss_km = f64::INFINITY;

    for iteration in 0..MAX_ITERATIONS {
        let failed = |miss_km| LambertError::J2CorrectionFailed { iterations: iteration, miss_km };

        let arc = propagate_j2_aimed(&departure, guess.tof_s).map_err(|_| failed(miss_km))?;
        let miss = target_km - arc.final_state.position_eci_km;
        miss_km = miss.norm();

        if miss_km < ARRIVAL_TOL_KM {
            // Newton can wander to a transfer with another revolution count,
            // which is a valid trajectory but not the one that was asked for.
            let expected_rad = two_body_swept_angle_rad(guess);
            if (arc.swept_angle_rad - expected_rad).abs() > std::f64::consts::PI {
                return Err(failed(miss_km));
            }
            return rebuild(guess, departure, &arc.final_state);
        }

        let step = arc
            .sensitivity
            .position_s
            .try_inverse()
            .ok_or_else(|| failed(miss_km))?
            * miss;
        departure.velocity_eci_km_s += step * (MAX_STEP_KM_S / step.norm()).min(1.0);
    }

    Err(LambertError::J2CorrectionFailed { iterations: MAX_ITERATIONS, miss_km })
}

/// Angle swept about Earth's center by a two-body transfer (rad), from its
/// geometry, direction and revolution count.
fn two_body_swept_angle_rad(transfer: &LambertTransfer) -> f64 {
    let short_rad = transfer
        .departure_state
        .position_eci_km
        .angle(&transfer.arrival_state.position_eci_km);
    let partial_rad = match transfer.direction {
        TransferDirection::LongWay => TWO_PI - short_rad,
        // A solved transfer never carries `Auto`.
        TransferDirection::ShortWay | TransferDirection::Auto => short_rad,
    };
    TWO_PI * f64::from(transfer.revolutions) + partial_rad
}

/// Assemble the corrected transfer around the orbits that `guess` connects.
fn rebuild(
    guess: &LambertTransfer,
    departure_state: StateVector,
    arrival: &StateVector,
) -> Result<LambertTransfer, LambertError> {
    let velocity_before_departure =
        guess.departure_state.velocity_eci_km_s - guess.departure_dv_eci_km_s;
    let velocity_after_arrival =
        guess.arrival_state.velocity_eci_km_s + guess.arrival_dv_eci_km_s;
    let departure_dv_eci_km_s = departure_state.velocity_eci_km_s - velocity_before_departure;
    let arrival_dv_eci_km_s = velocity_after_arrival - arrival.velocity_eci_km_s;
    let (r_km, v_km_s) = (departure_state.position_eci_km, departure_state.velocity_eci_km_s);

    Ok(LambertTransfer {
        departure_state,
        arrival_state: StateVector {
            velocity_eci_km_s: arrival.velocity_eci_km_s,
            ..guess.arrival_state
        },
        departure_dv_eci_km_s,
        arrival_dv_eci_km_s,
        total_dv_km_s: departure_dv_eci_km_s.norm() + arrival_dv_eci_km_s.norm(),
        specific_energy_km2_s2: 0.5 * v_km_s.norm_squared() - MU_EARTH / r_km.norm(),
        feasibility: TransferFeasibility::from_state(r_km, v_km_s)?,
        dynamics: TransferDynamics::J2,
        ..*guess
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::elements::keplerian_conversions::keplerian_to_state;
    use crate::propagation::lambert::solve_lambert_branches;
    use crate::test_helpers::{as_osculating, far_field_deputy, iss_like_elements, rk4_j2_propagate};
    use crate::types::KeplerianElements;

    /// Step for the independent reference integrator (s).
    const REFERENCE_STEP_S: f64 = 1.0;
    /// Arrival agreement with the reference integrator (km): 1 m, two orders
    /// below the smallest perch offset and far below unmodeled perturbations.
    const ARRIVAL_TOL_KM: f64 = 1e-3;
    /// Smallest two-body miss that makes a case worth testing (km).
    const TWO_BODY_MISS_MIN_KM: f64 = 1.0;
    /// Delta-v bookkeeping tolerance (km/s): arithmetic round-off.
    const DV_TOL_KM_S: f64 = 1e-12;

    /// Target on an ISS-like orbit, `phase_rad` from its ascending node.
    fn target(tof_s: f64, phase_rad: f64) -> StateVector {
        let elements = KeplerianElements { mean_anomaly_rad: phase_rad, ..as_osculating(iss_like_elements()) };
        let departure = far_field_deputy();
        keplerian_to_state(&elements, departure.epoch + hifitime::Duration::from_seconds(tof_s))
            .unwrap()
    }

    /// Cheapest two-body transfer with the given direction and revolutions.
    fn two_body(
        tof_s: f64,
        phase_rad: f64,
        direction: TransferDirection,
        revolutions: u8,
    ) -> LambertTransfer {
        solve_lambert_branches(&far_field_deputy(), &target(tof_s, phase_rad), revolutions)
            .unwrap()
            .into_iter()
            .find(|t| t.direction == direction && t.revolutions == revolutions)
            .unwrap()
    }

    fn reference_miss_km(transfer: &LambertTransfer) -> f64 {
        let flown = rk4_j2_propagate(&transfer.departure_state, transfer.tof_s, REFERENCE_STEP_S);
        (flown.position_eci_km - transfer.arrival_state.position_eci_km).norm()
    }

    #[test]
    fn corrected_transfer_hits_the_target_under_j2() {
        for (tof_s, phase_rad, direction, revolutions) in [
            (1800.0, 1.48, TransferDirection::ShortWay, 0),
            (4000.0, 3.98, TransferDirection::LongWay, 0),
            (5200.0, 5.28, TransferDirection::LongWay, 0),
            (7400.0, 1.48, TransferDirection::ShortWay, 1),
            (9600.0, 3.98, TransferDirection::LongWay, 1),
            (15_200.0, 3.98, TransferDirection::LongWay, 2),
        ] {
            let guess = two_body(tof_s, phase_rad, direction, revolutions);
            let label = format!("{direction}, {revolutions} rev, {tof_s} s");
            assert!(!guess.feasibility.is_sub_surface(), "{label}");
            assert!(reference_miss_km(&guess) > TWO_BODY_MISS_MIN_KM, "{label}");

            let corrected = correct_for_j2(&guess).unwrap_or_else(|e| panic!("{label}: {e}"));
            let miss_km = reference_miss_km(&corrected);
            assert!(miss_km < ARRIVAL_TOL_KM, "{label}: {miss_km} km");
            assert_eq!(corrected.dynamics, TransferDynamics::J2);
            assert_eq!(corrected.direction, guess.direction);
            assert_eq!(corrected.revolutions, guess.revolutions);
        }
    }

    #[test]
    fn burns_join_the_original_orbits() {
        let arrival = target(4000.0, 3.98);
        let guess = two_body(4000.0, 3.98, TransferDirection::LongWay, 0);
        let corrected = correct_for_j2(&guess).unwrap();

        let before_departure =
            corrected.departure_state.velocity_eci_km_s - corrected.departure_dv_eci_km_s;
        let after_arrival =
            corrected.arrival_state.velocity_eci_km_s + corrected.arrival_dv_eci_km_s;
        assert!((before_departure - far_field_deputy().velocity_eci_km_s).norm() < DV_TOL_KM_S);
        assert!((after_arrival - arrival.velocity_eci_km_s).norm() < DV_TOL_KM_S);
        let total =
            corrected.departure_dv_eci_km_s.norm() + corrected.arrival_dv_eci_km_s.norm();
        assert!((corrected.total_dv_km_s - total).abs() < DV_TOL_KM_S);
    }

    #[test]
    fn densified_arc_follows_the_corrected_trajectory() {
        let corrected =
            correct_for_j2(&two_body(4000.0, 3.98, TransferDirection::LongWay, 0)).unwrap();
        let arc = corrected.densify_arc(40).unwrap();
        for (k, elapsed_s) in [(12, 1200.0), (40, 4000.0)] {
            let reference =
                rk4_j2_propagate(&corrected.departure_state, elapsed_s, REFERENCE_STEP_S);
            let gap_km = (arc[k].position_eci_km - reference.position_eci_km).norm();
            assert!(gap_km < ARRIVAL_TOL_KM, "{elapsed_s} s: {gap_km} km");
        }
    }

    #[test]
    fn reports_an_unreachable_target() {
        // A guess that dives through Earth's center cannot be propagated.
        let guess = two_body(4000.0, 3.98, TransferDirection::LongWay, 0);
        let broken = LambertTransfer {
            departure_state: StateVector {
                velocity_eci_km_s: nalgebra::Vector3::zeros(),
                ..guess.departure_state
            },
            ..guess
        };
        assert!(matches!(
            correct_for_j2(&broken),
            Err(LambertError::J2CorrectionFailed { .. })
        ));
    }
}
