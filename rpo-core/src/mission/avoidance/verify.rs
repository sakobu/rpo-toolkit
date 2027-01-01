//! Post-avoidance verification via re-propagation.
//!
//! After an avoidance maneuver is designed analytically, this module
//! verifies the actual post-maneuver POCA by propagating the corrected
//! trajectory and finding the minimum distance. This closes the loop on
//! linearization error in the distance-ratio scaling.

use nalgebra::Vector3;

use crate::elements::gve::apply_maneuver;
use crate::mission::coast::Coast;
use crate::types::DepartureState;

use super::types::AvoidanceError;

/// Closest distance on the rest of the leg after an avoidance burn (km).
///
/// Covers the whole path from the burn to the end of the leg, both included. The
/// caller picks a burn that comes before the first pass it has to prevent.
///
/// # Arguments
/// * `leg`: coast the burn interrupts
/// * `dv_ric_km_s`: avoidance delta-v in RIC frame (km/s)
/// * `burn_elapsed_s`: burn time from leg departure (seconds)
///
/// # Invariants
/// - `0 <= burn_elapsed_s <= leg.duration_s`
///
/// # Errors
/// Returns [`AvoidanceError`] if propagation or the burn fails.
pub(super) fn verify_avoidance(
    leg: &Coast,
    dv_ric_km_s: &Vector3<f64>,
    burn_elapsed_s: f64,
) -> Result<f64, AvoidanceError> {
    let at_burn = leg.state_at(burn_elapsed_s)?;
    let after_burn = Coast {
        departure: DepartureState {
            roe: apply_maneuver(&at_burn.roe, dv_ric_km_s, &at_burn.chief_mean)?,
            chief: at_burn.chief_mean,
            epoch: at_burn.epoch,
        },
        duration_s: leg.duration_s - burn_elapsed_s,
        propagator: leg.propagator,
    };
    Ok(after_burn
        .distance_minima()?
        .iter()
        .map(|m| m.distance_km)
        .fold(f64::INFINITY, f64::min))
}

#[cfg(test)]
mod tests {
    // Tests intentionally mirror D'Amico paper symbols (δe/δi components)
    // for equation traceability; renaming to satisfy `similar_names` would
    // break the paper-to-code mapping required by Codebase Published-method
    // fidelity and Traceability rules.
    #![allow(clippy::similar_names)]

    use super::*;
    use crate::mission::avoidance::solve::solve_inplane_eccentricity_only;
    use crate::mission::closest_approach::ClosestApproach;
    use crate::test_helpers::{damico_table21_chief, damico_table21_case1_roe, test_epoch};
    use crate::propagation::propagator::PropagationModel;
    use crate::types::QuasiNonsingularROE;

    /// Near-circular sizing against the exact burn (dimensionless). The sizing
    /// uses D'Amico Eq. 2.38, whose relative error is of order `e` and J2 (1e-3
    /// each). On the 5.7e-5 change of this test that allows 1e-7.
    const NEAR_CIRCULAR_BURN_TOL: f64 = 1e-7;

    #[test]
    fn gve_roundtrip_avoidance_dv() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe();
        let n = chief.mean_motion().unwrap();
        let a = chief.a_km;

        // Compute in-plane correction
        let scale = 2.0; // double the separation
        let delta_dex = roe.dex * (scale - 1.0);
        let delta_dey = roe.dey * (scale - 1.0);

        let (dv, u_m) = solve_inplane_eccentricity_only(delta_dex, delta_dey, n, a).unwrap();

        // Build chief at burn location
        let mut chief_at_burn = chief;
        chief_at_burn.aop_rad = 0.0;
        chief_at_burn.mean_anomaly_rad = u_m;

        // Apply the burn exactly
        let post_roe = apply_maneuver(&roe, &dv, &chief_at_burn).unwrap();
        let actual_delta = post_roe.to_vector() - roe.to_vector();

        // The eccentricity components should match expected changes
        // Note: radial impulse also changes dlambda (B[1,0] = -2/(na))
        // so we only check dex, dey here
        assert!(
            (actual_delta[2] - delta_dex).abs() < NEAR_CIRCULAR_BURN_TOL,
            "dex change: actual = {}, expected = {delta_dex}",
            actual_delta[2]
        );
        assert!(
            (actual_delta[3] - delta_dey).abs() < NEAR_CIRCULAR_BURN_TOL,
            "dey change: actual = {}, expected = {delta_dey}",
            actual_delta[3]
        );
    }

    #[test]
    fn degenerate_geometry_returns_error() {
        let chief = damico_table21_chief();
        let roe = QuasiNonsingularROE::default(); // all zeros
        let epoch = test_epoch();
        let model = PropagationModel::J2Stm;
        let tof_s = chief.period().unwrap();

        // Fabricate a fake close POCA
        let poca = ClosestApproach {
            epoch,
            elapsed_s: 100.0,
            distance_km: 0.05,
            position_ric_km: Vector3::new(0.03, 0.02, 0.01),
            velocity_ric_km_s: Vector3::new(0.0, 0.0, 0.0),
            leg_index: 0,
            is_global_minimum: true,
        };

        let config = super::super::types::ColaConfig {
            target_distance_km: 0.5,
            max_dv_km_s: 1.0,
        };

        let result = super::super::solve::compute_avoidance(
            &poca, &roe, &chief, epoch, tof_s, &model, &config,
        );
        assert!(
            matches!(result, Err(AvoidanceError::DegenerateGeometry { .. })),
            "zero ROE should return DegenerateGeometry, got {result:?}"
        );
    }

    #[test]
    fn newton_nonconvergence_error_path() {
        let chief = damico_table21_chief();
        let a = chief.a_km;
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.200 / a,
            dey: 0.200 / a,
            dix: 0.200 / a,
            diy: 0.200 / a,
        };
        let epoch = test_epoch();
        let model = PropagationModel::J2Stm;
        let tof_s = chief.period().unwrap();

        // Fabricate POCA requiring large correction
        let poca = ClosestApproach {
            epoch,
            elapsed_s: 100.0,
            distance_km: 0.001,
            position_ric_km: Vector3::new(0.0005, 0.0002, 0.0005),
            velocity_ric_km_s: Vector3::zeros(),
            leg_index: 0,
            is_global_minimum: true,
        };

        // Set budget that is just barely insufficient for the huge target
        let config = super::super::types::ColaConfig {
            target_distance_km: 100.0,
            max_dv_km_s: 1e-6,
        };

        let result = super::super::solve::compute_avoidance(
            &poca, &roe, &chief, epoch, tof_s, &model, &config,
        );
        assert!(
            matches!(
                result,
                Err(AvoidanceError::ExceedsBudget { .. } | AvoidanceError::NoConvergence { ..
})
            ),
            "should fail with ExceedsBudget or NoConvergence, got {result:?}"
        );
    }
}
