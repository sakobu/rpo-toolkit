//! Burns of a planned mission and their Δv.
//!
//! The planner solves each leg on its own, as a departure and an arrival burn.
//! At a waypoint the arrival burn of one leg and the departure burn of the next
//! happen at the same instant, so the spacecraft fires once, with their vector
//! sum. The Δv of a mission is the sum of the magnitudes of these firings, as in
//! D'Amico Eqs. 2.45 and 2.52: one |δv| per pulse, one pulse per location.

use crate::mission::types::{Maneuver, ManeuverLeg};

/// Add up the burns that happen at the same epoch.
///
/// # Invariants
/// - `burns` are in time order
/// - burns at the same epoch are given in the same RIC frame
#[must_use]
pub fn combine_burns(burns: impl IntoIterator<Item = Maneuver>) -> Vec<Maneuver> {
    burns.into_iter().fold(Vec::new(), |mut combined, burn| {
        match combined.last_mut() {
            Some(last) if last.epoch == burn.epoch => last.dv_ric_km_s += burn.dv_ric_km_s,
            _ => combined.push(burn),
        }
        combined
    })
}

/// Every burn flown on `legs`, one per epoch: the departure, each waypoint, the
/// COLA and rejoin burns between them and the final arrival.
///
/// # Invariants
/// - `legs` are in flight order
#[must_use]
pub fn mission_burns(legs: &[ManeuverLeg]) -> Vec<Maneuver> {
    combine_burns(
        legs.iter()
            .flat_map(|leg| {
                let on_leg = leg.segments().into_iter().map(|segment| segment.burn);
                on_leg.chain(std::iter::once(leg.arrival_maneuver))
            }),
    )
}

/// Sum of the burn magnitudes (km/s). Burns at the same epoch must already be
/// combined, see [`combine_burns`].
#[must_use]
pub fn total_dv_km_s(burns: &[Maneuver]) -> f64 {
    burns.iter().map(|burn| burn.dv_ric_km_s.norm()).sum()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_helpers::test_epoch;
    use hifitime::Duration;
    use nalgebra::Vector3;

    /// Rounding of sums and norms of a few mm/s, in km/s.
    const DV_TOL_KM_S: f64 = 1e-18;

    fn burn(at_s: f64, dv_ric_km_s: [f64; 3]) -> Maneuver {
        Maneuver {
            dv_ric_km_s: Vector3::from(dv_ric_km_s),
            epoch: test_epoch() + Duration::from_seconds(at_s),
        }
    }

    #[test]
    fn opposite_burns_at_one_epoch_cancel() {
        let combined = combine_burns([burn(0.0, [0.0, 2e-6, 0.0]), burn(0.0, [0.0, -2e-6, 0.0])]);
        assert_eq!(combined.len(), 1);
        assert!(total_dv_km_s(&combined) < DV_TOL_KM_S);
    }

    /// 3 mm/s radial and 4 mm/s in-track fired together cost 5 mm/s, not 7.
    #[test]
    fn perpendicular_burns_at_one_epoch_add_as_vectors() {
        let combined = combine_burns([burn(0.0, [3e-6, 0.0, 0.0]), burn(0.0, [0.0, 4e-6, 0.0])]);
        assert!((total_dv_km_s(&combined) - 5e-6).abs() < DV_TOL_KM_S);
    }

    /// The pair of D'Amico Eq. 2.51 is half a revolution apart: both pulses count.
    #[test]
    fn opposite_burns_at_different_epochs_both_count() {
        let pair = combine_burns([
            burn(0.0, [0.0, 1e-6, 0.0]),
            burn(2_800.0, [0.0, -1e-6, 0.0]),
        ]);
        assert_eq!(pair.len(), 2);
        assert!((total_dv_km_s(&pair) - 2e-6).abs() < DV_TOL_KM_S);
    }

    #[test]
    fn no_burns_cost_nothing() {
        assert!(combine_burns([]).is_empty());
        assert!(mission_burns(&[]).is_empty());
    }
}
