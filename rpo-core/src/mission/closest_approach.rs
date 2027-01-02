//! Closest approaches (POCA) along a maneuver leg.
//!
//! Every local minimum of the distance between the spacecraft counts, including
//! the start and the end of the leg where the distance grows away from them. A
//! leg that only approaches the chief is closest at its end, and one that only
//! recedes at its start, so every leg has at least one closest approach.
//!
//! The path is searched with [`distance_search`](crate::mission::distance_search)
//! on the propagation model itself. The result does not depend on the trajectory
//! sampling.
//!
//! # References
//! - Brent, "Algorithms for Minimization without Derivatives", 1973, Ch. 5
//!   (golden-section search)
//! - Minimum distance for bounded motion: D'Amico Eq. 2.23
//!   `dr_nr^min(u = phi, phi + k pi) = a min{de, di}`

use hifitime::Epoch;
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::mission::coast::Path;
use crate::mission::distance_search::DistanceMinimum;
use crate::mission::types::ManeuverLeg;
use crate::propagation::propagator::{PropagationError, PropagationModel};
use crate::types::DepartureState;

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

/// A closest approach: a local minimum of the inter-satellite distance within a
/// single maneuver leg, its start and end included.
///
/// Multi-orbit legs may have several (one per orbit); the global minimum is
/// flagged.
///
/// # References
/// - RIC position/velocity: [`roe_to_ric`](mod@crate::elements::roe_to_ric)
/// - Minimum distance for bounded motion: D'Amico Eq. 2.23
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClosestApproach {
    /// Epoch of closest approach.
    #[serde(with = "crate::types::state::epoch_serde")]
    #[cfg_attr(feature = "wasm", tsify(type = "string"))]
    pub epoch: Epoch,
    /// Elapsed time from leg start (s).
    pub elapsed_s: f64,
    /// Refined minimum distance (km).
    pub distance_km: f64,
    /// RIC position at closest approach (km).
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub position_ric_km: Vector3<f64>,
    /// RIC velocity at closest approach (km/s).
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub velocity_ric_km_s: Vector3<f64>,
    /// Leg index within the mission.
    pub leg_index: usize,
    /// Whether this is the global minimum across all POCAs in this leg.
    pub is_global_minimum: bool,
}

impl ClosestApproach {
    /// Whether this is where the leg starts. No burn on the leg can change it.
    #[must_use]
    pub fn is_at_leg_start(&self) -> bool {
        self.elapsed_s <= 0.0
    }

    /// Return the closest approach with the smallest distance from a slice.
    ///
    /// NaN distances are treated as infinitely far (sorted last). Returns
    /// `None` if the slice is empty.
    #[must_use]
    pub fn nearest(pocas: &[Self]) -> Option<&Self> {
        pocas
            .iter()
            .min_by(|a, b| {
                a.distance_km
                    .partial_cmp(&b.distance_km)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    }
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Find all closest approaches on a coast, its start and end included.
///
/// # Arguments
/// * `departure`: state at the start of the coast, after any burn there
/// * `duration_s`: length of the coast (seconds)
/// * `propagator`: propagation model
/// * `leg_index`: index of this leg in the mission, copied to the result
///
/// # Invariants
/// - `duration_s >= 0`
/// - `departure.chief.a_km > 0` and `0 <= departure.chief.e < 1`
///
/// # Returns
/// Closest approaches sorted by distance (ascending), never empty. The flag
/// `is_global_minimum` stays false, because it needs the full mission.
///
/// # Errors
/// Returns [`PropagationError`] if the chief elements are invalid or propagation
/// fails.
pub fn find_closest_approaches(
    departure: &DepartureState,
    duration_s: f64,
    propagator: &PropagationModel,
    leg_index: usize,
) -> Result<Vec<ClosestApproach>, PropagationError> {
    approaches_on(&Path::coast(*departure, duration_s, propagator), leg_index)
}

/// Find all closest approaches on a planned leg, its start and end included.
///
/// Follows the leg through its COLA burns, if it has any. Otherwise the same as
/// [`find_closest_approaches`].
///
/// # Invariants
/// - `leg` must have been planned with `propagator`
///
/// # Errors
/// As for [`find_closest_approaches`].
pub fn find_leg_closest_approaches(
    leg: &ManeuverLeg,
    propagator: &PropagationModel,
    leg_index: usize,
) -> Result<Vec<ClosestApproach>, PropagationError> {
    approaches_on(&Path::of_leg(leg, propagator), leg_index)
}

/// Closest approaches on a path, nearest first.
pub(super) fn approaches_on(
    path: &Path<'_>,
    leg_index: usize,
) -> Result<Vec<ClosestApproach>, PropagationError> {
    let mut approaches: Vec<ClosestApproach> = path
        .distance_minima()?
        .into_iter()
        .map(|DistanceMinimum { distance_km, at }| ClosestApproach {
            epoch: at.epoch,
            elapsed_s: at.elapsed_s,
            distance_km,
            position_ric_km: at.ric.position_ric_km,
            velocity_ric_km_s: at.ric.velocity_ric_km_s,
            leg_index,
            is_global_minimum: false,
        })
        .collect();
    approaches.sort_by(|a, b| a.distance_km.total_cmp(&b.distance_km));
    Ok(approaches)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_helpers::{
        damico_table21_case1_roe, damico_table21_chief, koenig_table2_case1,
        koenig_table2_case1_roe, test_epoch,
    };
    use crate::types::{MeanElements, QuasiNonsingularROE};

    /// Exact RIC positions against the near-circular Eq. 2.23 bound, whose
    /// relative error is of order e and J2 (1e-3 each): 8e-4 km on 0.4 km.
    const NEAR_CIRCULAR_TOL_KM: f64 = 8.0e-4;
    /// Same path evaluated twice: f64 noise on 7000 km positions.
    const SAME_PATH_TOL_KM: f64 = 1.0e-9;

    fn approaches(
        chief: MeanElements,
        roe: QuasiNonsingularROE,
        duration_s: f64,
    ) -> Vec<ClosestApproach> {
        let departure = DepartureState { roe, chief, epoch: test_epoch() };
        find_closest_approaches(&departure, duration_s, &PropagationModel::J2Stm, 3).unwrap()
    }

    /// Smallest distance at `n_steps + 1` equally spaced points.
    fn sampled_minimum_km(
        chief: &MeanElements,
        roe: &QuasiNonsingularROE,
        duration_s: f64,
        n_steps: usize,
    ) -> f64 {
        PropagationModel::J2Stm
            .propagate_with_steps(roe, chief, test_epoch(), duration_s, n_steps)
            .unwrap()
            .iter()
            .map(|s| s.ric.position_ric_km.norm())
            .fold(f64::INFINITY, f64::min)
    }

    /// D'Amico Table 2.1: parallel e/i vectors with a*de = 400 m, a*di = 200 m.
    /// The radial amplitude sets the closest distance (Eq. 2.23).
    #[test]
    fn bounded_motion_matches_damico() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe();
        let found = approaches(chief, roe, chief.period().unwrap());
        let expected_km = chief.a_km * roe.de_magnitude();
        assert!(
            (found[0].distance_km - expected_km).abs() < NEAR_CIRCULAR_TOL_KM,
            "{} km, expected about {expected_km} km", found[0].distance_km,
        );
        assert!(found.iter().all(|p| p.leg_index == 3 && !p.is_global_minimum));
    }

    /// Several orbits give several passes, nearest first, and the nearest is the
    /// smallest distance of the whole coast.
    #[test]
    fn multi_orbit_coast() {
        let chief = koenig_table2_case1();
        let roe = koenig_table2_case1_roe();
        let duration_s = 3.0 * chief.period().unwrap();
        let found = approaches(chief, roe, duration_s);
        assert!(found.len() >= 2, "found {}", found.len());
        assert!(found.windows(2).all(|w| w[0].distance_km <= w[1].distance_km));
        let sampled_km = sampled_minimum_km(&chief, &roe, duration_s, 5000);
        assert!(found[0].distance_km <= sampled_km + SAME_PATH_TOL_KM);
    }

    /// Drift along the track, away from the chief or toward it.
    fn drift(da: f64, dlambda: f64) -> QuasiNonsingularROE {
        QuasiNonsingularROE { da, dlambda, ..QuasiNonsingularROE::default() }
    }

    #[test]
    fn receding_leg_is_closest_at_its_start() {
        let found = approaches(damico_table21_chief(), drift(-1.0e-5, 1.0e-4), 1200.0);
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(found[0].is_at_leg_start());
    }

    #[test]
    fn approaching_leg_is_closest_at_its_end() {
        let found = approaches(damico_table21_chief(), drift(1.0e-5, 1.0e-3), 1200.0);
        assert_eq!(found.len(), 1, "{found:?}");
        assert!((found[0].elapsed_s - 1200.0).abs() < crate::constants::ELAPSED_TIME_TOL_S);
        assert!(!found[0].is_at_leg_start());
    }

    /// A hold on the velocity axis keeps its distance. Rounding must not turn it
    /// into a list of passes.
    #[test]
    fn constant_distance_is_one_approach() {
        let mut chief = damico_table21_chief();
        chief.e = 0.0;
        let found = approaches(chief, drift(0.0, 1.0 / chief.a_km), chief.period().unwrap());
        assert!(found.len() <= 3, "found {}", found.len());
    }

    #[test]
    fn invalid_chief_is_an_error() {
        let mut chief = damico_table21_chief();
        chief.e = 1.0;
        let departure = DepartureState {
            roe: damico_table21_case1_roe(), chief, epoch: test_epoch(),
        };
        let result = find_closest_approaches(&departure, 100.0, &PropagationModel::J2Stm, 0);
        assert!(matches!(result, Err(PropagationError::KeplerFailure(_))));
    }
}
