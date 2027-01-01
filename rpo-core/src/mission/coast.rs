//! A coast between two maneuvers as a continuous path.
//!
//! Distances along a coast are searched on the closed-form propagation model,
//! not read at trajectory samples, so they do not depend on any sampling. Safety
//! metrics, closest approaches and collision avoidance all use this path.

use num_traits::ToPrimitive;

use crate::mission::distance_search::{find_distance_minima, DistanceMinimum, MAX_SCAN_ARC_RAD};
use crate::propagation::propagator::{PropagatedState, PropagationError, PropagationModel};
use crate::types::{DepartureState, MeanElements};

/// A coast without maneuvers, starting at `departure`.
pub(crate) struct Coast<'a> {
    /// State at the start of the coast, after any burn there.
    pub(crate) departure: DepartureState,
    /// Length of the coast (s), not negative.
    pub(crate) duration_s: f64,
    /// Model that defines the path.
    pub(crate) propagator: &'a PropagationModel,
}

impl Coast<'_> {
    /// State at a time from the start of the coast (s).
    pub(crate) fn state_at(&self, elapsed_s: f64) -> Result<PropagatedState, PropagationError> {
        self.propagator.propagate(
            &self.departure.roe,
            &self.departure.chief,
            self.departure.epoch,
            elapsed_s,
        )
    }

    /// States close enough together to search the path between them, both ends
    /// included, with their times from the start of the coast (s).
    pub(crate) fn scan(&self) -> Result<Vec<(f64, PropagatedState)>, PropagationError> {
        let states = self.propagator.propagate_with_steps(
            &self.departure.roe,
            &self.departure.chief,
            self.departure.epoch,
            self.duration_s,
            // u32 -> usize: always safe (usize >= 32 bits)
            scan_steps(&self.departure.chief, self.duration_s, MAX_SCAN_ARC_RAD)? as usize,
        )?;
        Ok(states.into_iter().map(|state| (state.elapsed_s, state)).collect())
    }

    /// Every local minimum of the 3D distance over the coast, in time order. The
    /// ends count where the distance grows away from them.
    pub(crate) fn distance_minima(
        &self,
    ) -> Result<Vec<DistanceMinimum<PropagatedState>>, PropagationError> {
        find_distance_minima(&self.scan()?, |t| self.state_at(t), |s| Ok(distance_3d_km(s)))
    }
}

/// Distance between the spacecraft (km).
pub(crate) fn distance_3d_km(state: &PropagatedState) -> f64 {
    state.ric.position_ric_km.norm()
}

/// Distance in the radial/cross-track plane (km).
pub(crate) fn distance_rc_km(state: &PropagatedState) -> f64 {
    state.ric.position_ric_km.x.hypot(state.ric.position_ric_km.z)
}

/// Number of scan steps that keeps the chief within `max_arc_rad` per step, at
/// the angular rate of its perigee `n (1 + e)^2 / (1 - e^2)^(3/2)`.
pub(crate) fn scan_steps(
    chief: &MeanElements,
    duration_s: f64,
    max_arc_rad: f64,
) -> Result<u32, PropagationError> {
    chief.validate()?;
    let perigee_rate_rad_s =
        chief.mean_motion()? * (1.0 + chief.e).powi(2) / (1.0 - chief.e * chief.e).powf(1.5);
    (perigee_rate_rad_s * duration_s / max_arc_rad)
        .ceil()
        .max(1.0)
        .to_u32()
        .ok_or(PropagationError::CoastTooLong { duration_s })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_helpers::iss_like_elements;

    #[test]
    fn scan_steps_round_up_to_the_allowed_arc() {
        let chief = iss_like_elements();
        let orbit_s = chief.period().unwrap();
        let steps = scan_steps(&chief, orbit_s, MAX_SCAN_ARC_RAD).unwrap();
        // One circular orbit is 2 pi / MAX_SCAN_ARC_RAD = 628.3 steps, and the
        // perigee rate at e = 1e-4 adds 0.02 percent.
        assert_eq!(steps, 629);
        assert_eq!(scan_steps(&chief, 0.0, MAX_SCAN_ARC_RAD).unwrap(), 1);
    }

    #[test]
    fn a_coast_too_long_to_scan_is_an_error() {
        let result = scan_steps(&iss_like_elements(), 1e20, MAX_SCAN_ARC_RAD);
        assert!(matches!(result, Err(PropagationError::CoastTooLong { .. })), "{result:?}");
    }
}
