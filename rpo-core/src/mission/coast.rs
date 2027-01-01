//! A coast between two maneuvers as a continuous path.
//!
//! Distances along a coast are searched on the closed-form propagation model,
//! not read at trajectory samples, so they do not depend on any sampling. Safety
//! metrics, closest approaches and collision avoidance all use this path.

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
            scan_steps(&self.departure.chief, self.duration_s)?,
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

/// Number of scan steps that keeps the chief within [`MAX_SCAN_ARC_RAD`] per
/// step, at the angular rate of its perigee `n (1 + e)^2 / (1 - e^2)^(3/2)`.
fn scan_steps(chief: &MeanElements, duration_s: f64) -> Result<usize, PropagationError> {
    chief.validate()?;
    let perigee_rate_rad_s =
        chief.mean_motion()? * (1.0 + chief.e).powi(2) / (1.0 - chief.e * chief.e).powf(1.5);
    let steps = (perigee_rate_rad_s * duration_s / MAX_SCAN_ARC_RAD).ceil().max(1.0);
    // f64 -> usize: positive whole number; the cast saturates, and propagation
    // rejects step counts above u32::MAX.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    Ok(steps as usize)
}
