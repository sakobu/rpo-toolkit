//! The planned motion of the deputy as a continuous path.
//!
//! Distances along the path are searched on the closed-form propagation model,
//! not read at trajectory samples, so they do not depend on any sampling. Safety
//! metrics, closest approaches and collision avoidance all use this path.

use num_traits::ToPrimitive;

use crate::mission::distance_search::{find_distance_minima, DistanceMinimum, MAX_SCAN_ARC_RAD};
use crate::mission::types::{LegSegment, ManeuverLeg};
use crate::propagation::propagator::{PropagatedState, PropagationError, PropagationModel};
use crate::types::{DepartureState, MeanElements};

/// One coast without maneuvers.
#[derive(Clone, Copy)]
struct Arc {
    /// State at the start of the arc, after any burn there.
    departure: DepartureState,
    /// Time from the start of the path (s).
    start_s: f64,
    /// Length of the arc (s), not negative.
    duration_s: f64,
}

/// The path of the deputy between two points in time: one coast, or several with
/// a burn between them.
///
/// The position is continuous. The velocity jumps at the burns.
pub(crate) struct Path<'a> {
    first: Arc,
    /// Each starts where the one before it ends.
    later: Vec<Arc>,
    /// Model that defines the path.
    propagator: &'a PropagationModel,
}

impl<'a> Path<'a> {
    /// A coast without maneuvers.
    pub(crate) fn coast(
        departure: DepartureState,
        duration_s: f64,
        propagator: &'a PropagationModel,
    ) -> Self {
        Self {
            first: Arc { departure, start_s: 0.0, duration_s },
            later: Vec::new(),
            propagator,
        }
    }

    /// The path of a planned leg, through its COLA burns if it has any.
    pub(crate) fn of_leg(leg: &ManeuverLeg, propagator: &'a PropagationModel) -> Self {
        let arc = |segment: &LegSegment| Arc {
            departure: segment.coast,
            start_s: segment.start_s,
            duration_s: segment.duration_s,
        };
        Self {
            first: arc(&leg.departure_segment()),
            later: leg
                .cola
                .iter()
                .flat_map(|cola| [arc(&cola.avoidance), arc(&cola.rejoin)])
                .collect(),
            propagator,
        }
    }

    /// Model that defines the path.
    pub(crate) fn propagator(&self) -> &'a PropagationModel {
        self.propagator
    }

    fn arcs(&self) -> impl DoubleEndedIterator<Item = &Arc> {
        std::iter::once(&self.first).chain(&self.later)
    }

    /// State at a time from the start of the path (s). At a burn this is the
    /// state after it.
    pub(crate) fn state_at(&self, elapsed_s: f64) -> Result<PropagatedState, PropagationError> {
        let arc = self
            .later
            .iter()
            .rfind(|arc| arc.start_s <= elapsed_s)
            .unwrap_or(&self.first);
        let state = self.propagator.propagate(
            &arc.departure.roe,
            &arc.departure.chief,
            arc.departure.epoch,
            elapsed_s - arc.start_s,
        )?;
        Ok(PropagatedState { elapsed_s, ..state })
    }

    /// States close enough together to search the path between them, both ends
    /// included, with their times from the start of the path (s).
    pub(crate) fn scan(&self) -> Result<Vec<(f64, PropagatedState)>, PropagationError> {
        let states = self.sample_arcs(|arc| {
            // u32 -> usize: always safe (usize >= 32 bits)
            Ok(scan_steps(&arc.departure.chief, arc.duration_s, MAX_SCAN_ARC_RAD)? as usize)
        })?;
        Ok(states.into_iter().map(|state| (state.elapsed_s, state)).collect())
    }

    /// States at most `1 / n_steps` of the path apart, both ends and every burn
    /// included. One coast gives exactly `n_steps + 1` states, and each burn adds
    /// at most one more.
    pub(crate) fn sample(&self, n_steps: usize) -> Result<Vec<PropagatedState>, PropagationError> {
        if self.later.is_empty() {
            return self.sample_arcs(|_| Ok(n_steps));
        }
        let steps =
            u32::try_from(n_steps).map_err(|_| PropagationError::StepCountOverflow { n_steps })?;
        if steps == 0 {
            return Err(PropagationError::ZeroSteps);
        }
        let total_s: f64 = self.arcs().map(|arc| arc.duration_s).sum();
        self.sample_arcs(|arc| {
            (f64::from(steps) * arc.duration_s / total_s)
                .ceil()
                .max(1.0)
                .to_usize()
                .ok_or(PropagationError::CoastTooLong { duration_s: arc.duration_s })
        })
    }

    /// Evenly spaced states on each arc. Where two arcs meet only the state after
    /// the burn is kept, so the times increase strictly.
    fn sample_arcs(
        &self,
        steps_on: impl Fn(&Arc) -> Result<usize, PropagationError>,
    ) -> Result<Vec<PropagatedState>, PropagationError> {
        let mut states: Vec<PropagatedState> = Vec::new();
        for arc in self.arcs() {
            states.pop();
            let on_arc = self.propagator.propagate_with_steps(
                &arc.departure.roe,
                &arc.departure.chief,
                arc.departure.epoch,
                arc.duration_s,
                steps_on(arc)?,
            )?;
            states.extend(on_arc.into_iter().map(|state| PropagatedState {
                elapsed_s: arc.start_s + state.elapsed_s,
                ..state
            }));
        }
        Ok(states)
    }

    /// Every local minimum of the 3D distance over the path, in time order. The
    /// ends count where the distance grows away from them.
    pub(crate) fn distance_minima(
        &self,
    ) -> Result<Vec<DistanceMinimum<PropagatedState>>, PropagationError> {
        find_distance_minima(&self.scan()?, |t| self.state_at(t), |s| Ok(distance_3d_km(s)))
    }

    /// Smallest 3D distance over the path (km).
    pub(crate) fn min_distance_km(&self) -> Result<f64, PropagationError> {
        let minima = self.distance_minima()?;
        Ok(minima.iter().map(|m| m.distance_km).fold(f64::INFINITY, f64::min))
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
