//! Safety metrics of a mission flown in full physics.

use rpo_core::mission::safety::analyze_trajectory_safety;
use rpo_core::mission::types::SafetyMetrics;
use rpo_core::propagation::propagator::PropagatedState;

use super::closest_distance::closest_distances;
use super::errors::NyxBridgeError;
use super::propagate::{build_nyx_safety_states, ChiefDeputySnapshot, TimedState};

/// Samples of a flown mission for safety analysis.
#[derive(Default)]
pub(crate) struct FlownSafetySamples {
    /// Requested samples of all legs, without the start of each leg. Each start
    /// is the end of the leg before, or the start of the mission.
    reported: Vec<ChiefDeputySnapshot>,
    /// Every sample flown, per leg.
    legs: Vec<Vec<ChiefDeputySnapshot>>,
}

impl FlownSafetySamples {
    /// Add the next leg. `reported` says for each snapshot whether it is one of
    /// the requested samples. The others only serve to find the closest
    /// distance between those.
    pub(crate) fn push_leg(&mut self, snapshots: Vec<ChiefDeputySnapshot>, reported: &[bool]) {
        self.reported.extend(
            snapshots
                .iter()
                .zip(reported)
                .skip(1)
                .filter(|(_, reported)| **reported)
                .map(|(snapshot, _)| snapshot.clone()),
        );
        self.legs.push(snapshots);
    }

    /// Relative states at the requested samples.
    ///
    /// # Errors
    /// Returns [`NyxBridgeError::Conversion`] if element extraction fails.
    pub(crate) fn reported_states(&self) -> Result<Vec<PropagatedState>, NyxBridgeError> {
        build_nyx_safety_states(&self.reported)
    }

    /// Safety metrics of the mission.
    ///
    /// Distances are the closest on the whole path, between samples as well.
    /// Passive safety is an orbit-averaged bound that varies slowly, so it comes
    /// from `reported_states`, see [`Self::reported_states`].
    ///
    /// # Errors
    /// - [`NyxBridgeError::EmptyResult`] without samples.
    /// - [`NyxBridgeError::DcmFailure`] if a chief state has no RIC frame.
    pub(crate) fn metrics(
        &self,
        reported_states: &[PropagatedState],
    ) -> Result<SafetyMetrics, NyxBridgeError> {
        let sampled =
            analyze_trajectory_safety(reported_states).map_err(|_| NyxBridgeError::EmptyResult)?;
        Ok(SafetyMetrics {
            operational: closest_distances(&self.legs)?.ok_or(NyxBridgeError::EmptyResult)?,
            ..sampled
        })
    }
}

/// Pair chief and deputy samples of one leg, timed from mission start.
pub(crate) fn pair_samples(
    chief: &[TimedState],
    deputy: &[TimedState],
    leg_start_s: f64,
) -> Vec<ChiefDeputySnapshot> {
    chief
        .iter()
        .zip(deputy)
        .map(|(c, d)| ChiefDeputySnapshot {
            elapsed_s: leg_start_s + c.elapsed_s,
            chief: c.state,
            deputy: d.state,
        })
        .collect()
}
