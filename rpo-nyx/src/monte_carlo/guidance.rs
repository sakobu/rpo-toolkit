//! What commands the burns of a Monte Carlo sample.
//!
//! Open loop flies the nominal burns. Closed loop re-plans: the deputy takes a
//! navigation fix at the start and at each waypoint and computes its burns from
//! that state instead of the true one.
//!
//! # Assumptions of the closed loop
//! - Each fix has an independent error, drawn from `dispersions.navigation`. A
//!   real filter has errors that are correlated in time, but waypoints are
//!   usually an orbit or more apart.
//! - The error is in the state relative to the chief. The orbit of the chief is
//!   known exactly.
//! - The planner keeps the model of the nominal plan (J2, or J2 with drag) and
//!   does not know the dispersed spacecraft properties or the burn errors.
//! - Waypoints and flight times stay those of the nominal plan. There are no
//!   corrections between waypoints, except that a COLA takes one more fix before
//!   its rejoin burn, which has to find the way back to the waypoint.
//! - A COLA is re-planned on the legs where the nominal plan has one, and left out
//!   if the new path is clear without it. Other legs get none.

use nalgebra::Vector3;
use rand::Rng;
use rand_chacha::ChaCha20Rng;

use rpo_core::elements::eci_ric_dcm::eci_to_ric_relative;
use rpo_core::elements::mean_osculating::state_to_mean;
use rpo_core::elements::roe::compute_roe;
use rpo_core::mission::avoidance::apply_cola;
use rpo_core::mission::config::TargetingConfig;
use rpo_core::mission::errors::MissionError;
use rpo_core::mission::monte_carlo::StateDispersion;
use rpo_core::mission::targeting::solve_leg;
use rpo_core::mission::types::{LegSegment, ManeuverLeg};
use rpo_core::propagation::propagator::PropagationModel;
use rpo_core::types::{DepartureState, StateVector};

use crate::nyx_bridge::apply_impulse;

use super::sampling::add_ric_error;
use super::types::MonteCarloInput;
use super::MonteCarloError;

/// Source of the commanded burns.
pub(super) enum Guidance<'a, R = ChaCha20Rng> {
    /// The burns of the nominal plan.
    OpenLoop,
    /// Burns computed in flight.
    ClosedLoop(Replanner<'a, R>),
}

impl<R: Rng> Guidance<'_, R> {
    /// The burns of a leg up to its waypoint, each with the coast after it: the
    /// departure burn, and the two of a COLA if the leg flies one.
    pub(super) fn segments(
        &mut self,
        leg: &ManeuverLeg,
        leg_index: usize,
        chief: &StateVector,
    ) -> Vec<LegSegment> {
        match self {
            Self::OpenLoop => leg.segments(),
            Self::ClosedLoop(replanner) => replanner.segments(leg, leg_index, chief),
        }
    }

    /// Burn that leads back to the waypoint after a COLA burn (km/s, RIC).
    ///
    /// # Errors
    /// As for [`Replanner::rejoin_dv`].
    pub(super) fn rejoin_dv(
        &mut self,
        leg: &ManeuverLeg,
        rejoin: &LegSegment,
        chief: &StateVector,
        true_deputy: &StateVector,
    ) -> Result<Vector3<f64>, MonteCarloError> {
        match self {
            Self::OpenLoop => Ok(rejoin.burn.dv_ric_km_s),
            Self::ClosedLoop(replanner) => replanner.rejoin_dv(leg, rejoin, chief, true_deputy),
        }
    }

    /// Burn at the waypoint that ends a leg (km/s, RIC).
    ///
    /// # Errors
    /// As for [`Replanner::arrival_dv`].
    pub(super) fn arrival_dv(
        &mut self,
        leg: &ManeuverLeg,
        chief: &StateVector,
        true_deputy: &StateVector,
    ) -> Result<Vector3<f64>, MonteCarloError> {
        match self {
            Self::OpenLoop => Ok(leg.arrival_maneuver.dv_ric_km_s),
            Self::ClosedLoop(replanner) => replanner.arrival_dv(leg, chief, true_deputy),
        }
    }

    /// Whether every re-plan found a burn. Always true open loop.
    pub(super) const fn converged(&self) -> bool {
        match self {
            Self::OpenLoop => true,
            Self::ClosedLoop(replanner) => replanner.converged,
        }
    }
}

/// Plans each burn from the latest navigation fix.
pub(super) struct Replanner<'a, R> {
    navigation: Option<&'a StateDispersion>,
    nominal_legs: &'a [ManeuverLeg],
    targeting: &'a TargetingConfig,
    propagator: &'a PropagationModel,
    rng: R,
    /// Where the deputy believes it is.
    estimate: StateVector,
    converged: bool,
}

impl<'a, R: Rng> Replanner<'a, R> {
    /// Take the first fix, at mission start.
    ///
    /// # Errors
    /// As for [`add_ric_error`].
    pub(super) fn start(
        input: &MonteCarloInput<'a>,
        true_deputy: &StateVector,
        mut rng: R,
    ) -> Result<Self, MonteCarloError> {
        let navigation = input.config.dispersions.navigation.as_ref();
        let estimate = add_ric_error(input.initial_chief, true_deputy, navigation, &mut rng)?;
        Ok(Self {
            navigation,
            nominal_legs: &input.nominal_mission.legs,
            targeting: &input.mission_config.targeting,
            propagator: input.propagator,
            rng,
            estimate,
            converged: true,
        })
    }

    /// Solve the leg again from the estimate: the same waypoint in the same flight
    /// time, and a COLA with the same target if the nominal leg has one and the new
    /// path passes too close. What the COLA costs at the waypoint is weighed with the
    /// nominal departure burn of the next leg.
    ///
    /// If the solver finds no burns, the nominal ones are flown and the sample is
    /// marked. Those are also the burns an earlier re-plan would have stored for
    /// this leg, because every plan goes through the same waypoints.
    fn segments(
        &mut self,
        leg: &ManeuverLeg,
        leg_index: usize,
        chief: &StateVector,
    ) -> Vec<LegSegment> {
        let next_dv = self
            .nominal_legs
            .get(leg_index + 1)
            .map_or_else(Vector3::zeros, |next| next.departure_maneuver.dv_ric_km_s);
        let replanned = solve_from(
            chief,
            &self.estimate,
            leg,
            leg.tof_s,
            self.targeting,
            self.propagator,
        )
        .and_then(|replanned| {
            let Some(cola) = leg.cola else { return Ok(replanned) };
            apply_cola(
                &replanned,
                leg_index,
                &next_dv,
                &cola.config,
                self.targeting,
                self.propagator,
            )
            .map_err(|source| MissionError::Cola { leg_index, source })
        });
        replanned.map_or_else(
            |_| {
                self.converged = false;
                leg.segments()
            },
            |leg| leg.segments(),
        )
    }

    /// Take a fix at the planned time of the rejoin burn and solve the transfer to
    /// the waypoint from there.
    ///
    /// If the solver finds no burn, the planned one is flown and the sample is
    /// marked.
    ///
    /// # Errors
    /// As for [`add_ric_error`].
    fn rejoin_dv(
        &mut self,
        leg: &ManeuverLeg,
        rejoin: &LegSegment,
        chief: &StateVector,
        true_deputy: &StateVector,
    ) -> Result<Vector3<f64>, MonteCarloError> {
        let fix = add_ric_error(chief, true_deputy, self.navigation, &mut self.rng)?;
        let solved =
            solve_from(chief, &fix, leg, rejoin.duration_s, self.targeting, self.propagator);
        Ok(solved.map_or_else(
            |_| {
                self.converged = false;
                rejoin.burn.dv_ric_km_s
            },
            |transfer| transfer.departure_maneuver.dv_ric_km_s,
        ))
    }

    /// Take a fix at the waypoint and burn to its target velocity.
    ///
    /// The next departure is planned from the same fix, moved on by this burn as
    /// commanded: both burns happen at the same instant, so there is no new
    /// measurement between them that could show the error of this one.
    ///
    /// # Errors
    /// As for [`add_ric_error`].
    fn arrival_dv(
        &mut self,
        leg: &ManeuverLeg,
        chief: &StateVector,
        true_deputy: &StateVector,
    ) -> Result<Vector3<f64>, MonteCarloError> {
        let fix = add_ric_error(chief, true_deputy, self.navigation, &mut self.rng)?;
        let velocity_ric_km_s = eci_to_ric_relative(chief, &fix)?.velocity_ric_km_s;
        let dv_ric_km_s = leg.target_velocity_ric_km_s - velocity_ric_km_s;
        self.estimate = apply_impulse(&fix, chief, &dv_ric_km_s)?;
        Ok(dv_ric_km_s)
    }
}

/// Two-burn transfer from a state of the deputy to the waypoint of a leg, with its
/// target velocity at the end.
///
/// # Errors
/// [`MissionError`] if a state is not a bound orbit or the targeting does not
/// converge.
fn solve_from(
    chief: &StateVector,
    deputy: &StateVector,
    leg: &ManeuverLeg,
    remaining_s: f64,
    targeting: &TargetingConfig,
    propagator: &PropagationModel,
) -> Result<ManeuverLeg, MissionError> {
    let chief_mean = state_to_mean(chief)?;
    let departure = DepartureState {
        roe: compute_roe(&chief_mean, &state_to_mean(deputy)?)?,
        chief: chief_mean,
        epoch: chief.epoch,
    };
    solve_leg(
        &departure,
        &leg.to_position_ric_km,
        &leg.target_velocity_ric_km_s,
        remaining_s,
        targeting,
        propagator,
    )
}
