//! Fly a COLA on a planned leg: the avoidance burn and the rejoin burn after it.
//!
//! An avoidance burn alone leaves the deputy hundreds of meters away from its
//! waypoint at arrival, and the legs after it would start from the wrong place.
//! A rejoin burn after the pass leads back: position and time of arrival are
//! those of the plan, so nothing changes for the legs that follow.
//!
//! # Method
//!
//! 1. Design the avoidance burn with the inverse GVE ([`super::solve`]). It
//!    clears the rest of the leg by itself, so a rejoin burn that never fires
//!    leaves the deputy outside the target distance until the arrival time.
//! 2. From a point on the coast after it, solve the two-burn transfer to the
//!    waypoint in the time that is left
//!    ([`solve_leg`](crate::mission::targeting::solve_leg)).
//! 3. Choose the time of the rejoin burn that takes the least delta-v among those
//!    that stay outside the target distance up to the waypoint.
//!
//! Every distance is that of the exact path ([`Path`]).
//!
//! # Validity
//! That of the propagation model. The near-circular formulas only set the
//! direction and place of the avoidance burn, and its size is found on the exact
//! path.

use nalgebra::Vector3;
use num_traits::ToPrimitive;

use crate::elements::gve::apply_maneuver;
use crate::mission::closest_approach::{approaches_on, ClosestApproach};
use crate::mission::coast::Path;
use crate::mission::config::TargetingConfig;
use crate::mission::targeting::{solve_leg, solve_leg_burns};
use crate::mission::types::{LegCola, LegSegment, Maneuver, ManeuverLeg};
use crate::propagation::propagator::{PropagationError, PropagationModel};
use crate::types::DepartureState;

use super::solve::{avoidance_options, BurnOptions};
use super::types::{
    AvoidanceError, AvoidanceManeuver, ColaConfig, COLA_MIN_COAST_S, REJOIN_SCAN_ARC_RAD,
    REJOIN_TIME_TOL_S,
};
use super::verify::state_after_burn;

/// Fly a COLA on a leg if it passes closer to the chief than the target distance.
///
/// A leg that stays clear comes back without a COLA. Otherwise the result keeps
/// the departure burn, the flight time and the waypoint of `leg`, and stays
/// outside the target distance from the COLA burn to the waypoint.
///
/// A COLA that `leg` already has is replaced. The start of the leg does not
/// count, because no burn on the leg can change it.
///
/// # Arguments
/// * `leg`: planned leg, with or without a COLA
/// * `leg_index`: index of the leg in the mission
/// * `next_departure_dv_ric_km_s`: departure burn of the next leg, zero if there is
///   none. It fires together with the arrival burn of this leg, so it decides what
///   a change of the arrival burn costs (see [`crate::mission::burns`])
/// * `config`: target distance and delta-v budget
/// * `targeting`: solver settings the leg was planned with
/// * `propagator`: model the leg was planned with
///
/// # Invariants
/// - `leg` must have been planned with `targeting` and `propagator`
///
/// # Errors
/// - [`AvoidanceError::WaypointTooClose`] if the leg ends inside the target
///   distance
/// - [`AvoidanceError::NoRejoin`] if no rejoin burn stays clear
/// - [`AvoidanceError::ExceedsBudget`] if the COLA takes more than the budget
/// - everything that [`compute_avoidance`](super::compute_avoidance) returns
pub fn apply_cola(
    leg: &ManeuverLeg,
    leg_index: usize,
    next_departure_dv_ric_km_s: &Vector3<f64>,
    config: &ColaConfig,
    targeting: &TargetingConfig,
    propagator: &PropagationModel,
) -> Result<ManeuverLeg, AvoidanceError> {
    let plain = without_cola(leg, targeting, propagator)?;
    let path = Path::of_leg(&plain, propagator);
    // Sorted by distance, nearest first.
    let Some(poca) = approaches_on(&path, leg_index)?
        .into_iter()
        .find(|p| !p.is_at_leg_start())
        .filter(|p| config.is_too_close(p.distance_km))
    else {
        return Ok(plain);
    };
    let ctx = ColaContext { plain: &plain, next_departure_dv_ric_km_s, config, targeting, propagator };
    ctx.solve(&poca)
}

/// What the COLA of a leg adds to the plan (km/s), zero without one.
fn extra_dv_km_s(leg: &ManeuverLeg) -> f64 {
    leg.cola.map_or(0.0, |cola| cola.extra_dv_km_s)
}

/// The leg as it is without its COLA.
fn without_cola(
    leg: &ManeuverLeg,
    targeting: &TargetingConfig,
    propagator: &PropagationModel,
) -> Result<ManeuverLeg, AvoidanceError> {
    if leg.cola.is_none() {
        return Ok(leg.clone());
    }
    let path = Path::coast(leg.coast_departure(), leg.tof_s, propagator);
    let end = path.state_at(leg.tof_s)?;
    let arrival_dv = leg.target_velocity_ric_km_s - end.ric.velocity_ric_km_s;
    Ok(ManeuverLeg {
        arrival_maneuver: Maneuver { dv_ric_km_s: arrival_dv, ..leg.arrival_maneuver },
        total_dv_km_s: leg.departure_maneuver.dv_ric_km_s.norm() + arrival_dv.norm(),
        pre_arrival_roe: end.roe,
        post_arrival_roe: apply_maneuver(&end.roe, &arrival_dv, &end.chief_mean)?,
        arrival_chief_mean: end.chief_mean,
        trajectory: path.sample(targeting.trajectory_steps)?,
        position_error_km: (leg.to_position_ric_km - end.ric.position_ric_km).norm(),
        cola: None,
        ..leg.clone()
    })
}

/// What every step of the search needs.
struct ColaContext<'a> {
    /// Leg without a COLA.
    plain: &'a ManeuverLeg,
    /// Departure burn of the next leg (km/s, RIC).
    next_departure_dv_ric_km_s: &'a Vector3<f64>,
    config: &'a ColaConfig,
    targeting: &'a TargetingConfig,
    propagator: &'a PropagationModel,
}

/// A time for the rejoin burn.
#[derive(Clone, Copy)]
struct RejoinTime {
    /// Time from leg departure (s).
    elapsed_s: f64,
    /// Delta-v of the rejoin burn and of the one at the waypoint (km/s).
    cost_km_s: f64,
}

impl ColaContext<'_> {
    /// Size of the burn at the waypoint for an arrival burn of this leg (km/s).
    fn waypoint_dv_km_s(&self, arrival_dv_ric_km_s: &Vector3<f64>) -> f64 {
        (arrival_dv_ric_km_s + self.next_departure_dv_ric_km_s).norm()
    }

    /// The cheapest COLA over both places an avoidance burn can act.
    fn solve(&self, poca: &ClosestApproach) -> Result<ManeuverLeg, AvoidanceError> {
        let waypoint_km = self.plain.to_position_ric_km.norm();
        if self.config.is_too_close(waypoint_km) {
            return Err(AvoidanceError::WaypointTooClose { distance_km: waypoint_km });
        }
        // The budget is for the whole COLA, which is known once the rejoin burn is.
        let unlimited = ColaConfig { max_dv_km_s: f64::INFINITY, ..*self.config };
        let BurnOptions { first, second } = avoidance_options(
            poca,
            &self.plain.coast_departure(),
            self.plain.tof_s,
            self.propagator,
            &unlimited,
        )?;
        let first = first.and_then(|burn| self.leg_with(&burn));
        let second = second.map(|option| option.and_then(|burn| self.leg_with(&burn)));
        let leg = match (first, second) {
            (Ok(a), Some(Ok(b))) if extra_dv_km_s(&b) < extra_dv_km_s(&a) => b,
            (Err(_), Some(Ok(b))) => b,
            (first, _) => first?,
        };
        let required_km_s = extra_dv_km_s(&leg);
        if required_km_s > self.config.max_dv_km_s {
            return Err(AvoidanceError::ExceedsBudget {
                required_km_s,
                budget_km_s: self.config.max_dv_km_s,
            });
        }
        Ok(leg)
    }

    /// The leg with one avoidance burn and the cheapest rejoin burn after it.
    fn leg_with(&self, burn: &AvoidanceManeuver) -> Result<ManeuverLeg, AvoidanceError> {
        let plain = self.plain;
        let burn_s = (burn.epoch - plain.departure_maneuver.epoch).to_seconds();
        let before = Path::coast(plain.coast_departure(), burn_s, self.propagator);
        let after_burn = state_after_burn(&before, &burn.dv_ric_km_s, burn_s)?;
        let coast =
            Path::coast(after_burn, plain.tof_s - burn_s, self.propagator);
        let to_rejoin_s = self.cheapest_rejoin_s(&coast, burn_s)? - burn_s;
        // The rejoin burn fires where the coast ends, to the last bit. Otherwise a
        // sample at the end of the coast could come after the burn.
        let rejoin_s = burn_s + to_rejoin_s;

        let at_rejoin = coast.state_at(to_rejoin_s)?;
        let rejoin = self.transfer_from(&DepartureState {
            roe: at_rejoin.roe,
            chief: at_rejoin.chief_mean,
            epoch: at_rejoin.epoch,
        }, plain.tof_s - rejoin_s)?;

        let to_rejoin_km =
            Path::coast(after_burn, to_rejoin_s, self.propagator).min_distance_km()?;
        let to_waypoint_km =
            Path::coast(rejoin.coast_departure(), plain.tof_s - rejoin_s, self.propagator)
                .min_distance_km()?;

        let total_dv_km_s = plain.departure_maneuver.dv_ric_km_s.norm()
            + burn.dv_ric_km_s.norm()
            + rejoin.total_dv_km_s;
        let cola = LegCola {
            config: *self.config,
            correction_type: burn.correction_type,
            avoidance: LegSegment {
                burn: Maneuver { dv_ric_km_s: burn.dv_ric_km_s, epoch: after_burn.epoch },
                pre_burn_roe: before.state_at(burn_s)?.roe,
                coast: after_burn,
                start_s: burn_s,
                duration_s: to_rejoin_s,
            },
            rejoin: LegSegment {
                burn: rejoin.departure_maneuver,
                pre_burn_roe: rejoin.pre_departure_roe,
                coast: rejoin.coast_departure(),
                start_s: rejoin_s,
                duration_s: plain.tof_s - rejoin_s,
            },
            poca_km: to_rejoin_km.min(to_waypoint_km),
            missed_rejoin_poca_km: burn.post_avoidance_poca_km,
            extra_dv_km_s: burn.dv_ric_km_s.norm()
                + rejoin.departure_maneuver.dv_ric_km_s.norm()
                + self.waypoint_dv_km_s(&rejoin.arrival_maneuver.dv_ric_km_s)
                - self.waypoint_dv_km_s(&plain.arrival_maneuver.dv_ric_km_s),
        };
        let leg = ManeuverLeg {
            arrival_maneuver: Maneuver {
                dv_ric_km_s: rejoin.arrival_maneuver.dv_ric_km_s,
                ..plain.arrival_maneuver
            },
            total_dv_km_s,
            pre_arrival_roe: rejoin.pre_arrival_roe,
            post_arrival_roe: rejoin.post_arrival_roe,
            arrival_chief_mean: rejoin.arrival_chief_mean,
            position_error_km: rejoin.position_error_km,
            cola: Some(cola),
            ..plain.clone()
        };
        let trajectory =
            Path::of_leg(&leg, self.propagator).sample(self.targeting.trajectory_steps)?;
        Ok(ManeuverLeg { trajectory, ..leg })
    }

    /// Two-burn transfer from a state on the leg to its waypoint.
    fn transfer_from(
        &self,
        departure: &DepartureState,
        remaining_s: f64,
    ) -> Result<ManeuverLeg, AvoidanceError> {
        solve_leg(
            departure,
            &self.plain.to_position_ric_km,
            &self.plain.target_velocity_ric_km_s,
            remaining_s,
            // Only its burns and end states are used.
            &TargetingConfig { trajectory_steps: 1, ..*self.targeting },
            self.propagator,
        )
        .map_err(|_| AvoidanceError::NoRejoin)
    }

    /// When to rejoin for the least delta-v (s from leg departure).
    ///
    /// Scans the time that is left, takes the cheapest time that stays clear and
    /// halves the step around it. The limit of the clear times is usually the
    /// cheapest one, so the search only ever moves to a time that stays clear.
    fn cheapest_rejoin_s(&self, coast: &Path<'_>, burn_s: f64) -> Result<f64, AvoidanceError> {
        let tof_s = self.plain.tof_s;
        let (earliest_s, latest_s) = (burn_s + COLA_MIN_COAST_S, tof_s - COLA_MIN_COAST_S);
        let n_rad_s = self
            .plain
            .departure_chief_mean
            .mean_motion()
            .map_err(PropagationError::KeplerFailure)?;
        let intervals = (n_rad_s * (latest_s - earliest_s) / REJOIN_SCAN_ARC_RAD)
            .ceil()
            .max(1.0)
            .to_u32()
            .ok_or(PropagationError::CoastTooLong { duration_s: tof_s })?;
        if latest_s < earliest_s {
            return Err(AvoidanceError::NoRejoin);
        }

        let mut step_s = (latest_s - earliest_s) / f64::from(intervals);
        let mut times: Vec<RejoinTime> = (0..=intervals)
            .filter_map(|k| self.rejoin_at(coast, burn_s, earliest_s + f64::from(k) * step_s))
            .collect();
        times.sort_by(|a, b| a.cost_km_s.total_cmp(&b.cost_km_s));
        let mut best = None;
        for time in times {
            if self.stays_clear(coast, burn_s, time.elapsed_s)? {
                best = Some(time);
                break;
            }
        }
        let mut best = best.ok_or(AvoidanceError::NoRejoin)?;

        while step_s > REJOIN_TIME_TOL_S {
            step_s *= 0.5;
            for elapsed_s in [best.elapsed_s - step_s, best.elapsed_s + step_s] {
                if !(earliest_s..=latest_s).contains(&elapsed_s) {
                    continue;
                }
                let Some(time) = self.rejoin_at(coast, burn_s, elapsed_s) else { continue };
                if time.cost_km_s < best.cost_km_s
                    && self.stays_clear(coast, burn_s, time.elapsed_s)?
                {
                    best = time;
                    break;
                }
            }
        }
        Ok(best.elapsed_s)
    }

    /// Cost of rejoining at a time, or `None` if no transfer from there reaches
    /// the waypoint, as with a whole number of orbits left.
    fn rejoin_at(&self, coast: &Path<'_>, burn_s: f64, elapsed_s: f64) -> Option<RejoinTime> {
        let state = coast.state_at(elapsed_s - burn_s).ok()?;
        let transfer = solve_leg_burns(
            &DepartureState { roe: state.roe, chief: state.chief_mean, epoch: state.epoch },
            &self.plain.to_position_ric_km,
            &self.plain.target_velocity_ric_km_s,
            self.plain.tof_s - elapsed_s,
            self.targeting,
            self.propagator,
        )
        .ok()?;
        Some(RejoinTime {
            elapsed_s,
            cost_km_s: transfer.departure_dv_ric_km_s.norm()
                + self.waypoint_dv_km_s(&transfer.arrival_dv_ric_km_s),
        })
    }

    /// Whether the way from the rejoin burn to the waypoint stays outside the
    /// target distance. The coast before it does by design.
    fn stays_clear(
        &self,
        coast: &Path<'_>,
        burn_s: f64,
        elapsed_s: f64,
    ) -> Result<bool, AvoidanceError> {
        let state = coast.state_at(elapsed_s - burn_s)?;
        let remaining_s = self.plain.tof_s - elapsed_s;
        let rejoin = self.transfer_from(
            &DepartureState { roe: state.roe, chief: state.chief_mean, epoch: state.epoch },
            remaining_s,
        )?;
        let distance_km =
            Path::coast(rejoin.coast_departure(), remaining_s, self.propagator).min_distance_km()?;
        Ok(!self.config.is_too_close(distance_km))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::avoidance::types::COLA_DISTANCE_TOL_KM;
    use crate::mission::coast::distance_3d_km;
    use crate::propagation::propagator::PropagatedState;
    use crate::test_helpers::{
        iss_like_elements, propagate_test_trajectory_at, test_drag_config, test_epoch,
    };
    use crate::types::QuasiNonsingularROE;

    /// The targeting solver stops within 1 mm of the waypoint.
    const WAYPOINT_TOL_KM: f64 = 1e-6;

    /// The arrival burn sets the velocity exactly, so only rounding is left: 1e-16
    /// of the 7.5 km/s orbital velocity, a few times over (km/s).
    const VELOCITY_TOL_KM_S: f64 = 1e-13;

    /// Delta-v of two searches that should find the same burns (relative). The
    /// rejoin time is known to 0.5 s, 1e-4 of an orbit.
    const COST_REL_TOL: f64 = 1e-3;

    const CONFIG: ColaConfig = ColaConfig { target_distance_km: 0.25, max_dv_km_s: 0.002 };

    /// Two-burn transfer between two points at rest.
    fn leg_between(
        from_km: [f64; 3],
        to_km: [f64; 3],
        periods: f64,
        model: &PropagationModel,
    ) -> ManeuverLeg {
        let chief = iss_like_elements();
        // At rest in RIC: a transfer that ends there and its arrival burn.
        let start = DepartureState {
            roe: QuasiNonsingularROE::default(),
            chief,
            epoch: test_epoch(),
        };
        let orbit_s = chief.period().unwrap();
        let targeting = TargetingConfig::default();
        let solve = |departure: &DepartureState, to: [f64; 3], tof_s: f64| {
            solve_leg(departure, &to.into(), &Vector3::zeros(), tof_s, &targeting, model).unwrap()
        };
        let before = solve(&start, from_km, 0.7 * orbit_s);
        let departure = DepartureState {
            roe: before.post_arrival_roe,
            chief: before.arrival_chief_mean,
            epoch: before.arrival_maneuver.epoch,
        };
        solve(&departure, to_km, periods * orbit_s)
    }

    /// From behind the chief to ahead of it, as in the keep-out demo mission.
    fn fly_by(model: &PropagationModel) -> ManeuverLeg {
        leg_between([0.0, -0.35, 0.0], [0.0, 0.35, 0.0], 0.8, model)
    }

    fn apply(leg: &ManeuverLeg, config: &ColaConfig) -> Result<ManeuverLeg, AvoidanceError> {
        apply_before(leg, &Vector3::zeros(), config)
    }

    fn apply_before(
        leg: &ManeuverLeg,
        next_dv: &Vector3<f64>,
        config: &ColaConfig,
    ) -> Result<ManeuverLeg, AvoidanceError> {
        let targeting = TargetingConfig::default();
        apply_cola(leg, 0, next_dv, config, &targeting, &PropagationModel::J2Stm)
    }

    /// Smallest distance at 600 points of a coast, without the search under test.
    fn sampled_min_km(
        from: &DepartureState,
        duration_s: f64,
        model: &PropagationModel,
    ) -> f64 {
        (0..=600)
            .map(|k| {
                let t = duration_s * f64::from(k) / 600.0;
                distance_3d_km(&model.propagate(&from.roe, &from.chief, from.epoch, t).unwrap())
            })
            .fold(f64::INFINITY, f64::min)
    }

    fn end_of(segment: &LegSegment, model: &PropagationModel) -> PropagatedState {
        let coast = &segment.coast;
        model.propagate(&coast.roe, &coast.chief, coast.epoch, segment.duration_s).unwrap()
    }

    /// Flies the burns of a leg one after the other and checks everything that
    /// [`LegCola`] and [`ManeuverLeg`] say about it.
    fn check_flown(leg: &ManeuverLeg, plain: &ManeuverLeg, model: &PropagationModel, label: &str) {
        let cola = leg.cola.expect("leg has a COLA");
        let segments = leg.segments();
        assert_eq!(segments.len(), 3, "{label}");
        let lasts: f64 = segments.iter().map(|s| s.duration_s).sum();
        assert!((lasts - leg.tof_s).abs() < 1e-9, "{label}: lasts {lasts} s");

        // Each coast starts where the one before it ends, changed by the burn.
        for pair in segments.windows(2) {
            let end = end_of(&pair[0], model);
            let after =
                apply_maneuver(&end.roe, &pair[1].burn.dv_ric_km_s, &end.chief_mean).unwrap();
            let gap = (after.to_vector() - pair[1].coast.roe.to_vector()).norm();
            assert!(gap < 1e-12, "{label}: gap {gap}");
            // To the last bit, so that samples of the leg stay in time order.
            let end_s = pair[0].start_s + pair[0].duration_s;
            assert_eq!(pair[1].start_s.to_bits(), end_s.to_bits(), "{label}");
            assert!(pair[1].burn.epoch == pair[1].coast.epoch);
            assert!(pair[1].duration_s >= COLA_MIN_COAST_S - 1e-9, "{label}");
        }

        // The waypoint is reached on time, with the planned velocity.
        let end = end_of(&segments[2], model);
        let miss_km = (end.ric.position_ric_km - plain.to_position_ric_km).norm();
        assert!(miss_km < WAYPOINT_TOL_KM, "{label}: misses by {miss_km} km");
        let velocity = end.ric.velocity_ric_km_s + leg.arrival_maneuver.dv_ric_km_s;
        let off = (velocity - plain.target_velocity_ric_km_s).norm();
        assert!(off < VELOCITY_TOL_KM_S, "{label}: velocity off by {off}");
        assert_eq!(leg.arrival_maneuver.epoch, plain.arrival_maneuver.epoch);
        assert_eq!(
            leg.departure_maneuver.dv_ric_km_s, plain.departure_maneuver.dv_ric_km_s,
            "{label}"
        );

        // It stays clear from the COLA burn on, with the rejoin burn and without.
        let least_km = cola.config.target_distance_km - COLA_DISTANCE_TOL_KM;
        let avoidance_km =
            sampled_min_km(&segments[1].coast, segments[1].duration_s, model);
        let rejoin_km = sampled_min_km(&segments[2].coast, segments[2].duration_s, model);
        let missed_km = sampled_min_km(&segments[1].coast, leg.tof_s - segments[1].start_s, model);
        for (part, sampled_km) in
            [("COLA", avoidance_km), ("rejoin", rejoin_km), ("missed rejoin", missed_km)]
        {
            assert!(sampled_km >= least_km, "{label}: {part} passes at {sampled_km} km");
        }
        assert!(cola.poca_km <= avoidance_km.min(rejoin_km) + 1e-9, "{label}");
        assert!(cola.missed_rejoin_poca_km <= missed_km + 1e-9, "{label}");

        let total_km_s: f64 = segments.iter().map(|s| s.burn.dv_ric_km_s.norm()).sum::<f64>()
            + leg.arrival_maneuver.dv_ric_km_s.norm();
        assert!((total_km_s - leg.total_dv_km_s).abs() < 1e-15, "{label}");
        assert!(
            (total_km_s - plain.total_dv_km_s - cola.extra_dv_km_s).abs() < 1e-15,
            "{label}"
        );
    }

    #[test]
    fn every_cola_stays_clear_and_reaches_the_waypoint_on_time() {
        let models = [
            PropagationModel::J2Stm,
            PropagationModel::J2DragStm { drag: test_drag_config() },
        ];
        let mut solved = 0;
        let mut failures = Vec::new();
        for model in &models {
            for periods in [0.6, 0.8, 1.3, 1.7] {
                for (from_km, to_km) in [
                    ([0.0, -0.35, 0.0], [0.0, 0.35, 0.0]),
                    ([0.0, 0.6, 0.0], [0.0, -0.5, 0.0]),
                    ([0.3, -0.5, 0.2], [0.0, 0.4, -0.2]),
                    ([0.0, -2.0, 0.0], [0.0, 0.3, 0.0]),
                    ([0.0, 0.1, 0.5], [0.0, -0.3, -0.4]),
                ] {
                    let label = format!("{from_km:?} to {to_km:?} in {periods} orbits");
                    let plain = leg_between(from_km, to_km, periods, model);
                    let targeting = TargetingConfig::default();
                    match apply_cola(&plain, 0, &Vector3::zeros(), &CONFIG, &targeting, model) {
                        Ok(leg) if leg.cola.is_some() => {
                            solved += 1;
                            check_flown(&leg, &plain, model, &label);
                        }
                        Ok(_) => {
                            // Nothing to do: the leg really is clear after its start.
                            let coast = plain.coast_departure();
                            let min_km = sampled_min_km(&coast, plain.tof_s, model);
                            assert!(
                                min_km >= CONFIG.target_distance_km - COLA_DISTANCE_TOL_KM,
                                "{label}: passes at {min_km} km"
                            );
                        }
                        Err(error) => failures.push(format!("{label}: {error}")),
                    }
                }
            }
        }
        // The rest pass the chief almost head-on or with no time for a burn.
        assert!(solved >= 12, "solved {solved}, failed {failures:#?}");
    }

    #[test]
    fn leg_that_stays_clear_is_left_alone() {
        let leg = leg_between([0.0, 1.0, 0.0], [0.0, 2.0, 0.0], 0.8, &PropagationModel::J2Stm);
        let same = apply(&leg, &CONFIG).unwrap();
        assert!(same.cola.is_none());
        assert_eq!(same.arrival_maneuver.dv_ric_km_s, leg.arrival_maneuver.dv_ric_km_s);
    }

    #[test]
    fn cola_can_be_solved_again_and_taken_away() {
        let plain = fly_by(&PropagationModel::J2Stm);
        let once = apply(&plain, &CONFIG).unwrap();
        let twice = apply(&once, &CONFIG).unwrap();
        let difference = (once.total_dv_km_s - twice.total_dv_km_s).abs();
        assert!(difference < COST_REL_TOL * once.total_dv_km_s, "{difference} km/s");

        // A target that the leg meets by itself needs no COLA.
        let easy = ColaConfig { target_distance_km: 0.05, ..CONFIG };
        let removed = apply(&once, &easy).unwrap();
        assert!(removed.cola.is_none());
        let off = removed.arrival_maneuver.dv_ric_km_s - plain.arrival_maneuver.dv_ric_km_s;
        assert!(off.norm() < VELOCITY_TOL_KM_S, "arrival burn off by {} km/s", off.norm());
        assert!((removed.total_dv_km_s - plain.total_dv_km_s).abs() < VELOCITY_TOL_KM_S);
    }

    /// No time for the rejoin burn after the same COLA burn is cheaper.
    /// The burn at the waypoint counts together with the next departure, here none
    /// and the one that stops the deputy from leaving again.
    #[test]
    fn rejoin_time_is_the_cheapest_that_stays_clear() {
        let plain = fly_by(&PropagationModel::J2Stm);
        for next_dv in [Vector3::zeros(), -plain.arrival_maneuver.dv_ric_km_s] {
            check_cheapest_rejoin(&plain, &next_dv);
        }
    }

    fn check_cheapest_rejoin(plain: &ManeuverLeg, next_dv: &Vector3<f64>) {
        let model = PropagationModel::J2Stm;
        let leg = apply_before(plain, next_dv, &CONFIG).unwrap();
        let cola = leg.cola.unwrap();
        let at_waypoint_km_s =
            |leg: &ManeuverLeg| (leg.arrival_maneuver.dv_ric_km_s + next_dv).norm();
        let found_km_s = cola.rejoin.burn.dv_ric_km_s.norm() + at_waypoint_km_s(&leg);
        let extra_km_s =
            cola.avoidance.burn.dv_ric_km_s.norm() + found_km_s - at_waypoint_km_s(plain);
        assert!((cola.extra_dv_km_s - extra_km_s).abs() < 1e-15);

        let coast = &cola.avoidance.coast;
        let available_s = plain.tof_s - cola.avoidance.start_s;
        let mut cheapest_km_s = f64::INFINITY;
        for k in 1..150 {
            let t = available_s * f64::from(k) / 150.0;
            let at = model.propagate(&coast.roe, &coast.chief, coast.epoch, t).unwrap();
            let Ok(rejoin) = solve_leg(
                &DepartureState { roe: at.roe, chief: at.chief_mean, epoch: at.epoch },
                &plain.to_position_ric_km,
                &plain.target_velocity_ric_km_s,
                available_s - t,
                &TargetingConfig::default(),
                &model,
            ) else {
                continue;
            };
            let min_km = sampled_min_km(&rejoin.coast_departure(), rejoin.tof_s, &model);
            if min_km >= CONFIG.target_distance_km {
                cheapest_km_s = cheapest_km_s.min(
                    rejoin.departure_maneuver.dv_ric_km_s.norm() + at_waypoint_km_s(&rejoin),
                );
            }
        }
        assert!(
            found_km_s <= cheapest_km_s * (1.0 + COST_REL_TOL),
            "found {found_km_s} km/s, a scan finds {cheapest_km_s} km/s"
        );
    }

    #[test]
    fn waypoint_inside_the_target_distance_is_an_error() {
        let leg = leg_between([0.0, -2.0, 0.0], [0.0, 0.2, 0.0], 0.8, &PropagationModel::J2Stm);
        let result = apply(&leg, &CONFIG);
        assert!(
            matches!(result, Err(AvoidanceError::WaypointTooClose { distance_km })
                if (distance_km - 0.2).abs() < WAYPOINT_TOL_KM),
            "{result:?}"
        );
    }

    /// A waypoint at the target distance is allowed, whichever side of it the
    /// solver lands on.
    #[test]
    fn waypoint_at_the_target_distance_is_not_too_close() {
        let leg = leg_between([0.0, -0.35, 0.0], [0.0, 0.25, 0.0], 0.8, &PropagationModel::J2Stm);
        let result = apply(&leg, &CONFIG);
        assert!(!matches!(result, Err(AvoidanceError::WaypointTooClose { .. })), "{result:?}");
    }

    /// The budget covers the COLA as a whole, not only its first burn.
    #[test]
    fn budget_covers_the_rejoin_burn() {
        let plain = fly_by(&PropagationModel::J2Stm);
        let cola = apply(&plain, &CONFIG).unwrap().cola.unwrap();
        let first_km_s = cola.avoidance.burn.dv_ric_km_s.norm();
        assert!(first_km_s < cola.extra_dv_km_s);
        let between_km_s = f64::midpoint(first_km_s, cola.extra_dv_km_s);
        let result = apply(&plain, &ColaConfig { max_dv_km_s: between_km_s, ..CONFIG });
        assert!(
            matches!(result, Err(AvoidanceError::ExceedsBudget { required_km_s, .. })
                if (required_km_s - cola.extra_dv_km_s).abs() < 1e-15),
            "{result:?}"
        );
    }

    /// The displayed trajectory follows the burns.
    #[test]
    fn trajectory_samples_follow_both_burns() {
        let model = PropagationModel::J2Stm;
        let leg = apply(&fly_by(&model), &CONFIG).unwrap();
        let sampled_km = leg.trajectory.iter().map(distance_3d_km).fold(f64::INFINITY, f64::min);
        let cola = leg.cola.unwrap();
        assert!(sampled_km >= cola.poca_km - 1e-9, "{sampled_km} km");
        let plain =
            propagate_test_trajectory_at(
                &leg.post_departure_roe,
                &leg.departure_chief_mean,
                leg.departure_maneuver.epoch,
                leg.tof_s,
                500,
            );
        let plain_km = plain.iter().map(distance_3d_km).fold(f64::INFINITY, f64::min);
        assert!(plain_km < CONFIG.target_distance_km, "without the COLA it passes at {plain_km}");
    }
}
