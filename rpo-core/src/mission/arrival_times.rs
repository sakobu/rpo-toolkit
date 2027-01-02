//! Arrival times that minimize the total Δv of a waypoint plan.
//!
//! The arrival of one leg and the departure of the next are one burn (see
//! [`crate::mission::burns`]), so its cost depends on the TOF before and after
//! the waypoint. The best TOF of a leg therefore depends on its neighbors, and
//! all free TOFs are chosen together.
//!
//! # Method
//! Position and velocity at a waypoint are given in the RIC frame, so the
//! deputy's state there depends on the arrival time alone, and a leg depends on
//! its two end times alone. The total Δv is then a chain: each burn involves
//! three neighboring times. Dynamic programming finds the cheapest chain on a
//! grid of times exactly, without a guess.
//!
//! 1. Search a grid that covers every allowed TOF, and keep the cheapest few
//!    plans that differ clearly. Each is near a local minimum.
//! 2. Refine each: search the times one step before and after all of its times,
//!    move there if that is cheaper, and halve the step if it is not.
//!
//! Times are counted in whole ticks, the smallest step of the refinement. That
//! keeps a given TOF exact, and lets the steps share the states they have seen.
//!
//! Burns come from a linear two-point boundary value problem around the exact
//! end states. It is used to choose times only. The plan itself is solved with
//! [`crate::mission::solve_leg`].
//!
//! # References
//! - Bellman, "Dynamic Programming", 1957, Ch. III (multistage decisions)
//! - D'Amico (2010), Eqs. 2.45 and 2.52 (one |δv| per pulse)

use std::collections::HashMap;

use nalgebra::{SMatrix, Vector3};

use crate::elements::gve::maneuver_jacobian;
use crate::elements::roe_to_ric::roe_to_ric_jacobian;
use crate::mission::config::TofOptConfig;
use crate::mission::errors::MissionError;
use crate::mission::targeting::{newton_step, ArrivalVelocityStrategy, LegBurns};
use crate::mission::types::Waypoint;
use crate::propagation::propagator::PropagationModel;
use crate::propagation::stm::compute_stm;
use crate::types::{DepartureState, Matrix6, MeanElements, QuasiNonsingularROE};

/// Limit of the refinement: the first step divided by `2^20`, below 1 ms.
const MAX_HALVINGS: u32 = 20;

/// Two plans of the first search are different if some arrival time differs by
/// more than this many of its steps. Closer ones refine to the same minimum.
const DISTINCT_STEPS: u32 = 3;

/// Smallest relative gain that counts as cheaper when a plan is refined. Keeps
/// the search from moving along a flat valley on rounding noise.
const MIN_RELATIVE_GAIN: f64 = 1e-9;

/// A plan whose arrival times are to be chosen.
pub(crate) struct ArrivalTimeProblem<'a> {
    /// State at the start, before the first departure.
    pub start: &'a DepartureState,
    /// Burn that is due at the start anyway and is combined with the first
    /// departure (km/s, RIC). Zero if there is none.
    pub burn_at_start: Vector3<f64>,
    pub waypoints: &'a [Waypoint],
    pub config: &'a TofOptConfig,
    pub propagator: &'a PropagationModel,
}

/// The state at a stop if the plan passes it at a given time, and what a leg
/// needs to know there.
struct Node {
    time_s: f64,
    chief: MeanElements,
    /// The deputy before it departs, and after it has arrived.
    roe: QuasiNonsingularROE,
    /// Change of the ROE per burn (s/km).
    roe_per_dv: SMatrix<f64, 6, 3>,
    /// Change of the RIC state per ROE (km, km/s).
    ric_per_roe: Matrix6,
}

/// The cheapest way to arrive at a stop at one time with one last leg.
struct Arrival {
    /// Which of the times of the stop before the leg comes from.
    previous_time: usize,
    /// Which arrival there comes before this one.
    previous_index: usize,
    /// Arrival burn, not yet fired: it is combined with the next departure.
    burn: Vector3<f64>,
    /// Δv of every burn before this one (km/s).
    cost_km_s: f64,
}

/// Arrival time at every waypoint (ticks).
struct Plan {
    ticks: Vec<u32>,
    cost_km_s: f64,
}

/// When a waypoint may be reached.
struct Window {
    /// Arrival time if this leg and all before it take their shortest TOF (s).
    /// Tick zero of this waypoint.
    earliest_s: f64,
    /// Ticks by which the leg may take longer. Zero if its TOF is given.
    max_extra_ticks: u32,
}

/// The cheapest plans, cheapest first, as the TOF of every leg (s). A TOF that
/// its waypoint gives is kept.
///
/// # Invariants
/// - `start.chief.a_km > 0` and `0 <= start.chief.e < 1`
/// - `0 < min_periods < max_periods`, `steps_per_period > 0`, `num_candidates > 0`
///   and `tol_s > 0`
///
/// # Errors
/// - [`MissionError::TofOptimizationFailure`] if no plan reaches every waypoint
/// - [`MissionError`] if the start is not a bound orbit
pub(crate) fn cheapest_tofs(
    problem: &ArrivalTimeProblem<'_>,
) -> Result<Vec<Vec<f64>>, MissionError> {
    let config = problem.config;
    let period_s = problem.start.chief.period()?;
    let min_tof = config.min_periods * period_s;
    let max_tof = config.max_periods * period_s;
    let first_step_s = period_s / f64::from(config.steps_per_period);
    let halvings = (0..MAX_HALVINGS)
        .find(|n| first_step_s / f64::from(1_u32 << n) <= config.tol_s)
        .unwrap_or(MAX_HALVINGS);
    let first_step = 1_u32 << halvings;

    let mut search = Search::new(problem, min_tof, max_tof, first_step_s / f64::from(first_step))?;
    let mut plans = search.plans(&search.first_grid(first_step));
    plans.sort_by(|a, b| a.cost_km_s.total_cmp(&b.cost_km_s));
    let mut refined: Vec<Plan> = distinct(plans, first_step, config.num_candidates)
        .into_iter()
        .map(|plan| search.refine(plan, first_step))
        .collect();
    refined.sort_by(|a, b| a.cost_km_s.total_cmp(&b.cost_km_s));
    if refined.is_empty() {
        return Err(MissionError::TofOptimizationFailure { min_tof, max_tof });
    }
    Ok(refined.iter().map(|plan| search.tofs_s(plan)).collect())
}

struct Search<'a> {
    problem: &'a ArrivalTimeProblem<'a>,
    start: Node,
    windows: Vec<Window>,
    tick_s: f64,
    /// States seen so far, per waypoint and tick. `None` where no bound orbit
    /// has the position and velocity of the waypoint.
    nodes: Vec<HashMap<u32, Option<Node>>>,
}

impl<'a> Search<'a> {
    fn new(
        problem: &'a ArrivalTimeProblem<'a>,
        min_tof_s: f64,
        max_tof_s: f64,
        tick_s: f64,
    ) -> Result<Self, MissionError> {
        let ticks_in_range = (1..=u32::MAX)
            .take_while(|n| min_tof_s + f64::from(*n) * tick_s <= max_tof_s)
            .last()
            .unwrap_or(0);
        let mut earliest_s = 0.0;
        let windows = problem
            .waypoints
            .iter()
            .map(|waypoint| {
                earliest_s += waypoint.tof_s.unwrap_or(min_tof_s);
                let max_extra_ticks = if waypoint.tof_s.is_some() { 0 } else { ticks_in_range };
                Window { earliest_s, max_extra_ticks }
            })
            .collect();
        Ok(Self {
            problem,
            start: Node::new(0.0, problem.start.roe, problem.start.chief)?,
            windows,
            tick_s,
            nodes: problem.waypoints.iter().map(|_| HashMap::new()).collect(),
        })
    }

    /// Every arrival time that TOFs of whole steps can add up to, per waypoint.
    fn first_grid(&self, step: u32) -> Vec<Vec<u32>> {
        let mut latest = 0;
        self.windows
            .iter()
            .map(|window| {
                latest += window.max_extra_ticks;
                (0..=latest).step_by(step as usize).collect()
            })
            .collect()
    }

    /// Move a plan to the local minimum next to it.
    fn refine(&mut self, mut plan: Plan, first_step: u32) -> Plan {
        let mut step = first_step;
        while step > 0 {
            let around: Vec<Vec<u32>> = plan
                .ticks
                .iter()
                .map(|tick| {
                    [tick.checked_sub(step), Some(*tick), tick.checked_add(step)]
                        .into_iter()
                        .flatten()
                        .collect()
                })
                .collect();
            let best = self
                .plans(&around)
                .into_iter()
                .min_by(|a, b| a.cost_km_s.total_cmp(&b.cost_km_s));
            match best {
                Some(best) if best.cost_km_s < plan.cost_km_s * (1.0 - MIN_RELATIVE_GAIN) => {
                    plan = best;
                }
                _ => step /= 2,
            }
        }
        plan
    }

    /// TOF of every leg of a plan (s).
    fn tofs_s(&self, plan: &Plan) -> Vec<f64> {
        let mut departure_s = 0.0;
        self.problem
            .waypoints
            .iter()
            .zip(&self.windows)
            .zip(&plan.ticks)
            .map(|((waypoint, window), &tick)| {
                let arrival_s = window.earliest_s + f64::from(tick) * self.tick_s;
                let tof_s = waypoint.tof_s.unwrap_or(arrival_s - departure_s);
                departure_s = arrival_s;
                tof_s
            })
            .collect()
    }

    /// Cheapest plan for every pair of last departure and last arrival time, with
    /// the arrival at waypoint `k` at one of `ticks[k]`.
    fn plans(&mut self, ticks: &[Vec<u32>]) -> Vec<Plan> {
        for (k, stop_ticks) in ticks.iter().enumerate() {
            for &tick in stop_ticks {
                if !self.nodes[k].contains_key(&tick) {
                    let node = self.node_at(k, tick);
                    self.nodes[k].insert(tick, node);
                }
            }
        }

        // Every arrival at every time of every stop, the start included
        let mut arrivals = vec![vec![vec![Arrival {
            previous_time: 0,
            previous_index: 0,
            burn: self.problem.burn_at_start,
            cost_km_s: 0.0,
        }]]];
        let mut from: Vec<(u32, Option<&Node>)> = vec![(0, Some(&self.start))];
        for (k, stop_ticks) in ticks.iter().enumerate() {
            let to: Vec<(u32, Option<&Node>)> =
                stop_ticks.iter().map(|tick| (*tick, self.nodes[k][tick].as_ref())).collect();
            let max_extra_ticks = self.windows[k].max_extra_ticks;
            let here = to
                .iter()
                .map(|(to_tick, to_node)| {
                    from.iter()
                        .zip(&arrivals[k])
                        .enumerate()
                        .filter(|(_, ((from_tick, _), _))| {
                            to_tick
                                .checked_sub(*from_tick)
                                .is_some_and(|extra| extra <= max_extra_ticks)
                        })
                        .filter_map(|(i, ((_, from_node), before))| {
                            self.arrive((*from_node)?, (*to_node)?, i, before)
                        })
                        .collect()
                })
                .collect();
            arrivals.push(here);
            from = to;
        }
        read_plans(&arrivals, ticks)
    }

    fn node_at(&self, waypoint: usize, tick: u32) -> Option<Node> {
        let time_s = self.windows[waypoint].earliest_s + f64::from(tick) * self.tick_s;
        let DepartureState { roe, chief, .. } = self.problem.start;
        let (_, chief) = self.problem.propagator.propagate_elements(roe, chief, time_s).ok()?;
        let waypoint = &self.problem.waypoints[waypoint];
        let roe = ArrivalVelocityStrategy::from(waypoint)
            .target_roe(&waypoint.position_ric_km, &chief)
            .ok()?;
        Node::new(time_s, roe, chief).ok()
    }

    /// Cheapest way to fly the leg between two states, or `None` if it has none.
    fn arrive(
        &self,
        from: &Node,
        to: &Node,
        previous_time: usize,
        before: &[Arrival],
    ) -> Option<Arrival> {
        let burns = self.leg_burns(from, to).ok()?;
        before
            .iter()
            .enumerate()
            .map(|(i, arrival)| (i, arrival.cost_km_s + (arrival.burn + burns.departure_dv_ric_km_s).norm()))
            .filter(|(_, cost_km_s)| cost_km_s.is_finite())
            .min_by(|(_, a), (_, b)| a.total_cmp(b))
            .map(|(previous_index, cost_km_s)| Arrival {
                previous_time,
                previous_index,
                burn: burns.arrival_dv_ric_km_s,
                cost_km_s,
            })
    }

    /// Burns that connect two states, linear in the burns.
    ///
    /// The coast without a burn and both end states are exact. Only the effect of
    /// the departure burn and the small miss at arrival are linearized.
    fn leg_burns(&self, from: &Node, to: &Node) -> Result<LegBurns, MissionError> {
        let tof_s = to.time_s - from.time_s;
        let (coasted, _) = self.problem.propagator.propagate_elements(&from.roe, &from.chief, tof_s)?;
        // Drag adds the same drift to neighboring deputies, so the J2 STM carries
        // the effect of a burn in both propagation models.
        let stm = compute_stm(&from.chief, tof_s)?;
        let miss_ric = to.ric_per_roe * (coasted.to_vector() - to.roe.to_vector());
        let ric_per_dv = to.ric_per_roe * stm * from.roe_per_dv;

        let departure = newton_step(
            &ric_per_dv.fixed_rows::<3>(0).into(),
            &-miss_ric.fixed_rows::<3>(0),
        )?;
        let velocity_error =
            miss_ric.fixed_rows::<3>(3) + ric_per_dv.fixed_rows::<3>(3) * departure;
        Ok(LegBurns {
            departure_dv_ric_km_s: departure,
            arrival_dv_ric_km_s: -velocity_error,
        })
    }
}

impl Node {
    fn new(
        time_s: f64,
        roe: QuasiNonsingularROE,
        chief: MeanElements,
    ) -> Result<Self, MissionError> {
        Ok(Self {
            time_s,
            chief,
            roe,
            roe_per_dv: maneuver_jacobian(&roe, &Vector3::zeros(), &chief)?,
            ric_per_roe: roe_to_ric_jacobian(&roe, &chief)?,
        })
    }
}

/// Follow every arrival at the last waypoint back to the start.
fn read_plans(arrivals: &[Vec<Vec<Arrival>>], ticks: &[Vec<u32>]) -> Vec<Plan> {
    arrivals[ticks.len()]
        .iter()
        .enumerate()
        .flat_map(|(time, here)| (0..here.len()).map(move |arrival| (time, arrival)))
        .map(|(last_time, last_arrival)| {
            let last = &arrivals[ticks.len()][last_time][last_arrival];
            let (mut time, mut arrival) = (last_time, last_arrival);
            let mut plan = vec![0; ticks.len()];
            for k in (0..ticks.len()).rev() {
                plan[k] = ticks[k][time];
                let here = &arrivals[k + 1][time][arrival];
                (time, arrival) = (here.previous_time, here.previous_index);
            }
            Plan { ticks: plan, cost_km_s: last.cost_km_s + last.burn.norm() }
        })
        .collect()
}

/// The first `count` plans that are not close to one before them.
fn distinct(sorted: Vec<Plan>, step: u32, count: u32) -> Vec<Plan> {
    let mut kept: Vec<Plan> = Vec::new();
    for plan in sorted {
        if kept.len() >= count as usize {
            break;
        }
        let is_new = kept.iter().all(|other| {
            plan.ticks
                .iter()
                .zip(&other.ticks)
                .any(|(a, b)| a.abs_diff(*b) > DISTINCT_STEPS * step)
        });
        if is_new {
            kept.push(plan);
        }
    }
    kept
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::config::TargetingConfig;
    use crate::mission::targeting::solve_leg;
    use crate::test_helpers::{
        iss_like_elements, koenig_table2_case1, koenig_table2_case2, koenig_table2_case3,
        test_drag_config, test_epoch,
    };

    /// Relative error of the burns that choose the times. They are linear in
    /// offsets of a few km, so the error is about the offset over the orbit
    /// radius, 1e-3.
    const LINEAR_BURN_RELATIVE_TOL: f64 = 5e-3;

    /// Burns of a leg as this search sees them, against the solved leg.
    #[test]
    fn linear_burns_match_the_solved_leg() {
        let drag = test_drag_config();
        let chiefs = [
            iss_like_elements(),
            koenig_table2_case1(),
            koenig_table2_case2(),
            koenig_table2_case3(),
        ];
        let waypoint = Waypoint {
            position_ric_km: Vector3::new(0.4, 2.0, 0.3),
            velocity_ric_km_s: Some(Vector3::new(1e-4, -2e-4, 1e-4)),
            tof_s: None,
            cola: None,
        };
        for propagator in [PropagationModel::J2Stm, PropagationModel::J2DragStm { drag }] {
            for chief in chiefs {
                let start = DepartureState {
                    roe: QuasiNonsingularROE { dlambda: -8e-4, dey: 1e-4, ..Default::default() },
                    chief,
                    epoch: test_epoch(),
                };
                let problem = ArrivalTimeProblem {
                    start: &start,
                    burn_at_start: Vector3::zeros(),
                    waypoints: std::slice::from_ref(&waypoint),
                    config: &TofOptConfig::default(),
                    propagator: &propagator,
                };
                let period_s = chief.period().unwrap();
                for periods in [0.7, 1.3, 2.6] {
                    let tof_s = periods * period_s;
                    let search = Search::new(&problem, tof_s, tof_s, 1.0).unwrap();
                    let to = search.node_at(0, 0).unwrap();
                    let linear = search.leg_burns(&search.start, &to).unwrap();
                    let solved = solve_leg(
                        &start,
                        &waypoint.position_ric_km,
                        &waypoint.velocity_ric_km_s.unwrap(),
                        tof_s,
                        &TargetingConfig::default(),
                        &propagator,
                    )
                    .unwrap();
                    let departure = solved.departure_maneuver.dv_ric_km_s;
                    let arrival = solved.arrival_maneuver.dv_ric_km_s;
                    let error = (linear.departure_dv_ric_km_s - departure)
                        .norm()
                        .max((linear.arrival_dv_ric_km_s - arrival).norm());
                    let relative = error / solved.total_dv_km_s;
                    assert!(
                        relative < LINEAR_BURN_RELATIVE_TOL,
                        "e = {}, {periods} periods: {relative:.1e}",
                        chief.e
                    );
                }
            }
        }
    }
}
