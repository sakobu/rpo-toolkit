//! Two-burn waypoint targeting via Newton-Raphson shooting in ROE space.
//!
//! Solves for departure and arrival Δv that transfer between ROE states
//! while hitting a target RIC position/velocity, using the
//! [`PropagationModel`] for the forward model.

use nalgebra::{SMatrix, Vector3};

use crate::elements::gve::apply_maneuver;
use crate::elements::roe_to_ric::{ric_position_to_roe, roe_to_ric};
use crate::propagation::propagator::{PropagatedState, PropagationModel};
use crate::types::{DepartureState, QuasiNonsingularROE};

use super::config::{TargetingConfig, TofOptConfig};
use super::errors::MissionError;
use super::types::{Maneuver, ManeuverLeg};

/// Step of the central differences over the departure Δv (km/s), 1 cm/s.
///
/// Small against orbital speed, so truncation is about 1e-10 of the derivative
/// per orbit of coast. Moves the arrival by tens of meters or more, against
/// rounding of about 1e-8 km.
const DV_DIFFERENCE_STEP_KM_S: f64 = 1e-5;

/// SVD pseudo-inverse regularization epsilon for near-singular Jacobians.
///
/// Chosen four orders of magnitude below the default
/// `TargetingConfig::position_tol_km = 1e-6` (= 1 mm) convergence tolerance.
/// Below this cutoff, Newton-step directions along degenerate singular values
/// are numerically indistinguishable from zero relative to the termination
/// criterion, so zeroing them is safe.
const JACOBIAN_PINV_TOL: f64 = 1e-10;

/// Most times a Newton step is halved before the solver gives up.
///
/// 2^-20 of a step at the 1 km/s cap is 1 mm/s. A direction that does not reduce
/// the miss distance at that length does not lead to the target.
const MAX_STEP_HALVINGS: u32 = 20;

/// Golden-section bracket half-width in orbital periods around the best
/// multi-start TOF.
///
/// Set to half the multi-start grid spacing (1 period). This guarantees the
/// refinement window covers the full interval between two adjacent seeds
/// without overlap, so any local minimum within ±0.5 periods of the best
/// seed is reachable by golden-section search.
const TOF_REFINE_HALF_WINDOW: f64 = 0.5;

/// Golden ratio for golden-section TOF refinement: (√5 − 1) / 2.
const GOLDEN_RATIO: f64 = 0.618_033_988_749_894_9;

/// Strategy for determining arrival velocity at a waypoint.
///
/// Controls how the targeting solver and TOF optimizer derive the
/// target velocity for position-only waypoints.
#[derive(Debug, Clone)]
pub enum ArrivalVelocityStrategy {
    /// User-specified fixed velocity target (km/s, RIC).
    Fixed(Vector3<f64>),
    /// Arrival velocity of the smallest relative orbit through the target.
    ///
    /// Recomputed per TOF evaluation in the golden-section optimizer, because
    /// it depends on where the chief is at arrival. See [`ric_position_to_roe`].
    MinimumNorm,
}

impl ArrivalVelocityStrategy {
    /// Resolve this strategy to a concrete velocity vector.
    ///
    /// For [`Fixed`](Self::Fixed), returns the stored velocity.
    /// For [`MinimumNorm`](Self::MinimumNorm), propagates the departure state
    /// forward by `tof_s` and derives the velocity of the minimum-norm ROE there.
    ///
    /// # Invariants
    /// - For `MinimumNorm`: `tof_s > 0`, `departure.chief` valid mean elements
    /// - For `Fixed`: none (returns stored value directly)
    ///
    /// # Errors
    ///
    /// Returns `MissionError::Ric` if the position has no minimum-norm ROE.
    pub fn resolve(
        &self,
        departure: &DepartureState,
        target_position_ric_km: &Vector3<f64>,
        tof_s: f64,
        propagator: &PropagationModel,
    ) -> Result<Vector3<f64>, MissionError> {
        match self {
            Self::Fixed(v) => Ok(*v),
            Self::MinimumNorm => compute_minimum_norm_arrival_velocity(
                departure, target_position_ric_km, tof_s, propagator,
            ),
        }
    }
}

/// Derive the minimum-norm arrival velocity for a position-only waypoint.
///
/// This is the natural relative velocity of a deputy on the minimum-norm ROE
/// through the target position ([`ric_position_to_roe`]). Arriving with it
/// leaves the deputy on the relative orbit closest to the chief's.
///
/// # Invariants
/// - `tof_s > 0` (non-positive TOF produces undefined propagation)
/// - `departure.chief.a_km > 0` and `0 <= departure.chief.e < 1`
///
/// # Errors
/// Returns `MissionError::Ric` if the position has no minimum-norm ROE, or
/// `MissionError::Conversion` if chief elements are invalid.
fn compute_minimum_norm_arrival_velocity(
    departure: &DepartureState,
    target_position_ric_km: &Vector3<f64>,
    tof_s: f64,
    propagator: &PropagationModel,
) -> Result<Vector3<f64>, MissionError> {
    // Only the chief at arrival matters here, not the propagated deputy.
    let arrival = propagator.propagate(
        &departure.roe, &departure.chief, departure.epoch, tof_s,
    )?;
    let target_roe = ric_position_to_roe(target_position_ric_km, &arrival.chief_mean)?;
    Ok(roe_to_ric(&target_roe, &arrival.chief_mean)?.velocity_ric_km_s)
}

/// Clamp each component of a vector to `[-cap, cap]`.
fn clamp_dv(dv: &Vector3<f64>, cap: f64) -> Vector3<f64> {
    Vector3::new(
        dv.x.clamp(-cap, cap),
        dv.y.clamp(-cap, cap),
        dv.z.clamp(-cap, cap),
    )
}

/// Forward model: apply departure Δv, propagate, compute arrival state.
///
/// Returns the propagated arrival state and the post-departure ROE.
fn forward_model(
    departure: &DepartureState,
    dv1: &Vector3<f64>,
    tof_s: f64,
    propagator: &PropagationModel,
) -> Result<(PropagatedState, QuasiNonsingularROE), MissionError> {
    let post_dv1_roe = apply_maneuver(&departure.roe, dv1, &departure.chief)?;
    let state = propagator.propagate(&post_dv1_roe, &departure.chief, departure.epoch, tof_s)?;
    Ok((state, post_dv1_roe))
}

/// Derivative of the arrival position with respect to the departure Δv (s).
///
/// Central differences of [`forward_model`], so it matches the model that the
/// iteration solves for any eccentricity, separation and propagation model.
fn position_jacobian(
    departure: &DepartureState,
    dv1: &Vector3<f64>,
    tof_s: f64,
    propagator: &PropagationModel,
) -> Result<SMatrix<f64, 3, 3>, MissionError> {
    let mut jacobian = SMatrix::<f64, 3, 3>::zeros();
    for j in 0..3 {
        let mut step = Vector3::zeros();
        step[j] = DV_DIFFERENCE_STEP_KM_S;
        let (above, _) = forward_model(departure, &(dv1 + step), tof_s, propagator)?;
        let (below, _) = forward_model(departure, &(dv1 - step), tof_s, propagator)?;
        let column = (above.ric.position_ric_km - below.ric.position_ric_km)
            / (2.0 * DV_DIFFERENCE_STEP_KM_S);
        jacobian.set_column(j, &column);
    }
    Ok(jacobian)
}

/// Newton step that removes a position error (km/s).
///
/// Where the arrival position does not respond to some Δv direction, as for
/// radial and cross-track offsets after a whole number of orbits, the
/// pseudo-inverse leaves that direction alone.
fn newton_step(
    jacobian: &SMatrix<f64, 3, 3>,
    position_error_km: &Vector3<f64>,
) -> Result<Vector3<f64>, MissionError> {
    if let Some(inverse) = jacobian.try_inverse() {
        return Ok(inverse * position_error_km);
    }
    let pseudo_inverse = jacobian
        .svd(true, true)
        .pseudo_inverse(JACOBIAN_PINV_TOL)
        .map_err(|_| MissionError::SingularJacobian)?;
    Ok(pseudo_inverse * position_error_km)
}

/// Output of a converged Newton-Raphson iteration.
struct ConvergedSolution {
    /// Departure delta-v found by the solver.
    dv1: Vector3<f64>,
    /// ROE state immediately after the departure burn.
    post_dep_roe: QuasiNonsingularROE,
    /// Propagated state at arrival.
    arrival: PropagatedState,
    /// Number of Newton-Raphson iterations used (1-indexed).
    iterations: u32,
    /// Final position error at convergence (km).
    position_error_km: f64,
    /// Target RIC position that was solved for.
    target_position: Vector3<f64>,
    /// Target RIC velocity that was solved for.
    target_velocity: Vector3<f64>,
}

/// Core Newton-Raphson shooting loop for two-burn transfer targeting.
///
/// Finds departure Δv₁ that hits `target_position` in RIC space after
/// propagation by `tof_s`. Returns the converged solution; callers decide
/// whether to build a full [`ManeuverLeg`] or extract cost only.
///
/// # Invariants
/// - `tof_s > 0` (non-positive TOF produces undefined propagation)
/// - `departure.chief.a_km > 0` and `0 <= departure.chief.e < 1`
/// - `config.max_iterations > 0`
/// - `tof_s` away from whole orbital periods for radial and cross-track offsets
///
/// # Singularities
/// After a whole number of orbits a burn hardly changes the radial and
/// cross-track position. Such an offset is then out of reach at any sensible
/// cost, and the solver returns `TargetingConvergence` with the miss that is left.
///
/// # Errors
/// Returns `MissionError::TargetingConvergence` if the solver fails to converge,
/// or `MissionError::SingularJacobian` if the Jacobian cannot be inverted.
fn newton_raphson_solve(
    departure: &DepartureState,
    target_position: &Vector3<f64>,
    target_velocity: &Vector3<f64>,
    tof_s: f64,
    config: &TargetingConfig,
    propagator: &PropagationModel,
) -> Result<ConvergedSolution, MissionError> {
    // Start from the coast without a burn: the first step solves the linear problem.
    let mut dv1 = Vector3::zeros();
    let (mut arrival, mut post_dep_roe) = forward_model(departure, &dv1, tof_s, propagator)?;
    let mut position_error_km = (target_position - arrival.ric.position_ric_km).norm();
    let max_iter = f64::from(config.max_iterations.max(1));

    for iter in 0..config.max_iterations {
        if position_error_km < config.position_tol_km {
            return Ok(ConvergedSolution {
                dv1,
                post_dep_roe,
                arrival,
                iterations: iter + 1,
                position_error_km,
                target_position: *target_position,
                target_velocity: *target_velocity,
            });
        }

        // Position residual only: the arrival burn corrects the velocity
        let residual_km = target_position - arrival.ric.position_ric_km;
        let jacobian = position_jacobian(departure, &dv1, tof_s, propagator)?;
        let full_step = newton_step(&jacobian, &residual_km)?;

        // Damping: ramp from initial_damping to 1.0
        let progress = f64::from(iter) / max_iter;
        let mut step_fraction =
            config.initial_damping + (1.0 - config.initial_damping) * progress;

        // Halve the step until it brings the arrival closer to the target
        let mut improved = false;
        for _ in 0..MAX_STEP_HALVINGS {
            let trial_dv = clamp_dv(&(dv1 + step_fraction * full_step), config.dv_cap_km_s);
            step_fraction *= 0.5;
            // A burn so large that the deputy orbit is not elliptic is only too long a step
            let Ok((trial, trial_roe)) = forward_model(departure, &trial_dv, tof_s, propagator)
            else {
                continue;
            };
            let trial_error_km = (target_position - trial.ric.position_ric_km).norm();
            if trial_error_km < position_error_km {
                (dv1, arrival, post_dep_roe) = (trial_dv, trial, trial_roe);
                position_error_km = trial_error_km;
                improved = true;
                break;
            }
        }
        if !improved {
            return Err(MissionError::TargetingConvergence {
                final_error_km: position_error_km,
                iterations: iter + 1,
            });
        }
    }

    Err(MissionError::TargetingConvergence {
        final_error_km: position_error_km,
        iterations: config.max_iterations,
    })
}

/// Solve a single two-burn transfer leg using Newton-Raphson shooting.
///
/// Finds departure Δv₁ (to hit target position) and arrival Δv₂ (to match
/// target velocity). The departure burn is optimized via Newton-Raphson on
/// the position residual; the arrival burn corrects the remaining velocity error.
///
/// # Invariants
/// - `tof_s > 0` (non-positive TOF produces undefined propagation)
/// - `departure.chief.a_km > 0` and `0 <= departure.chief.e < 1`
/// - `config.max_iterations > 0`
/// - `tof_s` away from whole orbital periods for radial and cross-track offsets
///
/// # Singularities
/// After a whole number of orbits a burn hardly changes the radial and
/// cross-track position. Such an offset is then out of reach at any sensible
/// cost, and the solver returns `TargetingConvergence` with the miss that is left.
///
/// # Arguments
/// * `departure` — Departure ROE state, chief elements, and epoch
/// * `target_position` — Target RIC position (km)
/// * `target_velocity` — Target RIC velocity (km/s)
/// * `tof_s` — Time of flight (seconds)
/// * `config` — Targeting solver configuration (tolerances, max iterations)
/// * `propagator` — Propagation model (J2 or J2+Drag)
///
/// # Errors
/// Returns `MissionError::TargetingConvergence` if the solver fails to converge,
/// or `MissionError::SingularJacobian` if the Jacobian cannot be inverted.
pub fn solve_leg(
    departure: &DepartureState,
    target_position: &Vector3<f64>,
    target_velocity: &Vector3<f64>,
    tof_s: f64,
    config: &TargetingConfig,
    propagator: &PropagationModel,
) -> Result<ManeuverLeg, MissionError> {
    let solution = newton_raphson_solve(
        departure, target_position, target_velocity, tof_s, config, propagator,
    )?;
    build_leg(departure, &solution, tof_s, config, propagator)
}

/// Cost-only variant: returns only the total Δv (km/s) without building
/// a full `ManeuverLeg`. Skips `build_leg` entirely — no trajectory,
/// epoch arithmetic, or ROE post-processing.
///
/// Used by [`optimize_tof`], where only `total_dv` is needed.
fn solve_leg_cost_only(
    departure: &DepartureState,
    target_position: &Vector3<f64>,
    target_velocity: &Vector3<f64>,
    tof_s: f64,
    config: &TargetingConfig,
    propagator: &PropagationModel,
) -> Result<f64, MissionError> {
    let burns =
        solve_leg_burns(departure, target_position, target_velocity, tof_s, config, propagator)?;
    Ok(burns.departure_dv_ric_km_s.norm() + burns.arrival_dv_ric_km_s.norm())
}

/// The two burns of a transfer, without the rest of a [`ManeuverLeg`].
pub(super) struct LegBurns {
    /// Burn at the start (km/s, RIC).
    pub(super) departure_dv_ric_km_s: Vector3<f64>,
    /// Burn at the waypoint (km/s, RIC).
    pub(super) arrival_dv_ric_km_s: Vector3<f64>,
}

/// Burns-only variant of [`solve_leg`], for searches that weigh many transfers.
pub(super) fn solve_leg_burns(
    departure: &DepartureState,
    target_position: &Vector3<f64>,
    target_velocity: &Vector3<f64>,
    tof_s: f64,
    config: &TargetingConfig,
    propagator: &PropagationModel,
) -> Result<LegBurns, MissionError> {
    let solution = newton_raphson_solve(
        departure, target_position, target_velocity, tof_s, config, propagator,
    )?;
    Ok(LegBurns {
        departure_dv_ric_km_s: solution.dv1,
        arrival_dv_ric_km_s: solution.target_velocity - solution.arrival.ric.velocity_ric_km_s,
    })
}

/// Build a [`ManeuverLeg`] from converged solver results.
fn build_leg(
    departure: &DepartureState,
    solution: &ConvergedSolution,
    tof_s: f64,
    config: &TargetingConfig,
    propagator: &PropagationModel,
) -> Result<ManeuverLeg, MissionError> {
    let arrival_epoch = departure.epoch + hifitime::Duration::from_seconds(tof_s);

    // Arrival Δv corrects velocity mismatch
    let dv2 = solution.target_velocity - solution.arrival.ric.velocity_ric_km_s;
    let post_arr_roe = apply_maneuver(&solution.arrival.roe, &dv2, &solution.arrival.chief_mean)?;

    let total_dv_km_s = solution.dv1.norm() + dv2.norm();

    let trajectory = propagator.propagate_with_steps(
        &solution.post_dep_roe,
        &departure.chief,
        departure.epoch,
        tof_s,
        config.trajectory_steps,
    )?;

    let from_position_ric_km = roe_to_ric(&departure.roe, &departure.chief)?.position_ric_km;

    Ok(ManeuverLeg {
        departure_maneuver: Maneuver {
            dv_ric_km_s: solution.dv1,
            epoch: departure.epoch,
        },
        arrival_maneuver: Maneuver {
            dv_ric_km_s: dv2,
            epoch: arrival_epoch,
        },
        tof_s,
        total_dv_km_s,
        pre_departure_roe: departure.roe,
        post_departure_roe: solution.post_dep_roe,
        departure_chief_mean: departure.chief,
        pre_arrival_roe: solution.arrival.roe,
        post_arrival_roe: post_arr_roe,
        arrival_chief_mean: solution.arrival.chief_mean,
        trajectory,
        from_position_ric_km,
        to_position_ric_km: solution.target_position,
        target_velocity_ric_km_s: solution.target_velocity,
        iterations: solution.iterations,
        position_error_km: solution.position_error_km,
        cola: None,
    })
}

/// Optimize the time of flight for a transfer leg using golden section search.
///
/// Searches over `[min_periods, max_periods]` orbital periods with multi-start.
///
/// # Invariants
/// - `departure.chief.a_km > 0` and `0 <= departure.chief.e < 1`
/// - `tof_config.min_periods > 0` and `tof_config.max_periods > tof_config.min_periods`
/// - `tof_config.num_starts > 0`
///
/// # Arguments
/// * `departure` — Departure ROE state, chief elements, and epoch
/// * `target_position` — Target RIC position (km)
/// * `velocity_strategy` — Arrival velocity strategy (fixed or minimum-norm)
/// * `targeting_config` — Targeting solver configuration
/// * `tof_config` — TOF optimization bounds and search configuration
/// * `propagator` — Propagation model (J2 or J2+Drag)
///
/// # Errors
/// Returns `MissionError::TofOptimizationFailure` if no valid TOF is found.
pub fn optimize_tof(
    departure: &DepartureState,
    target_position: &Vector3<f64>,
    velocity_strategy: &ArrivalVelocityStrategy,
    targeting_config: &TargetingConfig,
    tof_config: &TofOptConfig,
    propagator: &PropagationModel,
) -> Result<(f64, ManeuverLeg), MissionError> {
    let period = departure.chief.period()?;
    let tof_min = tof_config.min_periods * period;
    let tof_max = tof_config.max_periods * period;
    let num_starts = f64::from(tof_config.num_starts);

    // Resolve velocity strategy with zero-velocity fallback for degenerate orbits.
    // The final solve at the optimal TOF uses `?` and will propagate any errors.
    let resolve_or_zero = |tof: f64| -> Vector3<f64> {
        velocity_strategy
            .resolve(departure, target_position, tof, propagator)
            .unwrap_or_else(|_| Vector3::zeros())
    };

    // Multi-start: evaluate at equally spaced TOFs
    let mut best_tof = None;
    let mut best_dv = f64::INFINITY;

    for k in 0..tof_config.num_starts {
        let frac = (f64::from(k) + 0.5) / num_starts;
        let tof = tof_min + frac * (tof_max - tof_min);

        let target_vel = resolve_or_zero(tof);
        if let Ok(dv) = solve_leg_cost_only(
            departure,
            target_position,
            &target_vel,
            tof,
            targeting_config,
            propagator,
        ) && dv < best_dv
        {
            best_dv = dv;
            best_tof = Some(tof);
        }
    }

    let center_tof = best_tof.ok_or(MissionError::TofOptimizationFailure {
        min_tof: tof_min,
        max_tof: tof_max,
        num_starts: tof_config.num_starts,
    })?;

    // Golden section search around best TOF
    let golden = GOLDEN_RATIO;
    let mut lo = (center_tof - TOF_REFINE_HALF_WINDOW * period).max(tof_min);
    let mut hi = (center_tof + TOF_REFINE_HALF_WINDOW * period).min(tof_max);

    let eval = |tof: f64| -> f64 {
        let target_vel = resolve_or_zero(tof);
        solve_leg_cost_only(
            departure,
            target_position,
            &target_vel,
            tof,
            targeting_config,
            propagator,
        )
        .unwrap_or(f64::INFINITY)
    };

    let mut c = hi - golden * (hi - lo);
    let mut d = lo + golden * (hi - lo);
    let mut f_c = eval(c);
    let mut f_d = eval(d);

    while (hi - lo) > tof_config.tol_s {
        if f_c < f_d {
            hi = d;
            d = c;
            f_d = f_c;
            c = hi - golden * (hi - lo);
            f_c = eval(c);
        } else {
            lo = c;
            c = d;
            f_c = f_d;
            d = lo + golden * (hi - lo);
            f_d = eval(d);
        }
    }

    let optimal_tof = lo.midpoint(hi);
    let target_vel = velocity_strategy.resolve(
        departure, target_position, optimal_tof, propagator,
    )?;
    let leg = solve_leg(
        departure,
        target_position,
        &target_vel,
        optimal_tof,
        targeting_config,
        propagator,
    )?;

    Ok((optimal_tof, leg))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::propagation::propagator::PropagationModel;
    use crate::elements::eci_ric_dcm::{eci_to_ric_relative, ric_to_eci_dv};
    use crate::elements::roe_to_ric::states_from_roe;
    use crate::mission::config::ROE_THRESHOLD_DEFAULT;
    use crate::propagation::j2_numerical::propagate_j2_numerical;
    use crate::test_helpers::{
        iss_like_elements, koenig_table2_case1, koenig_table2_case2, koenig_table2_case3,
    };
    use crate::types::{MeanElements, QuasiNonsingularROE, StateVector};
    use hifitime::Epoch;

    /// Tolerance for deterministic Δv reproducibility: same inputs through the
    /// same code path must produce bitwise-identical results.
    /// Limited only by f64 representation noise — no independent evaluation.
    const DETERMINISTIC_DV_TOL: f64 = 1e-14;

    /// Extremely tight position tolerance (km) used to force targeting
    /// non-convergence in a single iteration. No real mission would use this;
    /// it exists solely to exercise the `TargetingConvergence` error path.
    const FORCED_NONCONVERGENCE_TOL_KM: f64 = 1e-12;

    /// Minimum detectable nonzero signal from minimum-norm velocity derivation.
    /// Velocities for non-trivial position offsets are O(1e-4) km/s; 1e-10 is well below.
    const MINIMUM_NORM_SIGNAL_FLOOR: f64 = 1e-10;

    /// Exact-match tolerance for strategy resolution that returns its stored value.
    /// No computation involved — limited only by f64 representation noise.
    const STRATEGY_IDENTITY_TOL: f64 = 1e-15;

    /// Optimality margin for TOF search: 1% slack accounts for golden-section
    /// discretization (bracket half-width = 0.5 periods, ~20 evaluations).
    const TOF_OPT_MARGIN_FACTOR: f64 = 1.01;

    /// Largest distance between a planned and a numerically flown leg (km).
    /// The cause is the first-order mean to osculating transformation, which
    /// leaves out terms in J2 squared: the distance falls 100 times when J2 is
    /// cut 10 times. Largest measured: 0.94 m, on the 20 km hop at `e = 0.005`.
    const FLOWN_LEG_TOL_KM: f64 = 2e-3;

    /// The same from the edge of the proximity regime, about 34 km in LEO (km).
    /// The cause is the same and grows with the separation. Largest measured:
    /// 3.7 m, from a semi-major axis offset of -0.005 at `e = 0.005`.
    const FLOWN_LEG_AT_LIMIT_TOL_KM: f64 = 5e-3;

    fn test_epoch() -> Epoch {
        crate::test_helpers::test_epoch()
    }

    fn zero_roe() -> QuasiNonsingularROE {
        QuasiNonsingularROE::default()
    }

    /// V-bar to V-bar transfer (along-track only).
    #[test]
    fn vbar_to_vbar_transfer() {
        let chief = iss_like_elements();
        let epoch = test_epoch();
        let period = std::f64::consts::TAU / chief.mean_motion().unwrap();
        let propagator = PropagationModel::J2Stm;
        let config = TargetingConfig::default();
        let departure = DepartureState { roe: zero_roe(), chief, epoch };

        let target_pos = Vector3::new(0.0, 5.0, 0.0);
        let target_vel = Vector3::zeros();

        let leg = solve_leg(
            &departure, &target_pos, &target_vel, period, &config, &propagator,
        )
        .expect("V-bar to V-bar should converge");

        assert!(leg.total_dv_km_s > 0.0, "Transfer should require nonzero Δv");
        assert!(leg.total_dv_km_s < 0.1, "Δv should be small for 5 km transfer");
    }

    /// V-bar to R-bar transfer (half-period TOF avoids CW singularity).
    #[test]
    fn vbar_to_rbar_transfer() {
        let chief = iss_like_elements();
        let epoch = test_epoch();
        let period = std::f64::consts::TAU / chief.mean_motion().unwrap();
        let propagator = PropagationModel::J2Stm;
        let config = TargetingConfig::default();
        let departure = DepartureState { roe: zero_roe(), chief, epoch };

        let target_pos = Vector3::new(2.0, 0.0, 0.0);
        let target_vel = Vector3::zeros();

        let leg = solve_leg(
            &departure, &target_pos, &target_vel, period * 0.5, &config, &propagator,
        )
        .expect("V-bar to R-bar should converge");

        assert!(leg.total_dv_km_s > 0.0);
    }

    /// 3D target (all RIC components nonzero, 0.75-period TOF).
    #[test]
    fn three_d_target() {
        let chief = iss_like_elements();
        let epoch = test_epoch();
        let period = std::f64::consts::TAU / chief.mean_motion().unwrap();
        let propagator = PropagationModel::J2Stm;
        let config = TargetingConfig::default();

        let roe0 = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.001,
            dex: 0.0,
            dey: 0.0,
            dix: 0.0,
            diy: 0.0,
        };
        let departure = DepartureState { roe: roe0, chief, epoch };
        let target_pos = Vector3::new(1.0, 3.0, 0.5);
        let target_vel = Vector3::zeros();

        let leg = solve_leg(
            &departure, &target_pos, &target_vel, period * 0.75, &config, &propagator,
        )
        .expect("3D target should converge");

        assert!(leg.total_dv_km_s > 0.0);
    }

    /// Verify convergence: arrival position matches target within tolerance.
    #[test]
    fn convergence_check() {
        let chief = iss_like_elements();
        let epoch = test_epoch();
        let period = std::f64::consts::TAU / chief.mean_motion().unwrap();
        let propagator = PropagationModel::J2Stm;
        let config = TargetingConfig::default();
        let departure = DepartureState { roe: zero_roe(), chief, epoch };

        let target_pos = Vector3::new(0.0, 5.0, 0.0);
        let target_vel = Vector3::zeros();

        let leg = solve_leg(
            &departure, &target_pos, &target_vel, period, &config, &propagator,
        )
        .expect("should converge");

        // Verify by propagating with the computed Δv
        let post_dep = apply_maneuver(&departure.roe, &leg.departure_maneuver.dv_ric_km_s, &chief).unwrap();
        let state = propagator.propagate(&post_dep, &chief, epoch, period).unwrap();
        let pos_err = (state.ric.position_ric_km - target_pos).norm();

        assert!(
            pos_err < config.position_tol_km * 10.0,
            "Arrival position error should be small, got {pos_err} km"
        );
    }

    fn leg_test_chiefs() -> [MeanElements; 4] {
        [iss_like_elements(), koenig_table2_case1(), koenig_table2_case2(), koenig_table2_case3()]
    }

    /// Plan a leg of 0.8 periods and fly it in a numerical J2 propagation of both
    /// spacecraft, which shares nothing with the planner but the burns. Returns
    /// the largest distance between the two paths (km).
    fn flown_leg_error_km(
        roe: QuasiNonsingularROE,
        chief: MeanElements,
        target_ric_km: &Vector3<f64>,
    ) -> f64 {
        let departure = DepartureState { roe, chief, epoch: test_epoch() };
        let tof_s = 0.8 * chief.period().unwrap();
        let leg = solve_leg(
            &departure, target_ric_km, &Vector3::zeros(), tof_s,
            &TargetingConfig::default(), &PropagationModel::J2Stm,
        )
        .unwrap();

        let start = states_from_roe(&roe, &chief).unwrap();
        let burned = StateVector {
            velocity_eci_km_s: start.deputy.velocity_eci_km_s
                + ric_to_eci_dv(&leg.departure_maneuver.dv_ric_km_s, &start.chief).unwrap(),
            ..start.deputy
        };
        let samples = u32::try_from(leg.trajectory.len() - 1).unwrap();
        let chief_flown = propagate_j2_numerical(&start.chief, tof_s, samples).unwrap();
        let deputy_flown = propagate_j2_numerical(&burned, tof_s, samples).unwrap();
        leg.trajectory
            .iter()
            .zip(chief_flown.iter().zip(&deputy_flown))
            .map(|(planned, (c, d))| {
                let flown = eci_to_ric_relative(c, d).unwrap();
                (flown.position_ric_km - planned.ric.position_ric_km).norm()
            })
            .fold(0.0, f64::max)
    }

    #[test]
    fn planned_leg_is_flown_as_planned() {
        for chief in leg_test_chiefs() {
            for (from_km, target) in
                [(5.0, Vector3::new(0.5, 2.0, 0.5)), (-20.0, Vector3::new(-2.0, 10.0, 3.0))]
            {
                let roe =
                    QuasiNonsingularROE { dlambda: from_km / chief.a_km, ..Default::default() };
                let error_km = flown_leg_error_km(roe, chief, &target);
                assert!(error_km < FLOWN_LEG_TOL_KM, "e = {}, from {from_km} km: {error_km} km", chief.e);
            }
        }
    }

    /// The same from the edge of the proximity regime, in every element that
    /// [`classify_separation`](crate::mission::planning::classify_separation)
    /// limits, and as far along-track. The leg halves the relative position.
    #[test]
    fn leg_from_the_proximity_limit_is_flown_as_planned() {
        let limit = ROE_THRESHOLD_DEFAULT;
        let zero = QuasiNonsingularROE::default();
        for chief in leg_test_chiefs() {
            for roe in [
                QuasiNonsingularROE { da: limit, ..zero },
                QuasiNonsingularROE { da: -limit, ..zero },
                QuasiNonsingularROE { dex: limit, ..zero },
                QuasiNonsingularROE { dey: limit, ..zero },
                QuasiNonsingularROE { dix: limit, ..zero },
                QuasiNonsingularROE { dlambda: limit, ..zero },
                QuasiNonsingularROE { dlambda: -limit, ..zero },
            ] {
                let target_ric_km = roe_to_ric(&roe, &chief).unwrap().position_ric_km / 2.0;
                let error_km = flown_leg_error_km(roe, chief, &target_ric_km);
                assert!(error_km < FLOWN_LEG_AT_LIMIT_TOL_KM, "e = {}, {roe:?}: {error_km} km", chief.e);
            }
        }
    }

    /// After a whole orbit a radial offset hardly responds to a burn, so such a
    /// leg is refused, with the miss that remains, rather than planned with a
    /// burn of hundreds of m/s that the linear model wrongly called a solution.
    #[test]
    fn whole_orbit_radial_leg_is_refused() {
        let chief = iss_like_elements();
        let departure = DepartureState { roe: zero_roe(), chief, epoch: test_epoch() };
        let target = Vector3::new(0.5, 0.0, 0.0);
        let result = solve_leg(
            &departure, &target, &Vector3::zeros(), chief.period().unwrap(),
            &TargetingConfig::default(), &PropagationModel::J2Stm,
        );
        let Err(MissionError::TargetingConvergence { final_error_km, .. }) = result else {
            panic!("expected TargetingConvergence, got {result:?}");
        };
        assert!(final_error_km <= target.norm(), "miss grew to {final_error_km} km");
    }

    /// Deterministic: same inputs produce same outputs.
    #[test]
    fn deterministic() {
        let chief = iss_like_elements();
        let epoch = test_epoch();
        let period = std::f64::consts::TAU / chief.mean_motion().unwrap();
        let propagator = PropagationModel::J2Stm;
        let config = TargetingConfig::default();
        let departure = DepartureState { roe: zero_roe(), chief, epoch };

        let target_pos = Vector3::new(0.0, 5.0, 0.0);
        let target_vel = Vector3::zeros();

        let leg1 = solve_leg(
            &departure, &target_pos, &target_vel, period, &config, &propagator,
        )
        .expect("should converge");
        let leg2 = solve_leg(
            &departure, &target_pos, &target_vel, period, &config, &propagator,
        )
        .expect("should converge");

        assert!(
            (leg1.total_dv_km_s - leg2.total_dv_km_s).abs() < DETERMINISTIC_DV_TOL,
            "Same inputs should give same Δv"
        );
    }

    /// TOF optimization: optimal TOF should have lower Δv than endpoints.
    #[test]
    fn tof_opt_lower_than_endpoints() {
        let chief = iss_like_elements();
        let epoch = test_epoch();
        let propagator = PropagationModel::J2Stm;
        let config = TargetingConfig::default();
        let tof_config = TofOptConfig::default();
        let period = std::f64::consts::TAU / chief.mean_motion().unwrap();
        let departure = DepartureState { roe: zero_roe(), chief, epoch };

        let target_pos = Vector3::new(0.0, 5.0, 0.0);
        let target_vel = Vector3::zeros();

        let strategy = ArrivalVelocityStrategy::Fixed(target_vel);
        let (opt_tof, opt_leg) = optimize_tof(
            &departure, &target_pos, &strategy, &config, &tof_config, &propagator,
        )
        .expect("TOF optimization should succeed");

        // Check endpoints
        if let Ok(ref leg_min) = solve_leg(
            &departure, &target_pos, &target_vel,
            tof_config.min_periods * period, &config, &propagator,
        ) {
            assert!(
                opt_leg.total_dv_km_s <= leg_min.total_dv_km_s * TOF_OPT_MARGIN_FACTOR,
                "Optimal Δv ({}) should be ≤ min-period Δv ({})",
                opt_leg.total_dv_km_s,
                leg_min.total_dv_km_s,
            );
        }
        if let Ok(ref leg_max) = solve_leg(
            &departure, &target_pos, &target_vel,
            tof_config.max_periods * period, &config, &propagator,
        ) {
            assert!(
                opt_leg.total_dv_km_s <= leg_max.total_dv_km_s * TOF_OPT_MARGIN_FACTOR,
                "Optimal Δv ({}) should be ≤ max-period Δv ({})",
                opt_leg.total_dv_km_s,
                leg_max.total_dv_km_s,
            );
        }

        assert!(opt_tof > 0.0, "Optimal TOF should be positive");
    }

    /// Simple geometry: optimal TOF near 1 period for coplanar V-bar transfer.
    #[test]
    fn tof_opt_near_one_period() {
        let chief = iss_like_elements();
        let epoch = test_epoch();
        let propagator = PropagationModel::J2Stm;
        let config = TargetingConfig::default();
        let tof_config = TofOptConfig::default();
        let period = std::f64::consts::TAU / chief.mean_motion().unwrap();
        let departure = DepartureState { roe: zero_roe(), chief, epoch };

        let target_pos = Vector3::new(0.0, 5.0, 0.0);
        let target_vel = Vector3::zeros();

        let strategy = ArrivalVelocityStrategy::Fixed(target_vel);
        let (opt_tof, _) = optimize_tof(
            &departure, &target_pos, &strategy, &config, &tof_config, &propagator,
        )
        .expect("TOF optimization should succeed");

        assert!(
            opt_tof > 0.3 * period && opt_tof < 3.5 * period,
            "Optimal TOF ({opt_tof:.0} s) should be in search range"
        );
    }

    /// `TargetingConvergence`: `max_iterations=1` with a large target should not converge.
    #[test]
    fn targeting_convergence_failure() {
        let chief = iss_like_elements();
        let epoch = test_epoch();
        let period = std::f64::consts::TAU / chief.mean_motion().unwrap();
        let propagator = PropagationModel::J2Stm;
        let config = TargetingConfig {
            max_iterations: 1,
            position_tol_km: FORCED_NONCONVERGENCE_TOL_KM,
            ..TargetingConfig::default()
        };
        let departure = DepartureState { roe: zero_roe(), chief, epoch };

        // Large target
        let target_pos = Vector3::new(50.0, 100.0, 20.0);
        let target_vel = Vector3::zeros();

        let result = solve_leg(
            &departure, &target_pos, &target_vel, period * 0.75, &config, &propagator,
        );
        assert!(
            matches!(result, Err(MissionError::TargetingConvergence { .. })),
            "Should fail to converge with max_iterations=1 and tight tolerance, got {result:?}"
        );
    }

    /// Newton converges quadratically from the coast: the first step is off by
    /// the curvature of the map, meters for a 5 km leg, and the second by less
    /// than the tolerance. The third pass confirms it.
    #[test]
    fn converges_in_two_newton_steps() {
        let chief = iss_like_elements();
        let epoch = test_epoch();
        let period = std::f64::consts::TAU / chief.mean_motion().unwrap();
        let propagator = PropagationModel::J2Stm;
        let config = TargetingConfig {
            max_iterations: 3,
            ..TargetingConfig::default()
        };
        let departure = DepartureState { roe: zero_roe(), chief, epoch };

        let target_pos = Vector3::new(0.0, 5.0, 0.0);
        let target_vel = Vector3::zeros();

        let result = solve_leg(
            &departure, &target_pos, &target_vel, period * 0.75, &config, &propagator,
        );
        assert!(
            result.is_ok(),
            "should converge in 2 steps, got: {result:?}"
        );
    }

    /// Minimum-norm velocity is nonzero for a non-origin target position.
    #[test]
    fn compute_min_norm_arrival_velocity_nonzero_for_offset() {
        let departure = DepartureState {
            roe: QuasiNonsingularROE::default(),
            chief: iss_like_elements(),
            epoch: Epoch::from_gregorian_utc(2024, 1, 1, 0, 0, 0, 0),
        };
        let target_position = Vector3::new(0.5, 1.0, 0.3);
        let tof_s = departure.chief.period().unwrap() * 0.75;
        let propagator = PropagationModel::J2Stm;

        let vel = compute_minimum_norm_arrival_velocity(
            &departure, &target_position, tof_s, &propagator,
        ).unwrap();

        assert!(vel.norm() > MINIMUM_NORM_SIGNAL_FLOOR,
            "minimum-norm velocity should be non-zero for offset target, got {}", vel.norm());
    }

    /// Fixed strategy resolves to its stored value without computation.
    #[test]
    fn arrival_strategy_fixed_resolves_to_value() {
        let v = Vector3::new(0.001, 0.0, 0.0);
        let strategy = ArrivalVelocityStrategy::Fixed(v);
        let departure = DepartureState {
            roe: QuasiNonsingularROE::default(),
            chief: iss_like_elements(),
            epoch: Epoch::from_gregorian_utc(2024, 1, 1, 0, 0, 0, 0),
        };
        let propagator = PropagationModel::J2Stm;
        let tof_s = departure.chief.period().unwrap() * 0.75;
        let resolved = strategy.resolve(
            &departure, &Vector3::zeros(), tof_s, &propagator,
        ).unwrap();
        assert!((resolved - v).norm() < STRATEGY_IDENTITY_TOL);
    }

    /// `MinimumNorm` TOF optimization produces Δv ≤ zero-velocity baseline.
    #[test]
    fn optimize_tof_minimum_norm_cheaper_than_zero_velocity() {
        let departure = DepartureState {
            roe: QuasiNonsingularROE::default(),
            chief: iss_like_elements(),
            epoch: Epoch::from_gregorian_utc(2024, 1, 1, 0, 0, 0, 0),
        };
        let target_position = Vector3::new(0.5, 2.0, 0.3);
        let config = TargetingConfig::default();
        let tof_config = TofOptConfig::default();
        let propagator = PropagationModel::J2Stm;

        let (_, leg_zero) = optimize_tof(
            &departure, &target_position,
            &ArrivalVelocityStrategy::Fixed(Vector3::zeros()),
            &config, &tof_config, &propagator,
        ).unwrap();

        let (_, leg_minnorm) = optimize_tof(
            &departure, &target_position,
            &ArrivalVelocityStrategy::MinimumNorm,
            &config, &tof_config, &propagator,
        ).unwrap();

        assert!(
            leg_minnorm.total_dv_km_s <= leg_zero.total_dv_km_s + MINIMUM_NORM_SIGNAL_FLOOR,
            "minimum-norm ({:.6} km/s) should be <= zero-velocity ({:.6} km/s)",
            leg_minnorm.total_dv_km_s, leg_zero.total_dv_km_s,
        );
    }

    /// `MinimumNorm` strategy resolves to a nonzero velocity for offset target.
    #[test]
    fn arrival_strategy_minimum_norm_resolves_nonzero() {
        let departure = DepartureState {
            roe: QuasiNonsingularROE::default(),
            chief: iss_like_elements(),
            epoch: Epoch::from_gregorian_utc(2024, 1, 1, 0, 0, 0, 0),
        };
        let target_position = Vector3::new(0.5, 1.0, 0.0);
        let tof_s = departure.chief.period().unwrap() * 0.75;
        let propagator = PropagationModel::J2Stm;
        let strategy = ArrivalVelocityStrategy::MinimumNorm;
        let resolved = strategy.resolve(
            &departure, &target_position, tof_s, &propagator,
        ).unwrap();
        assert!(resolved.norm() > MINIMUM_NORM_SIGNAL_FLOOR);
    }
}
