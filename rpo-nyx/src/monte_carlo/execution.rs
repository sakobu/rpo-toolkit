//! Per-sample execution and ensemble statistics collection.

use nalgebra::Vector3;
use rand::Rng;
use rand::SeedableRng;
use rand_chacha::ChaCha20Rng;

use rpo_core::constants::{MC_DEFAULT_COLLISION_THRESHOLD_KM, MIN_SPACECRAFT_MASS_KG};
use rpo_core::elements::eci_ric_dcm::eci_to_ric_relative;
use rpo_core::elements::keplerian_conversions::state_to_keplerian;
use rpo_core::mission::config::SafetyConfig;
use rpo_core::mission::monte_carlo::{
    EnsembleStatistics, ManeuverDispersion, MonteCarloMode, SampleResult, SpacecraftDispersion, StateDispersion,
};
use rpo_core::mission::monte_carlo::MonteCarloError as CoreMonteCarloError;
use rpo_core::types::{SpacecraftConfig, StateVector};

use nyx_space::md::prelude::SpacecraftDynamics;

use crate::nyx_bridge::{
    apply_impulse, pair_samples, propagate_through, FlownSafetySamples, LegSampling, SamplePlan,
};
use crate::run_control::FlightMeter;

use super::guidance::{Guidance, Replanner};
use super::sampling::{add_ric_error, disperse_maneuver, sample_distribution};
use super::statistics::{compute_dispersion_envelope, require_percentile_stats};
use super::types::{MonteCarloInput, SampleTrajectorySummary};
use super::MonteCarloError;

/// Random stream of the navigation errors, apart from stream 0 that draws the
/// initial state, the spacecraft and the burn errors.
const NAVIGATION_STREAM: u64 = 1;

/// Place of the coast after the departure burn in [`ManeuverLeg::segments`].
///
/// [`ManeuverLeg::segments`]: rpo_core::mission::types::ManeuverLeg::segments
const DEPARTURE_SEGMENT: usize = 0;

/// Place of the rejoin coast in [`ManeuverLeg::segments`], on a leg with a COLA.
///
/// [`ManeuverLeg::segments`]: rpo_core::mission::types::ManeuverLeg::segments
const REJOIN_SEGMENT: usize = 2;

/// Result of a single MC sample execution (internal).
pub(crate) struct SampleOutput {
    /// Lightweight result for the report.
    pub(crate) result: SampleResult,
    /// Projected trajectory summary for dispersion envelope computation.
    pub(crate) trajectory: SampleTrajectorySummary,
}

/// Accumulated results from propagating all mission legs with dispersed maneuvers.
struct LegPropagationResult {
    /// Total Δv magnitude across all maneuvers (km/s).
    total_dv_km_s: f64,
    /// Per-waypoint RIC miss distance (km).
    waypoint_miss_km: Vec<f64>,
    /// Flown samples for safety analysis.
    safety_samples: FlownSafetySamples,
}

/// Disperse the true deputy state at mission start and check that it is an orbit.
///
/// # Invariants
/// - `initial_chief` must define a RIC frame.
///
/// # Errors
/// - [`CoreMonteCarloError::NegativeSma`] / [`CoreMonteCarloError::InvalidEccentricity`]
///   if the dispersed state is not a bound orbit.
/// - As for [`add_ric_error`].
fn disperse_deputy_state<R: Rng>(
    initial_chief: &StateVector,
    initial_deputy: &StateVector,
    state_disp: Option<&StateDispersion>,
    sample_index: u32,
    rng: &mut R,
) -> Result<StateVector, MonteCarloError> {
    let dispersed = add_ric_error(initial_chief, initial_deputy, state_disp, rng)?;

    // Validity check: ensure dispersed state is a bound orbit
    let ke = state_to_keplerian(&dispersed).map_err(|_| {
        CoreMonteCarloError::NegativeSma {
            sample_index,
            a_km: 0.0,
        }
    })?;
    if ke.a_km <= 0.0 {
        return Err(CoreMonteCarloError::NegativeSma {
            sample_index,
            a_km: ke.a_km,
        }
        .into());
    }
    if ke.e >= 1.0 {
        return Err(CoreMonteCarloError::InvalidEccentricity {
            sample_index,
            e: ke.e,
        }
        .into());
    }

    Ok(dispersed)
}

/// Optionally disperse spacecraft configuration properties.
///
/// Samples additive deltas for drag coefficient, drag area, and dry mass
/// from the configured spacecraft dispersion. Clamps area to non-negative
/// and mass to [`MIN_SPACECRAFT_MASS_KG`].
///
/// Returns the nominal config unchanged if no spacecraft dispersion is configured.
///
/// # Errors
/// Sampling errors from [`sample_distribution`].
fn disperse_spacecraft<R: Rng>(
    nominal: &SpacecraftConfig,
    sc_disp: Option<&SpacecraftDispersion>,
    rng: &mut R,
) -> Result<SpacecraftConfig, MonteCarloError> {
    if let Some(disp) = sc_disp {
        Ok(SpacecraftConfig {
            coeff_drag: nominal.coeff_drag + sample_distribution(&disp.coeff_drag, rng)?,
            drag_area_m2: (nominal.drag_area_m2 + sample_distribution(&disp.drag_area_m2, rng)?)
                .max(0.0),
            dry_mass_kg: (nominal.dry_mass_kg + sample_distribution(&disp.dry_mass_kg, rng)?)
                .max(MIN_SPACECRAFT_MASS_KG),
            ..*nominal
        })
    } else {
        Ok(*nominal)
    }
}

/// Fly chief and deputy through all mission legs with burn errors.
///
/// Each leg is a burn and a full-physics coast. At a waypoint the arrival of one
/// leg and the departure of the next are commanded at the same instant, so they
/// are fired as one burn with one execution error (see
/// [`rpo_core::mission::burns`]). A COLA splits the coast with its two burns, each
/// with an execution error of its own. The [`Guidance`] chooses the burns, and the
/// miss is the true distance to the waypoint at arrival.
///
/// # Invariants
/// - `input.nominal_mission.legs` must be non-empty (caller responsibility).
/// - `input.almanac` must contain required frames and force models.
///
/// # Errors
/// - Maneuver dispersion errors from [`disperse_maneuver`].
/// - Errors of [`Guidance`].
/// - Nyx propagation or impulse application errors.
/// - [`CoreMonteCarloError::EmptyEnsemble`] if a trajectory segment is empty.
fn fly_legs<R: Rng>(
    input: &MonteCarloInput<'_>,
    dispersed_deputy: StateVector,
    guidance: &mut Guidance<'_, R>,
    sample_deputy_config: &SpacecraftConfig,
    rng: &mut R,
    dynamics: &SpacecraftDynamics,
    meter: &FlightMeter<'_>,
) -> Result<LegPropagationResult, MonteCarloError> {
    let maneuver_disp = input.config.dispersions.maneuver.as_ref();
    let traj_steps = input.config.trajectory_steps;
    let legs = &input.nominal_mission.legs;

    let mut chief_state = *input.initial_chief;
    let mut deputy_state = dispersed_deputy;
    let mut total_dv = 0.0_f64;
    // Commanded at arrival, fired together with the next departure
    let mut arrival_dv = Vector3::zeros();
    let mut waypoint_miss_km = Vec::with_capacity(legs.len());
    let mut elapsed_total_s = 0.0_f64;
    let mut safety_samples = FlownSafetySamples::default();
    let on_step = |step_s| meter.advance(step_s);

    for (leg_index, leg) in legs.iter().enumerate() {
        let sampling = LegSampling::new(&chief_state, leg.tof_s, traj_steps);
        let mut leg_samples = Vec::new();
        let mut leg_reported = Vec::new();
        for (k, segment) in guidance.segments(leg, leg_index, &chief_state).iter().enumerate() {
            let commanded_dv = match k {
                DEPARTURE_SEGMENT => arrival_dv + segment.burn.dv_ric_km_s,
                REJOIN_SEGMENT => guidance.rejoin_dv(leg, segment, &chief_state, &deputy_state)?,
                _ => segment.burn.dv_ric_km_s,
            };
            let dv = execute_burn(&commanded_dv, maneuver_disp, rng)?;
            deputy_state = apply_impulse(&deputy_state, &chief_state, &dv)?;
            total_dv += dv.norm();

            let SamplePlan { times_s, reported } =
                sampling.coast(segment.start_s, segment.duration_s);
            let fly = |from: &StateVector, config: &SpacecraftConfig| {
                propagate_through(from, &times_s, config, dynamics.clone(), input.almanac, &on_step)
            };
            let chief_traj = fly(&chief_state, input.chief_config)?;
            let deputy_traj = fly(&deputy_state, sample_deputy_config)?;
            leg_samples.extend(pair_samples(
                &chief_traj,
                &deputy_traj,
                elapsed_total_s + segment.start_s,
            ));
            leg_reported.extend(reported);

            chief_state =
                chief_traj.last().map(|ts| ts.state).ok_or(CoreMonteCarloError::EmptyEnsemble)?;
            deputy_state =
                deputy_traj.last().map(|ts| ts.state).ok_or(CoreMonteCarloError::EmptyEnsemble)?;
        }
        safety_samples.push_leg(leg_samples, &leg_reported);

        let arrival = eci_to_ric_relative(&chief_state, &deputy_state)?;
        waypoint_miss_km.push((arrival.position_ric_km - leg.to_position_ric_km).norm());

        arrival_dv = guidance.arrival_dv(leg, &chief_state, &deputy_state)?;

        elapsed_total_s += leg.tof_s;
    }
    total_dv += execute_burn(&arrival_dv, maneuver_disp, rng)?.norm();

    Ok(LegPropagationResult {
        total_dv_km_s: total_dv,
        waypoint_miss_km,
        safety_samples,
    })
}

/// The burn that is flown when `commanded_dv` is asked for (km/s, RIC).
fn execute_burn<R: Rng>(
    commanded_dv: &Vector3<f64>,
    dispersion: Option<&ManeuverDispersion>,
    rng: &mut R,
) -> Result<Vector3<f64>, MonteCarloError> {
    dispersion.map_or(Ok(*commanded_dv), |d| disperse_maneuver(commanded_dv, d, rng))
}

/// Execute a single Monte Carlo sample.
///
/// Propagates chief + deputy through nyx with dispersed initial state and
/// maneuver execution errors. [`Guidance`] decides which burns are commanded.
///
/// Navigation errors have a random stream of their own, so a sample starts from
/// the same true state with the same spacecraft in both modes.
///
/// # Invariants
/// - `input.initial_chief` and `input.initial_deputy` must represent bound orbits.
/// - `input.nominal_mission.legs` must be non-empty (caller responsibility).
/// - Dispersed state must remain a bound orbit (`a > 0`, `0 <= e < 1`) or
///   an error is returned for this sample.
///
/// # Errors
/// - [`CoreMonteCarloError::NegativeSma`] / [`CoreMonteCarloError::InvalidEccentricity`]
///   if state dispersion produces an unbound orbit.
/// - [`CoreMonteCarloError::NegativeSigma`] / [`CoreMonteCarloError::NegativeHalfWidth`]
///   if dispersion parameters are invalid.
/// - [`CoreMonteCarloError::EmptyEnsemble`] if a nyx trajectory segment is empty.
/// - Propagation or nyx bridge errors from bridge functions.
#[allow(clippy::similar_names)]
pub(crate) fn run_single_sample(
    input: &MonteCarloInput<'_>,
    index: u32,
    master_seed: u64,
    dynamics: &SpacecraftDynamics,
    meter: &FlightMeter<'_>,
) -> Result<SampleOutput, MonteCarloError> {
    let config = input.config;
    let mut rng = ChaCha20Rng::seed_from_u64(master_seed.wrapping_add(u64::from(index)));

    // Phase 1: Disperse deputy initial state + validate bound orbit
    let dispersed_deputy = disperse_deputy_state(
        input.initial_chief,
        input.initial_deputy,
        config.dispersions.state.as_ref(),
        index,
        &mut rng,
    )?;

    // Phase 2: Optionally disperse spacecraft properties
    let sample_deputy_config = disperse_spacecraft(
        input.deputy_config,
        config.dispersions.spacecraft.as_ref(),
        &mut rng,
    )?;

    // Phase 3: Choose what commands the burns
    let mut navigation_rng = rng.clone();
    navigation_rng.set_stream(NAVIGATION_STREAM);
    let mut guidance = match config.mode {
        MonteCarloMode::OpenLoop => Guidance::OpenLoop,
        MonteCarloMode::ClosedLoop => Guidance::ClosedLoop(Replanner::start(
            input,
            &dispersed_deputy,
            navigation_rng,
        )?),
    };

    // Phase 4: Fly the legs
    let prop_result = fly_legs(
        input,
        dispersed_deputy,
        &mut guidance,
        &sample_deputy_config,
        &mut rng,
        dynamics,
        meter,
    )?;

    // Phase 5: Safety analysis + result packaging
    let safety_states = prop_result.safety_samples.reported_states()?;
    let safety = prop_result.safety_samples.metrics(&safety_states).ok();

    Ok(SampleOutput {
        result: SampleResult {
            index,
            total_dv_km_s: prop_result.total_dv_km_s,
            safety,
            waypoint_miss_km: prop_result.waypoint_miss_km,
            converged: guidance.converged(),
        },
        trajectory: SampleTrajectorySummary::from_trajectory(&safety_states),
    })
}

/// Collect aggregate ensemble statistics from successful samples.
///
/// Computes percentile distributions for Δv, safety metrics, waypoint miss
/// distances, collision probability, convergence rate, and trajectory
/// dispersion envelope.
///
/// # Invariants
/// - `samples` must be non-empty (caller ensures this after filtering).
/// - `summaries.len() == samples.len()`.
/// - `total_num_samples` is the total number of MC samples attempted (including failures).
///
/// # Errors
/// Returns [`CoreMonteCarloError::EmptyEnsemble`] if `require_percentile_stats`
/// fails on an empty Δv vector (should not occur if `samples` is non-empty).
pub(crate) fn collect_ensemble_statistics(
    samples: &[SampleResult],
    summaries: &[SampleTrajectorySummary],
    total_num_samples: u32,
    safety_config: Option<&SafetyConfig>,
) -> Result<EnsembleStatistics, MonteCarloError> {
    let mut total_dvs: Vec<f64> = samples.iter().map(|s| s.total_dv_km_s).collect();

    // Extract safety metrics from samples that have them
    let mut min_rc_values = Vec::new();
    let mut min_3d_values = Vec::new();
    let mut min_ei_values = Vec::new();

    for s in samples {
        if let Some(ref safety) = s.safety {
            min_rc_values.push(safety.operational.min_rc_separation_km);
            min_3d_values.push(safety.operational.min_distance_3d_km);
            min_ei_values.push(safety.passive.min_ei_separation_km);
        }
    }

    let total_dv_stats = require_percentile_stats(&mut total_dvs)?;

    let min_rc_stats = if min_rc_values.is_empty() {
        None
    } else {
        Some(require_percentile_stats(&mut min_rc_values)?)
    };
    let min_3d_stats = if min_3d_values.is_empty() {
        None
    } else {
        Some(require_percentile_stats(&mut min_3d_values)?)
    };
    let min_ei_stats = if min_ei_values.is_empty() {
        None
    } else {
        Some(require_percentile_stats(&mut min_ei_values)?)
    };

    // Per-waypoint miss distance statistics
    let num_waypoints = samples.first().map_or(0, |s| s.waypoint_miss_km.len());
    let mut waypoint_miss_stats = Vec::with_capacity(num_waypoints);
    for wp_idx in 0..num_waypoints {
        let mut misses: Vec<f64> = samples
            .iter()
            .filter_map(|s| s.waypoint_miss_km.get(wp_idx).copied())
            .collect();
        if misses.is_empty() {
            waypoint_miss_stats.push(None);
        } else {
            // require_percentile_stats filters NaN internally; if all values
            // are non-finite, fall back to None
            match require_percentile_stats(&mut misses) {
                Ok(stats) => waypoint_miss_stats.push(Some(stats)),
                Err(MonteCarloError::Core(CoreMonteCarloError::EmptyEnsemble)) => {
                    waypoint_miss_stats.push(None);
                }
                Err(e) => return Err(e),
            }
        }
    }

    // Collision probability and convergence rate use total_num_samples as
    // denominator (not just successful samples) to avoid misleading rates.
    let n_total_f = f64::from(total_num_samples);

    let mut collision_count = 0_u32;
    let mut converged_count = 0_u32;
    let mut ei_violation_count = 0_u32;
    let mut keepout_violation_count = 0_u32;
    for s in samples {
        if s.safety.as_ref().is_some_and(|safety| {
            safety.operational.min_distance_3d_km < MC_DEFAULT_COLLISION_THRESHOLD_KM
        }) {
            collision_count += 1;
        }
        if let Some(sc) = safety_config
            && let Some(ref safety) = s.safety
        {
            if safety.passive.min_ei_separation_km < sc.min_ei_separation_km {
                ei_violation_count += 1;
            }
            if safety.operational.min_distance_3d_km < sc.min_distance_3d_km {
                keepout_violation_count += 1;
            }
        }
        if s.converged {
            converged_count += 1;
        }
    }
    let collision_probability = f64::from(collision_count) / n_total_f;
    let convergence_rate = f64::from(converged_count) / n_total_f;
    let ei_violation_rate = f64::from(ei_violation_count) / n_total_f;
    let keepout_violation_rate = f64::from(keepout_violation_count) / n_total_f;

    // Dispersion envelope
    let dispersion_envelope = compute_dispersion_envelope(summaries);

    Ok(EnsembleStatistics {
        total_dv_km_s: total_dv_stats,
        min_rc_distance_km: min_rc_stats,
        min_3d_distance_km: min_3d_stats,
        min_ei_separation_km: min_ei_stats,
        waypoint_miss_km: waypoint_miss_stats,
        collision_probability,
        convergence_rate,
        ei_violation_rate,
        keepout_violation_rate,
        dispersion_envelope,
    })
}

#[cfg(test)]
mod tests {
    use super::{disperse_deputy_state, disperse_spacecraft};
    use hifitime::Epoch;
    use rpo_core::elements::eci_ric_dcm::eci_to_ric_relative;
    use nalgebra::Vector3;
    use rand::SeedableRng;
    use rand_chacha::ChaCha20Rng;
    use rpo_core::constants::MIN_SPACECRAFT_MASS_KG;
    use rpo_core::mission::monte_carlo::{
        Distribution, SpacecraftDispersion, StateDispersion,
    };
    use rpo_core::types::{SpacecraftConfig, StateVector};

    /// Pass-through results must match the nominal input exactly (no arithmetic).
    const PASSTHROUGH_TOL: f64 = 0.0;

    /// Position sigma (km) for a small Gaussian perturbation kept well within
    /// the HCW linearization regime for a 400-km chief (~10 m).
    const POS_SIGMA_KM: f64 = 0.010;

    /// Velocity sigma (km/s) paired with `POS_SIGMA_KM` (~0.1 mm/s). Small
    /// enough that the dispersed deputy remains a bound orbit for any seed.
    const VEL_SIGMA_KM_S: f64 = 1.0e-7;

    /// Loose 10-sigma upper bound on a single Gaussian draw. Used to confirm
    /// the output moved *some* non-trivial amount without asserting a specific
    /// realization (tests must be seed-independent in their semantics).
    const TEN_SIGMA: f64 = 10.0;

    /// Build a simple circular ~400 km chief state (ISS-like) in ECI.
    fn chief_state() -> StateVector {
        StateVector {
            epoch: Epoch::from_gregorian_utc_hms(2025, 1, 1, 0, 0, 0),
            position_eci_km: Vector3::new(6778.0, 0.0, 0.0),
            velocity_eci_km_s: Vector3::new(0.0, 7.668, 0.0),
        }
    }

    /// Deputy nominally 100 m in-track behind the chief (well within the HCW
    /// linearization regime).
    fn deputy_state() -> StateVector {
        let chief = chief_state();
        StateVector {
            epoch: chief.epoch,
            position_eci_km: chief.position_eci_km + Vector3::new(0.0, 0.1, 0.0),
            velocity_eci_km_s: chief.velocity_eci_km_s,
        }
    }

    /// Representative LEO spacecraft: 500 kg, 2.5 m² drag/SRP area.
    fn nominal_spacecraft() -> SpacecraftConfig {
        SpacecraftConfig {
            dry_mass_kg: 500.0,
            drag_area_m2: 2.5,
            coeff_drag: 2.2,
            srp_area_m2: 2.5,
            coeff_reflectivity: 1.3,
        }
    }

    fn gaussian(sigma: f64) -> Distribution {
        Distribution::Gaussian { sigma }
    }

    fn state_dispersion(pos_sigma_km: f64, vel_sigma_km_s: f64) -> StateDispersion {
        StateDispersion {
            position_radial_km: gaussian(pos_sigma_km),
            position_intrack_km: gaussian(pos_sigma_km),
            position_crosstrack_km: gaussian(pos_sigma_km),
            velocity_radial_km_s: gaussian(vel_sigma_km_s),
            velocity_intrack_km_s: gaussian(vel_sigma_km_s),
            velocity_crosstrack_km_s: gaussian(vel_sigma_km_s),
        }
    }

    /// `disperse_deputy_state` with `state_disp = None` returns the nominal
    /// deputy bitwise-unchanged (pass-through is a zero-arithmetic path).
    #[test]
    fn disperse_deputy_state_no_dispersion_is_passthrough() {
        let chief = chief_state();
        let deputy = deputy_state();
        let mut rng = ChaCha20Rng::seed_from_u64(1);

        let out = disperse_deputy_state(&chief, &deputy, None, 0, &mut rng)
            .expect("pass-through must not fail for a valid nominal deputy");

        assert_eq!(out.epoch, deputy.epoch);
        for i in 0..3 {
            assert!(
                (out.position_eci_km[i] - deputy.position_eci_km[i]).abs() <= PASSTHROUGH_TOL,
                "position component {i} drifted on pass-through",
            );
            assert!(
                (out.velocity_eci_km_s[i] - deputy.velocity_eci_km_s[i]).abs() <= PASSTHROUGH_TOL,
                "velocity component {i} drifted on pass-through",
            );
        }
    }

    /// With a small non-zero Gaussian sigma the dispersed deputy differs from
    /// the nominal, and the perturbation magnitude lies within a generous
    /// 10-sigma band on any single draw.
    #[test]
    fn disperse_deputy_state_applies_gaussian_dispersion() {
        let chief = chief_state();
        let deputy = deputy_state();
        let disp = state_dispersion(POS_SIGMA_KM, VEL_SIGMA_KM_S);
        let mut rng = ChaCha20Rng::seed_from_u64(42);

        let out = disperse_deputy_state(&chief, &deputy, Some(&disp), 0, &mut rng)
            .expect("small Gaussian dispersion must yield a bound orbit");

        let before = eci_to_ric_relative(&chief, &deputy).unwrap();
        let after = eci_to_ric_relative(&chief, &out).unwrap();
        let dpos = (after.position_ric_km - before.position_ric_km).norm();
        let dvel = (after.velocity_ric_km_s - before.velocity_ric_km_s).norm();

        // A ChaCha20(42) draw is non-zero for a non-degenerate Gaussian, so
        // the dispersed state must actually differ from the nominal.
        assert!(dpos > 0.0, "expected a non-zero position perturbation");
        assert!(dvel > 0.0, "expected a non-zero velocity perturbation");

        // Three independent 1-sigma draws combine into ||delta|| <= 3*sigma
        // in expectation; the 10*sigma ceiling is a very loose upper bound
        // that any reasonable single draw must satisfy.
        let pos_ceiling_km = TEN_SIGMA * (3.0_f64).sqrt() * POS_SIGMA_KM;
        let vel_ceiling_km_s = TEN_SIGMA * (3.0_f64).sqrt() * VEL_SIGMA_KM_S;
        assert!(
            dpos < pos_ceiling_km,
            "|dpos| = {dpos} km exceeded 10-sigma ceiling {pos_ceiling_km} km",
        );
        assert!(
            dvel < vel_ceiling_km_s,
            "|dvel| = {dvel} km/s exceeded 10-sigma ceiling {vel_ceiling_km_s} km/s",
        );
    }

    /// Identical seeds must yield identical dispersed states — same sample
    /// index, same chief/deputy, same dispersion spec → bitwise match.
    #[test]
    fn disperse_deputy_state_is_deterministic_for_fixed_seed() {
        let chief = chief_state();
        let deputy = deputy_state();
        let disp = state_dispersion(POS_SIGMA_KM, VEL_SIGMA_KM_S);

        let mut rng_a = ChaCha20Rng::seed_from_u64(12345);
        let mut rng_b = ChaCha20Rng::seed_from_u64(12345);

        let out_a = disperse_deputy_state(&chief, &deputy, Some(&disp), 7, &mut rng_a)
            .expect("run A must succeed");
        let out_b = disperse_deputy_state(&chief, &deputy, Some(&disp), 7, &mut rng_b)
            .expect("run B must succeed");

        assert_eq!(out_a.epoch, out_b.epoch);
        assert_eq!(out_a.position_eci_km, out_b.position_eci_km);
        assert_eq!(out_a.velocity_eci_km_s, out_b.velocity_eci_km_s);
    }

    /// `disperse_spacecraft` with `sc_disp = None` returns the nominal config
    /// field-for-field unchanged.
    #[test]
    fn disperse_spacecraft_no_dispersion_is_passthrough() {
        let nominal = nominal_spacecraft();
        let mut rng = ChaCha20Rng::seed_from_u64(2);

        let out = disperse_spacecraft(&nominal, None, &mut rng)
            .expect("pass-through must not fail");

        assert!((out.dry_mass_kg - nominal.dry_mass_kg).abs() <= PASSTHROUGH_TOL);
        assert!((out.drag_area_m2 - nominal.drag_area_m2).abs() <= PASSTHROUGH_TOL);
        assert!((out.coeff_drag - nominal.coeff_drag).abs() <= PASSTHROUGH_TOL);
        assert!((out.srp_area_m2 - nominal.srp_area_m2).abs() <= PASSTHROUGH_TOL);
        assert!((out.coeff_reflectivity - nominal.coeff_reflectivity).abs() <= PASSTHROUGH_TOL);
    }

    /// Every sample must respect the physical floors regardless of the draw:
    /// `drag_area_m2 >= 0` and `dry_mass_kg >= MIN_SPACECRAFT_MASS_KG`. With
    /// sigmas much larger than the nominals, a significant fraction of draws
    /// hits the clamp, so the property is genuinely exercised.
    #[test]
    fn disperse_spacecraft_clamps_to_physical_bounds() {
        let near_floor = SpacecraftConfig {
            dry_mass_kg: 0.2,
            drag_area_m2: 0.5,
            coeff_drag: 2.2,
            srp_area_m2: 2.5,
            coeff_reflectivity: 1.3,
        };
        let disp = SpacecraftDispersion {
            coeff_drag: gaussian(0.5),
            drag_area_m2: gaussian(100.0),
            dry_mass_kg: gaussian(10.0),
        };

        for seed in 0..200_u64 {
            let mut rng = ChaCha20Rng::seed_from_u64(seed);
            let out = disperse_spacecraft(&near_floor, Some(&disp), &mut rng)
                .expect("dispersion must succeed for valid sigma");
            assert!(
                out.drag_area_m2 >= 0.0,
                "drag_area_m2 = {} < 0 for seed {seed}",
                out.drag_area_m2,
            );
            assert!(
                out.dry_mass_kg >= MIN_SPACECRAFT_MASS_KG,
                "dry_mass_kg = {} < {MIN_SPACECRAFT_MASS_KG} for seed {seed}",
                out.dry_mass_kg,
            );
            // Untouched fields must come through via `..*nominal`.
            assert!((out.srp_area_m2 - near_floor.srp_area_m2).abs() <= PASSTHROUGH_TOL);
            assert!(
                (out.coeff_reflectivity - near_floor.coeff_reflectivity).abs() <= PASSTHROUGH_TOL,
            );
        }
    }

    /// Identical seeds must yield identical dispersed spacecraft configs on
    /// all three perturbed fields.
    #[test]
    fn disperse_spacecraft_is_deterministic_for_fixed_seed() {
        let nominal = nominal_spacecraft();
        let disp = SpacecraftDispersion {
            coeff_drag: gaussian(0.1),
            drag_area_m2: gaussian(0.2),
            dry_mass_kg: gaussian(5.0),
        };

        let mut rng_a = ChaCha20Rng::seed_from_u64(9001);
        let mut rng_b = ChaCha20Rng::seed_from_u64(9001);

        let out_a = disperse_spacecraft(&nominal, Some(&disp), &mut rng_a)
            .expect("run A must succeed");
        let out_b = disperse_spacecraft(&nominal, Some(&disp), &mut rng_b)
            .expect("run B must succeed");

        assert_eq!(out_a.coeff_drag.to_bits(), out_b.coeff_drag.to_bits());
        assert_eq!(out_a.drag_area_m2.to_bits(), out_b.drag_area_m2.to_bits());
        assert_eq!(out_a.dry_mass_kg.to_bits(), out_b.dry_mass_kg.to_bits());
    }
}
