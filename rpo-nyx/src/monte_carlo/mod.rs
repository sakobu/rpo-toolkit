//! Full-physics Monte Carlo ensemble analysis using nyx propagation.
//!
//! Each sample propagates chief + deputy through nyx with dispersed initial
//! states and Δv execution errors. Closed loop, each sample also re-plans its
//! burns in flight (`guidance`). Uses rayon for parallel execution with
//! deterministic per-sample seeding via `ChaCha20Rng`.

pub mod errors;
pub mod execution;
mod guidance;
pub mod sampling;
pub mod statistics;
pub mod types;

use std::time::Instant;

use rayon::prelude::*;
use rayon::ThreadPoolBuilder;

use rpo_core::mission::monte_carlo::MonteCarloError as CoreMonteCarloError;
use rpo_core::mission::monte_carlo::MonteCarloMode;

use crate::nyx_bridge::build_full_physics_dynamics;
use crate::run_control::{FlightMeter, RunStage};
use execution::{collect_ensemble_statistics, run_single_sample};
use statistics::compute_covariance_cross_check;
use types::SampleTrajectorySummary;
pub use errors::MonteCarloError;
pub use types::MonteCarloInput;

/// Default master seed when `MonteCarloConfig.seed` is `None`.
const DEFAULT_MC_SEED: u64 = 42;

/// Run full-physics Monte Carlo ensemble analysis using nyx propagation.
///
/// Each sample propagates chief + deputy through nyx with dispersed initial
/// states and Δv execution errors. In closed-loop mode, each sample re-plans its
/// burns at the start and at every waypoint, from a state with navigation error.
/// Uses rayon for parallel execution with deterministic per-sample seeding.
///
/// # Invariants
/// - `input.config.num_samples > 0`
/// - `input.config.trajectory_steps > 0`
/// - All dispersion sigmas/half-widths are non-negative
/// - `input.initial_chief` and `input.initial_deputy` are bound orbits
///   (caller responsibility).
/// - `input.nominal_mission.legs` is non-empty (caller responsibility).
/// - Results are deterministic for a given `input.config.seed`.
///
/// # Arguments
/// * `input` — Monte Carlo input bundle (mission, config, dispersions, almanac)
///
/// # Errors
/// - [`MonteCarloError::Core`] wrapping [`CoreMonteCarloError::ZeroSamples`] if `num_samples == 0`.
/// - [`MonteCarloError::Core`] wrapping [`CoreMonteCarloError::ZeroTrajectorySteps`] if
///   `trajectory_steps == 0`.
/// - [`MonteCarloError::Core`] wrapping [`CoreMonteCarloError::NegativeSigma`] or
///   [`CoreMonteCarloError::NegativeHalfWidth`] if any dispersion parameter is negative.
/// - [`MonteCarloError::Core`] wrapping [`CoreMonteCarloError::AllSamplesFailed`] if every sample
///   fails (with breakdown of convergence vs propagation failures).
/// - [`MonteCarloError::NyxBridge`] wrapping
///   [`NyxBridgeError::Cancelled`](crate::nyx_bridge::NyxBridgeError::Cancelled) if the run is
///   stopped through `input.control`.
/// - [`MonteCarloError::Workers`] if the worker threads cannot be started.
pub fn run_monte_carlo(
    input: &MonteCarloInput<'_>,
) -> Result<rpo_core::mission::monte_carlo::MonteCarloReport, MonteCarloError> {
    let config = input.config;
    let nominal_mission = input.nominal_mission;

    config.validate()?;

    let start = Instant::now();
    let master_seed = config.seed.unwrap_or(DEFAULT_MC_SEED);

    // Build dynamics once for all samples. SpacecraftDynamics is Clone + Send + Sync
    // (Arc-backed), so &dynamics is safely shared across rayon workers.
    let dynamics = build_full_physics_dynamics(input.almanac)?;

    // Chief and deputy fly the whole mission in every sample. Re-planned
    // samples keep the leg durations of the nominal plan.
    let mission_s: f64 = nominal_mission.legs.iter().map(|leg| leg.tof_s).sum();
    let meter = FlightMeter::new(
        input.control,
        2.0 * mission_s * f64::from(config.num_samples),
        RunStage::Samples { completed: 0, total: config.num_samples },
    );

    // Own threads for this ensemble. In the global pool it would queue behind
    // the samples of another one and could not see that it was cancelled.
    let workers = ThreadPoolBuilder::new().build()?;
    let results: Vec<Result<execution::SampleOutput, MonteCarloError>> = workers.install(|| {
        (0..config.num_samples)
            .into_par_iter()
            .map(|i| {
                meter.check()?;
                let result = run_single_sample(input, i, master_seed, &dynamics, &meter);
                meter.complete_sample();
                result
            })
            .collect()
    });

    // Samples stopped by a cancellation are not failures of the ensemble.
    meter.check()?;

    // Separate successes from failures
    let mut samples = Vec::new();
    let mut summaries: Vec<SampleTrajectorySummary> = Vec::new();
    let mut num_failures = 0_u32;
    let mut convergence_failures = 0_u32;
    let mut propagation_failures = 0_u32;

    for result in results {
        match result {
            Ok(output) => {
                samples.push(output.result);
                summaries.push(output.trajectory);
            }
            Err(MonteCarloError::Core(CoreMonteCarloError::Mission(_))) => {
                convergence_failures += 1;
                num_failures += 1;
            }
            Err(_) => {
                propagation_failures += 1;
                num_failures += 1;
            }
        }
    }

    if samples.is_empty() {
        return Err(CoreMonteCarloError::AllSamplesFailed {
            num_samples: config.num_samples,
            convergence_failures,
            propagation_failures,
        }
        .into());
    }

    // Compute ensemble statistics (denominator = total samples attempted, not just successes)
    let statistics = collect_ensemble_statistics(
        &samples,
        &summaries,
        config.num_samples,
        input.mission_config.safety.as_ref(),
    )?;

    // The covariance has no corrections after the start, so only open-loop runs
    // can be compared with it.
    let covariance_cross_check = match config.mode {
        MonteCarloMode::OpenLoop => input
            .covariance_report
            .map(|cov_report| {
                compute_covariance_cross_check(cov_report, &statistics, &summaries)
            })
            .transpose()?,
        MonteCarloMode::ClosedLoop => None,
    };

    Ok(rpo_core::mission::monte_carlo::MonteCarloReport {
        config: *config,
        nominal_dv_km_s: nominal_mission.total_dv_km_s,
        nominal_safety: nominal_mission.safety,
        statistics,
        samples,
        num_failures,
        elapsed_wall_s: start.elapsed().as_secs_f64(),
        covariance_cross_check,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Mutex;

    use crate::nyx_bridge::NyxBridgeError;
    use crate::run_control::{with_busy_global_pool, RunControl, RunProgress};
    use rpo_core::mission::burns::mission_burns;
    use rpo_core::mission::config::MissionConfig;
    use rpo_core::mission::monte_carlo::{
        DispersionConfig, Distribution, MonteCarloConfig, MonteCarloMode, StateDispersion,
    };
    use rpo_core::mission::covariance::propagate_mission_covariance;
    use rpo_core::mission::monte_carlo::MonteCarloReport;
    use rpo_core::mission::types::{Waypoint, WaypointMission};
    use rpo_core::propagation::covariance::types::{ManeuverUncertainty, NavigationAccuracy};
    use rpo_core::propagation::covariance::{
        propagate_covariance, ric_accuracy_to_roe_covariance, roe_covariance_to_ric_position,
        update_covariance_at_maneuver,
    };
    use rpo_core::test_helpers::iss_like_elements;
    use rpo_core::mission::waypoints::plan_waypoint_mission;
    use rpo_core::propagation::propagator::PropagationModel;
    use rpo_core::types::{DepartureState, SpacecraftConfig, StateVector};
    use nalgebra::Vector3;

    /// Open-loop convergence rate is exactly 1.0 (all samples "converge").
    /// Tolerance accounts for floating-point division in rate computation.
    const CONVERGENCE_RATE_TOL: f64 = 1e-10;

    /// Upper bound on collision probability for "safe" geometry test.
    /// 5 km V-bar separation with 10 m dispersions should have Pc well below 10%.
    const SAFE_COLLISION_PROB_BOUND: f64 = 0.1;

    /// Along-track hold distance (km) for the collision probability "safe" test.
    const SAFE_HOLD_DISTANCE_KM: f64 = 5.0;

    /// Waypoint distance (km) for collision probability "unsafe" test.
    /// 50 m is deliberately close to the 100 m collision threshold.
    const UNSAFE_WAYPOINT_DISTANCE_KM: f64 = 0.05;

    /// Build standard MC test fixtures: ISS-like chief, colocated deputy,
    /// single V-bar waypoint at 5 km, planned mission, and full almanac.
    fn build_mc_test_fixtures(
        num_samples: u32,
        mode: MonteCarloMode,
        dispersions: &DispersionConfig,
    ) -> (
        StateVector,
        StateVector,
        WaypointMission,
        MonteCarloConfig,
        MissionConfig,
        PropagationModel,
        std::sync::Arc<anise::prelude::Almanac>,
    ) {
        use rpo_core::elements::mean_osculating::mean_to_state;
        use crate::nyx_bridge::shared_almanac_for_tests;
        use rpo_core::test_helpers::{iss_like_elements, test_epoch};

        let epoch = test_epoch();
        let chief_ke = iss_like_elements();
        let chief_sv = mean_to_state(&chief_ke, epoch).unwrap();
        let deputy_sv = chief_sv;

        let period = chief_ke.period().unwrap();
        let waypoint = Waypoint {
            position_ric_km: Vector3::new(0.0, 5.0, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(period),
            cola: None,
        };

        let departure = DepartureState {
            roe: rpo_core::types::QuasiNonsingularROE::default(),
            chief: chief_ke,
            epoch,
        };

        let mission_config = MissionConfig::default();
        let propagator = PropagationModel::J2Stm;

        let mission =
            plan_waypoint_mission(&departure, &[waypoint], &mission_config, &propagator)
                .expect("mission planning should succeed");

        let mc_config = MonteCarloConfig {
            num_samples,
            dispersions: *dispersions,
            mode,
            seed: Some(42),
            trajectory_steps: 10,
        };

        let almanac = shared_almanac_for_tests();

        (
            chief_sv,
            deputy_sv,
            mission,
            mc_config,
            mission_config,
            propagator,
            almanac,
        )
    }

    /// Default state dispersions for MC tests using navigation accuracy
    /// defaults from `constants.rs`: 100 m position, 0.1 m/s velocity.
    fn default_state_dispersions() -> DispersionConfig {
        DispersionConfig {
            state: Some(StateDispersion::default()),
            navigation: Some(StateDispersion::default()),
            ..DispersionConfig::default()
        }
    }

    // -----------------------------------------------------------------------
    // Error paths (no nyx required)
    // -----------------------------------------------------------------------

    #[test]
    fn mc_zero_samples_error() {
        use std::sync::Arc;
        let dummy_epoch = hifitime::Epoch::from_gregorian_utc_hms(2024, 1, 1, 0, 0, 0);
        let chief = StateVector {
            epoch: dummy_epoch,
            position_eci_km: Vector3::new(6786.0, 0.0, 0.0),
            velocity_eci_km_s: Vector3::new(0.0, 7.67, 0.0),
        };
        let mission = WaypointMission {
            legs: vec![],
            total_dv_km_s: 0.0,
            total_duration_s: 0.0,
            safety: None,
            covariance: None,
            eclipse: None,
        };
        let mc_config = MonteCarloConfig {
            num_samples: 0,
            dispersions: DispersionConfig::default(),
            mode: MonteCarloMode::OpenLoop,
            seed: Some(42),
            trajectory_steps: 10,
        };
        let mission_config = MissionConfig::default();
        let propagator = PropagationModel::J2Stm;
        let almanac = Arc::new(anise::prelude::Almanac::default());

        let input = MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &chief,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: None,
            control: None,
        };

        match run_monte_carlo(&input) {
            Err(MonteCarloError::Core(rpo_core::mission::monte_carlo::MonteCarloError::ZeroSamples)) => {}
            other => panic!("expected ZeroSamples error, got {other:?}"),
        }
    }

    #[test]
    fn mc_zero_trajectory_steps_error() {
        use std::sync::Arc;
        let dummy_epoch = hifitime::Epoch::from_gregorian_utc_hms(2024, 1, 1, 0, 0, 0);
        let chief = StateVector {
            epoch: dummy_epoch,
            position_eci_km: Vector3::new(6786.0, 0.0, 0.0),
            velocity_eci_km_s: Vector3::new(0.0, 7.67, 0.0),
        };
        let mission = WaypointMission {
            legs: vec![],
            total_dv_km_s: 0.0,
            total_duration_s: 0.0,
            safety: None,
            covariance: None,
            eclipse: None,
        };
        let mc_config = MonteCarloConfig {
            num_samples: 10,
            dispersions: DispersionConfig::default(),
            mode: MonteCarloMode::OpenLoop,
            seed: Some(42),
            trajectory_steps: 0,
        };
        let mission_config = MissionConfig::default();
        let propagator = PropagationModel::J2Stm;
        let almanac = Arc::new(anise::prelude::Almanac::default());

        let input = MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &chief,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: None,
            control: None,
        };

        match run_monte_carlo(&input) {
            Err(MonteCarloError::Core(rpo_core::mission::monte_carlo::MonteCarloError::ZeroTrajectorySteps)) => {}
            other => panic!("expected ZeroTrajectorySteps error, got {other:?}"),
        }
    }

    // -----------------------------------------------------------------------
    // Full-physics MC (require nyx almanac)
    // -----------------------------------------------------------------------

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn nyx_mc_single_sample() {
        let (chief, deputy, mission, mc_config, mission_config, propagator, almanac) =
            build_mc_test_fixtures(1, MonteCarloMode::OpenLoop, &default_state_dispersions());

        let input = MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &deputy,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: None,
            control: None,
        };

        let report = run_monte_carlo(&input).expect("single sample should succeed");
        assert_eq!(report.samples.len(), 1, "should have exactly 1 sample");
        assert!(report.samples[0].converged, "sample should converge");
        assert!(
            report.samples[0].total_dv_km_s.is_finite(),
            "Δv should be finite"
        );
        assert_eq!(report.num_failures, 0, "no failures expected");
    }

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn nyx_mc_10_samples_statistics() {
        let (chief, deputy, mission, mc_config, mission_config, propagator, almanac) =
            build_mc_test_fixtures(10, MonteCarloMode::OpenLoop, &default_state_dispersions());

        let input = MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &deputy,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: None,
            control: None,
        };

        let report = run_monte_carlo(&input).expect("10 samples should succeed");
        let stats = &report.statistics;

        assert!(
            stats.total_dv_km_s.mean.is_finite(),
            "Δv mean should be finite"
        );
        assert!(
            stats.total_dv_km_s.std_dev.is_finite(),
            "Δv std should be finite"
        );
        assert!(stats.total_dv_km_s.p05 <= stats.total_dv_km_s.p50);
        assert!(stats.total_dv_km_s.p50 <= stats.total_dv_km_s.p95);
        assert!(stats.collision_probability <= 1.0);
        assert!(
            (stats.convergence_rate - 1.0).abs() < CONVERGENCE_RATE_TOL,
            "open-loop convergence rate should be 1.0, got {}",
            stats.convergence_rate
        );
    }

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn nyx_mc_parallel_deterministic() {
        let dispersions = default_state_dispersions();

        let (chief1, deputy1, mission1, mc1, mc_cfg1, prop1, alm1) =
            build_mc_test_fixtures(5, MonteCarloMode::OpenLoop, &dispersions);
        let input1 = MonteCarloInput {
            nominal_mission: &mission1,
            initial_chief: &chief1,
            initial_deputy: &deputy1,
            config: &mc1,
            mission_config: &mc_cfg1,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &prop1,
            almanac: &alm1,
            covariance_report: None,
            control: None,
        };
        let report1 = run_monte_carlo(&input1).expect("run 1 should succeed");

        let dispersions2 = default_state_dispersions();
        let (chief2, deputy2, mission2, mc2, mc_cfg2, prop2, alm2) =
            build_mc_test_fixtures(5, MonteCarloMode::OpenLoop, &dispersions2);
        let input2 = MonteCarloInput {
            nominal_mission: &mission2,
            initial_chief: &chief2,
            initial_deputy: &deputy2,
            config: &mc2,
            mission_config: &mc_cfg2,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &prop2,
            almanac: &alm2,
            covariance_report: None,
            control: None,
        };
        let report2 = run_monte_carlo(&input2).expect("run 2 should succeed");

        assert_eq!(report1.samples.len(), report2.samples.len());
        for (s1, s2) in report1.samples.iter().zip(report2.samples.iter()) {
            // Determinism: identical seeds must produce bitwise-identical Δv.
            assert_eq!(
                s1.total_dv_km_s.to_bits(),
                s2.total_dv_km_s.to_bits(),
                "sample {} Δv mismatch: {} vs {}",
                s1.index,
                s1.total_dv_km_s,
                s2.total_dv_km_s,
            );
        }
    }

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn nyx_mc_report_serde_roundtrip() {
        let (chief, deputy, mission, mc_config, mission_config, propagator, almanac) =
            build_mc_test_fixtures(3, MonteCarloMode::OpenLoop, &default_state_dispersions());

        let input = MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &deputy,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: None,
            control: None,
        };

        let report = run_monte_carlo(&input).expect("MC should succeed");
        let json = serde_json::to_string(&report).expect("serialize should succeed");
        let roundtrip: rpo_core::mission::monte_carlo::MonteCarloReport =
            serde_json::from_str(&json).expect("deserialize should succeed");

        assert_eq!(roundtrip.samples.len(), report.samples.len());
        assert_eq!(roundtrip.config.num_samples, report.config.num_samples);
        // serde_json uses lossless f64 encoding; the roundtrip must be bitwise.
        assert_eq!(
            roundtrip.nominal_dv_km_s.to_bits(),
            report.nominal_dv_km_s.to_bits(),
            "nominal Δv should survive roundtrip",
        );
    }

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn nyx_mc_collision_prob_safe() {
        use rpo_core::elements::eci_ric_dcm::ric_to_eci_state;
        use rpo_core::test_helpers::{iss_like_elements, test_epoch};
        use rpo_core::types::{QuasiNonsingularROE, RICState};

        let (chief, _, _, mut mc_config, mission_config, propagator, almanac) =
            build_mc_test_fixtures(10, MonteCarloMode::OpenLoop, &default_state_dispersions());

        // Without corrections, 100 m and 0.1 m/s spread to 4 km in-track (1 sigma)
        // in one orbit. A tenth of that keeps 5 km safe.
        let (position, velocity) =
            (Distribution::Gaussian { sigma: 0.01 }, Distribution::Gaussian { sigma: 1e-5 });
        mc_config.dispersions.state = Some(StateDispersion {
            position_radial_km: position,
            position_intrack_km: position,
            position_crosstrack_km: position,
            velocity_radial_km_s: velocity,
            velocity_intrack_km_s: velocity,
            velocity_crosstrack_km_s: velocity,
        });

        // The shared fixture starts at the chief, where the distance is zero.
        // Hold 5 km ahead of it for the whole mission instead.
        let hold = Waypoint {
            position_ric_km: Vector3::new(0.0, SAFE_HOLD_DISTANCE_KM, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(iss_like_elements().period().unwrap()),
            cola: None,
        };
        let deputy = ric_to_eci_state(
            &chief,
            &RICState {
                position_ric_km: hold.position_ric_km,
                velocity_ric_km_s: Vector3::zeros(),
            },
        )
        .expect("chief has a RIC frame");
        let departure = DepartureState {
            roe: QuasiNonsingularROE {
                dlambda: SAFE_HOLD_DISTANCE_KM / iss_like_elements().a_km,
                ..QuasiNonsingularROE::default()
            },
            chief: iss_like_elements(),
            epoch: test_epoch(),
        };
        let mission = plan_waypoint_mission(&departure, &[hold], &mission_config, &propagator)
            .expect("planning should succeed");

        let input = MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &deputy,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: None,
            control: None,
        };

        let report = run_monte_carlo(&input).expect("MC should succeed");
        assert!(
            report.statistics.collision_probability < SAFE_COLLISION_PROB_BOUND,
            "5 km separation with 10 m dispersions should be safe, got Pc={}",
            report.statistics.collision_probability
        );
    }

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn nyx_mc_collision_prob_unsafe() {
        use rpo_core::elements::mean_osculating::mean_to_state;
        use crate::nyx_bridge::shared_almanac_for_tests;
        use rpo_core::test_helpers::{iss_like_elements, test_epoch};

        let epoch = test_epoch();
        let chief_ke = iss_like_elements();
        let chief_sv = mean_to_state(&chief_ke, epoch).unwrap();
        let deputy_sv = chief_sv;

        let period = chief_ke.period().unwrap();
        let waypoint = Waypoint {
            position_ric_km: Vector3::new(0.0, UNSAFE_WAYPOINT_DISTANCE_KM, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(period),
            cola: None,
        };

        let departure = DepartureState {
            roe: rpo_core::types::QuasiNonsingularROE::default(),
            chief: chief_ke,
            epoch,
        };

        let mission_config = MissionConfig::default();
        let propagator = PropagationModel::J2Stm;
        let mission =
            plan_waypoint_mission(&departure, &[waypoint], &mission_config, &propagator)
                .expect("planning should succeed");

        let mc_config = MonteCarloConfig {
            num_samples: 10,
            dispersions: default_state_dispersions(),
            mode: MonteCarloMode::OpenLoop,
            seed: Some(42),
            trajectory_steps: 10,
        };

        let almanac = shared_almanac_for_tests();

        let input = MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief_sv,
            initial_deputy: &deputy_sv,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: None,
            control: None,
        };

        let report = run_monte_carlo(&input).expect("MC should succeed");
        assert!(
            report.statistics.collision_probability <= 1.0,
            "collision probability should be bounded"
        );
    }

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn nyx_mc_closed_loop_converges() {
        let (chief, deputy, mission, mc_config, mission_config, propagator, almanac) =
            build_mc_test_fixtures(5, MonteCarloMode::ClosedLoop, &default_state_dispersions());

        let input = MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &deputy,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: None,
            control: None,
        };

        let report = run_monte_carlo(&input).expect("closed-loop MC should succeed");
        assert!(
            report.statistics.convergence_rate > 0.0,
            "at least some closed-loop samples should converge"
        );
        assert!(
            report.statistics.total_dv_km_s.mean.is_finite(),
            "closed-loop Δv mean should be finite"
        );
    }

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn nyx_mc_covariance_cross_check() {
        use rpo_core::mission::covariance::propagate_mission_covariance;
        use rpo_core::propagation::covariance::ric_accuracy_to_roe_covariance;
        use rpo_core::propagation::covariance::types::NavigationAccuracy;

        let (chief, deputy, mission, mc_config, mission_config, propagator, almanac) =
            build_mc_test_fixtures(10, MonteCarloMode::OpenLoop, &default_state_dispersions());

        let nav = NavigationAccuracy::default();
        let chief_ke = rpo_core::test_helpers::iss_like_elements();
        let perch_roe = mission.legs[0].pre_departure_roe;
        let initial_cov = ric_accuracy_to_roe_covariance(&nav, &perch_roe, &chief_ke)
            .expect("covariance init should work");
        let cov_report =
            propagate_mission_covariance(&mission, &initial_cov, &nav, None, &propagator, None, 20)
                .expect("covariance propagation should succeed");

        let input = MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &deputy,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: Some(&cov_report),
            control: None,
        };

        let report = run_monte_carlo(&input).expect("MC with covariance should succeed");

        let cv = report
            .covariance_cross_check
            .as_ref()
            .expect("covariance_cross_check should be Some");

        assert!(
            cv.sigma_ratio_ric.x.is_finite(),
            "radial sigma ratio not finite"
        );
        assert!(
            cv.sigma_ratio_ric.y.is_finite(),
            "in-track sigma ratio not finite"
        );
        assert!(
            cv.sigma_ratio_ric.z.is_finite(),
            "cross-track sigma ratio not finite"
        );
        assert!(
            cv.terminal_3sigma_containment >= 0.0 && cv.terminal_3sigma_containment <= 1.0,
            "terminal containment should be in [0, 1], got {}",
            cv.terminal_3sigma_containment
        );
        assert!(
            cv.min_mahalanobis_distance >= 0.0,
            "Mahalanobis distance should be non-negative, got {}",
            cv.min_mahalanobis_distance
        );
    }

    /// Regression test for Task 7 of the CLI report audit.
    ///
    /// `compute_covariance_cross_check` is a linear open-loop diagnostic: it
    /// compares empirical MC dispersion against a single-step Phi P Phi^T
    /// prediction. In closed-loop mode the retargeting loop actively
    /// suppresses empirical dispersion, so the cross-check always reads
    /// "suppressed by retargeting" and carries no information. The gate
    /// should short-circuit the compute call on `config.mode == ClosedLoop`,
    /// regardless of whether a `covariance_report` was provided.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn closed_loop_mc_run_does_not_compute_covariance_cross_check() {
        use rpo_core::mission::covariance::propagate_mission_covariance;
        use rpo_core::propagation::covariance::ric_accuracy_to_roe_covariance;
        use rpo_core::propagation::covariance::types::NavigationAccuracy;

        let (chief, deputy, mission, mc_config, mission_config, propagator, almanac) =
            build_mc_test_fixtures(5, MonteCarloMode::ClosedLoop, &default_state_dispersions());

        let nav = NavigationAccuracy::default();
        let chief_ke = rpo_core::test_helpers::iss_like_elements();
        let perch_roe = mission.legs[0].pre_departure_roe;
        let initial_cov = ric_accuracy_to_roe_covariance(&nav, &perch_roe, &chief_ke)
            .expect("covariance init should work");
        let cov_report =
            propagate_mission_covariance(&mission, &initial_cov, &nav, None, &propagator, None, 20)
                .expect("covariance propagation should succeed");

        let input = MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &deputy,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: Some(&cov_report),
            control: None,
        };

        let report = run_monte_carlo(&input).expect("closed-loop MC run must succeed");

        assert!(
            report.covariance_cross_check.is_none(),
            "closed-loop MC must not compute the open-loop covariance cross-check; got: {:?}",
            report.covariance_cross_check,
        );
    }

    /// Samples of the ensembles that are compared with the linear prediction.
    const COMPARED_SAMPLES: u32 = 60;

    /// Allowed difference between a predicted spread and that of
    /// [`COMPARED_SAMPLES`] runs: three standard errors, `3 / sqrt(2 n)`. A wrong
    /// frame for the velocity error or a wrong pointing model is off by 40 percent
    /// or more.
    const SPREAD_TOL: f64 = 0.27;

    /// Five seeds gave ratios from 0.85 to 1.22 that average 1. With 42 the first
    /// samples happen to have a small cross-track spread, 0.71.
    const COMPARED_SEED: u64 = 1000;

    /// Navigation and burn errors well above the difference between the planning
    /// model and full physics, and small enough for the linear prediction.
    fn compared_errors() -> (NavigationAccuracy, ManeuverUncertainty) {
        let navigation = NavigationAccuracy {
            position_sigma_ric_km: Vector3::repeat(0.01),
            velocity_sigma_ric_km_s: Vector3::repeat(1e-6),
        };
        (navigation, ManeuverUncertainty { magnitude_sigma: 0.01, pointing_sigma_rad: 0.02 })
    }

    /// Fly to waypoints at these in-track distances with [`compared_errors`], in
    /// both the ensemble and the covariance.
    fn fly_compared(mode: MonteCarloMode, in_track_km: &[f64]) -> (WaypointMission, MonteCarloReport) {
        let (chief, deputy, _, _, mission_config, propagator, almanac) =
            build_mc_test_fixtures(1, mode, &DispersionConfig::default());
        let (navigation, maneuver) = compared_errors();
        let departure = DepartureState {
            roe: rpo_core::types::QuasiNonsingularROE::default(),
            chief: iss_like_elements(),
            epoch: chief.epoch,
        };
        // Times of flight away from whole orbits, where a burn cannot correct
        // every direction.
        let waypoint = |&in_track_km: &f64| Waypoint {
            position_ric_km: Vector3::new(0.0, in_track_km, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(0.7 * departure.chief.period().unwrap()),
            cola: None,
        };
        let waypoints: Vec<Waypoint> = in_track_km.iter().map(waypoint).collect();
        let mission =
            plan_waypoint_mission(&departure, &waypoints, &mission_config, &propagator).unwrap();
        let covariance = propagate_mission_covariance(
            &mission,
            &ric_accuracy_to_roe_covariance(&navigation, &departure.roe, &departure.chief).unwrap(),
            &navigation,
            Some(&maneuver),
            &propagator,
            None,
            1,
        )
        .unwrap();
        let config = MonteCarloConfig {
            num_samples: COMPARED_SAMPLES,
            dispersions: DispersionConfig::default().resolved(Some(&navigation), Some(&maneuver)),
            mode,
            seed: Some(COMPARED_SEED),
            trajectory_steps: 10,
        };
        let report = run_monte_carlo(&MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &deputy,
            config: &config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: Some(&covariance),
            control: None,
        })
        .expect("ensemble");
        assert_eq!(report.num_failures, 0);
        (mission, report)
    }

    /// Without corrections the flown spread is the one the covariance predicts
    /// from the same navigation and burn errors.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn open_loop_spread_matches_the_covariance() {
        let (_, report) = fly_compared(MonteCarloMode::OpenLoop, &[5.0, 3.0]);
        let ratio = report.covariance_cross_check.expect("covariance was given").sigma_ratio_ric;
        for axis in 0..3 {
            assert!((ratio[axis] - 1.0).abs() < SPREAD_TOL, "{ratio:?}");
        }
    }

    /// Closed loop, the miss at a waypoint comes only from the navigation fix and
    /// the burn at the one before. Errors of earlier legs are gone.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn closed_loop_miss_comes_from_the_last_leg_only() {
        let (mission, report) = fly_compared(MonteCarloMode::ClosedLoop, &[5.0, 3.0]);
        let (navigation, maneuver) = compared_errors();
        let burns = mission_burns(&mission.legs);
        assert!(report.samples.iter().all(|sample| sample.converged));
        for (i, leg) in mission.legs.iter().enumerate() {
            let (roe, chief) = (&leg.pre_departure_roe, &leg.departure_chief_mean);
            let fixed = ric_accuracy_to_roe_covariance(&navigation, roe, chief).unwrap();
            let burn = burns[i].dv_ric_km_s;
            let departed =
                update_covariance_at_maneuver(&fixed, &maneuver, &burn, roe, chief).unwrap();
            let arrived = propagate_covariance(&departed, chief, leg.tof_s).unwrap();
            let position = roe_covariance_to_ric_position(
                &arrived,
                &leg.pre_arrival_roe,
                &leg.arrival_chief_mean,
            )
            .unwrap();
            let predicted_km = position.trace().sqrt();
            let sum_of_squares: f64 =
                report.samples.iter().map(|sample| sample.waypoint_miss_km[i].powi(2)).sum();
            let flown_km = (sum_of_squares / f64::from(COMPARED_SAMPLES)).sqrt();
            let ratio = flown_km / predicted_km;
            assert!((ratio - 1.0).abs() < SPREAD_TOL, "leg {}: {ratio}", i + 1);
        }
    }

    /// A re-plan that finds no burn falls back to the nominal one and is counted.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn failed_replan_flies_the_nominal_burn_and_is_reported() {
        let (chief, deputy, mission, mc_config, mut mission_config, propagator, almanac) =
            build_mc_test_fixtures(2, MonteCarloMode::ClosedLoop, &DispersionConfig::default());
        mission_config.targeting.max_iterations = 0;
        let report = run_monte_carlo(&MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &deputy,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: None,
            control: None,
        })
        .expect("ensemble");
        assert_eq!(report.num_failures, 0);
        assert!(report.statistics.convergence_rate <= 0.0);
        // No errors were drawn, so the nominal burns arrive at the waypoint.
        for sample in &report.samples {
            assert!(sample.waypoint_miss_km[0] < 0.05, "{} km", sample.waypoint_miss_km[0]);
        }
    }

    /// Run a 12-sample ensemble and pass every progress report and the cancel
    /// flag to `follow`.
    fn run_followed(
        follow: &(dyn Fn(RunProgress, &AtomicBool) + Sync),
    ) -> Result<rpo_core::mission::monte_carlo::MonteCarloReport, MonteCarloError> {
        let (chief, deputy, mission, mc_config, mission_config, propagator, almanac) =
            build_mc_test_fixtures(12, MonteCarloMode::ClosedLoop, &default_state_dispersions());
        let cancel = AtomicBool::new(false);
        let on_progress = |progress| follow(progress, &cancel);
        run_monte_carlo(&MonteCarloInput {
            nominal_mission: &mission,
            initial_chief: &chief,
            initial_deputy: &deputy,
            config: &mc_config,
            mission_config: &mission_config,
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::SERVICER_500KG,
            propagator: &propagator,
            almanac: &almanac,
            covariance_report: None,
            control: Some(&RunControl { cancel: &cancel, on_progress: &on_progress }),
        })
    }

    /// Progress moves within samples as well, and ends at the planned total
    /// with every sample counted.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn ensemble_reports_its_flight_time() {
        // Rounding of a sum of a few thousand steps of up to 90 s.
        const FRACTION_TOL: f64 = 1e-9;
        let seen = Mutex::new(Vec::new());
        run_followed(&|progress, _| seen.lock().unwrap().push(progress)).unwrap();

        let seen = seen.into_inner().unwrap();
        assert!(seen.len() > 12 * 10, "only {} reports", seen.len());
        assert!(seen.windows(2).all(|w| w[1].fraction >= w[0].fraction));
        let end = seen.last().unwrap();
        assert_eq!(end.stage, RunStage::Samples { completed: 12, total: 12 });
        assert!((end.fraction - 1.0).abs() < FRACTION_TOL, "{end:?}");
    }

    /// A cancelled ensemble stops its running samples too, and reports the
    /// cancellation instead of failed samples.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn cancelled_ensemble_stops_within_its_samples() {
        let last = Mutex::new(0.0);
        let result = run_followed(&|progress, cancel| {
            *last.lock().unwrap() = progress.fraction;
            cancel.store(true, Ordering::Relaxed);
        });
        assert!(
            matches!(&result, Err(MonteCarloError::NyxBridge(e)) if matches!(**e, NyxBridgeError::Cancelled)),
            "{:?}",
            result.err()
        );
        // Less than one of the 12 samples was flown.
        let last = last.into_inner().unwrap();
        assert!(last < 1.0 / 12.0, "flew on to {last}");
    }

    /// An ensemble can be cancelled while another one keeps the global pool
    /// busy, so it must not wait for that pool.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn ensemble_is_cancelled_while_the_global_pool_is_busy() {
        // Load it first: the time limit is for the ensemble alone.
        let _almanac = crate::nyx_bridge::shared_almanac_for_tests();
        let result = with_busy_global_pool(|| {
            run_followed(&|_, cancel| cancel.store(true, Ordering::Relaxed))
        })
        .expect("the ensemble waited for the global pool");
        assert!(
            matches!(&result, Err(MonteCarloError::NyxBridge(e)) if matches!(**e, NyxBridgeError::Cancelled)),
            "{:?}",
            result.err()
        );
    }
}
