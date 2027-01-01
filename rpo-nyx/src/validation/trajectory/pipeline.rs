//! Mission-level validation orchestrator: assembles per-leg propagation,
//! pre-COLA baseline safety, and final [`ValidationReport`] construction.

use std::sync::Arc;

use anise::constants::frames::EARTH_J2000 as ANISE_EARTH_J2000;
use anise::prelude::Almanac;
use nyx_space::md::prelude::SpacecraftDynamics;

use rpo_core::mission::types::{
    ColaEffectivenessEntry, SafetyMetrics, TransferValidation, ValidationReport, WaypointMission,
};
use rpo_core::propagation::propagator::PropagationModel;
use rpo_core::types::{SpacecraftConfig, StateVector};

use super::super::eclipse::{build_eclipse_validation, find_flown_eclipses, EclipseSample};
use super::super::errors::ValidationError;
use super::super::statistics::{compute_leg_summaries, compute_report_statistics};
use super::super::transfer::{validate_transfer, TransferFlightCtx, TransferLeg};
use super::cola::ColaValidationInput;
use super::leg::{
    advance_leg_states, build_leg_comparison_points, collect_cola_effectiveness,
    propagate_leg, LegPropagationCtx, MidLegBurn, PlannedLegCtx,
};
use crate::nyx_bridge::{FlownSafetySamples, NyxBridgeError, TimedState};
use crate::run_control::{FlightMeter, RunControl, RunStage};

/// Configuration for nyx full-physics validation.
///
/// Groups sampling density and spacecraft properties that are shared
/// across [`validate_mission_nyx`] and its internal per-leg helpers.
#[derive(Debug, Clone, Copy)]
pub struct ValidationConfig {
    /// Number of intermediate comparison samples per leg (0 = final only).
    pub samples_per_leg: u32,
    /// Chief spacecraft properties (mass, drag area, SRP area, Cd, Cr).
    pub chief_config: SpacecraftConfig,
    /// Deputy spacecraft properties.
    pub deputy_config: SpacecraftConfig,
}

/// Bundled context for [`validate_mission_nyx`].
///
/// Groups the parameters that every validation call requires, following
/// the Codebase "struct-based public APIs" rule. Borrows everything;
/// caller is responsible for building `dynamics` via
/// [`build_full_physics_dynamics`](crate::nyx_bridge::build_full_physics_dynamics).
///
/// # Invariants
/// - `mission.legs` must be non-empty.
/// - `propagator` must be the one `mission` was planned with.
/// - `chief_initial` and `deputy_initial` must be valid bound ECI states.
/// - `almanac` must contain Earth frame data and planetary ephemerides.
/// - `dynamics` must be built from the same `almanac`.
pub struct ValidationPipelineCtx<'a> {
    /// Analytical waypoint mission to validate.
    pub mission: &'a WaypointMission,
    /// Propagation model the mission was planned with.
    pub propagator: &'a PropagationModel,
    /// Far-field transfer that leads to the mission start, if there is one.
    pub transfer: Option<&'a TransferLeg>,
    /// Chief ECI state at mission start.
    pub chief_initial: &'a StateVector,
    /// Deputy ECI state at mission start.
    pub deputy_initial: &'a StateVector,
    /// Validation sampling and spacecraft configuration.
    pub config: &'a ValidationConfig,
    /// COLA burns and analytical maneuvers for effectiveness comparison.
    pub cola: &'a ColaValidationInput,
    /// ANISE almanac with ephemeris and frame data.
    pub almanac: &'a Arc<Almanac>,
    /// Pre-built full-physics dynamics.
    pub dynamics: &'a SpacecraftDynamics,
    /// Progress reports and cancellation, for callers that follow the run.
    pub control: Option<&'a RunControl<'a>>,
}

/// Look up the ANISE Earth frame for eclipse queries, if eclipse data is present.
fn lookup_earth_frame(
    almanac: &Arc<Almanac>,
    eclipse_enabled: bool,
) -> Result<Option<anise::prelude::Frame>, ValidationError> {
    if eclipse_enabled {
        almanac
            .frame_info(ANISE_EARTH_J2000)
            .map(Some)
            .map_err(|e| {
                ValidationError::NyxBridge(Box::new(NyxBridgeError::FrameLookup { source: e }))
            })
    } else {
        Ok(None)
    }
}

/// Propagate the full mission without COLA impulses to compute baseline safety.
///
/// Runs a complete mission loop using the unified [`propagate_leg`] for every
/// leg, collecting only safety pairs (no comparison points, eclipse, or COLA
/// data). On legs that carry a COLA burn in the post-COLA path, a sentinel
/// [`MidLegBurn`] with `impulse_dv_ric_km_s = None` is passed so the sampling
/// grid is split at the same elapsed time as the post-COLA propagation; the
/// physical trajectory is unchanged because no impulse is applied. This keeps
/// the pre-COLA baseline and post-COLA trajectory sample-aligned bit-for-bit
/// on the shared segment, which the Safety Comparison table relies on.
///
/// This must be a full loop rather than per-leg branching because downstream
/// legs' initial states depend on whether COLA was applied in earlier legs.
///
/// # Invariants
/// - `mission.legs` must be non-empty
/// - `chief_initial` and `deputy_initial` must have valid epochs
/// - `ctx` must reference a valid almanac and spacecraft configurations
fn compute_pre_cola_safety(
    mission: &WaypointMission,
    chief_initial: &StateVector,
    deputy_initial: &StateVector,
    cola: &ColaValidationInput,
    ctx: &LegPropagationCtx<'_>,
) -> Result<SafetyMetrics, ValidationError> {
    let mut chief = *chief_initial;
    let mut deputy = *deputy_initial;
    let mut cumulative = 0.0_f64;
    let mut safety_samples = FlownSafetySamples::default();

    for (leg_idx, leg) in mission.legs.iter().enumerate() {
        ctx.meter.enter(RunStage::BaselineLeg {
            number: leg_idx + 1,
            total: mission.legs.len(),
        });
        // Match the sampling split of the post-COLA path when a burn exists
        // on this leg. impulse_dv_ric_km_s = None means "split grid but stay
        // on the same physical trajectory" -- this is the whole point of the
        // unification: segment 1 samples match bit-for-bit between the
        // pre-COLA baseline and the post-COLA path.
        let burn = cola.burns.iter().find(|c| c.leg_index == leg_idx).map(|c| MidLegBurn {
            elapsed_s: c.elapsed_s,
            impulse_dv_ric_km_s: None,
        });

        let out = propagate_leg(&chief, &deputy, leg, burn.as_ref(), ctx)?;

        safety_samples.push_leg(out.snapshots(cumulative), &out.reported);

        (chief, deputy) = advance_leg_states(
            &out.chief_results,
            &out.deputy_results,
            &leg.arrival_maneuver.dv_ric_km_s,
        )?;
        cumulative += leg.tof_s;
    }

    Ok(safety_samples.metrics(&safety_samples.reported_states()?)?)
}

/// Flight time the validation simulates, summed over both spacecraft (s).
///
/// Legs are flown twice when there are avoidance burns, once without them.
fn planned_flight_s(pipeline: &ValidationPipelineCtx<'_>) -> f64 {
    let legs_s: f64 = pipeline.mission.legs.iter().map(|leg| leg.tof_s).sum();
    let passes = if pipeline.cola.burns.is_empty() { 1.0 } else { 2.0 };
    let transfer_s = pipeline.transfer.map_or(0.0, |leg| leg.transfer.tof_s);
    2.0 * (passes * legs_s + transfer_s)
}

/// Fly the far-field transfer, if the mission has one.
fn check_transfer(
    pipeline: &ValidationPipelineCtx<'_>,
    meter: &FlightMeter<'_>,
) -> Result<Option<TransferValidation>, ValidationError> {
    let ctx = TransferFlightCtx {
        chief_config: &pipeline.config.chief_config,
        deputy_config: &pipeline.config.deputy_config,
        almanac: pipeline.almanac,
        dynamics: pipeline.dynamics,
        meter,
    };
    pipeline
        .transfer
        .map(|leg| {
            meter.enter(RunStage::Transfer);
            validate_transfer(leg, pipeline.chief_initial, &ctx)
        })
        .transpose()
}

/// Validate a waypoint mission against nyx full-physics propagation.
///
/// Propagates chief and deputy through each mission leg using nyx with full
/// force models (J2 harmonics, drag, SRP, Sun/Moon third-body), applies
/// impulsive delta-v maneuvers at burn epochs, and compares the resulting RIC
/// trajectory against the analytical trajectory from the mission planner.
///
/// A far-field transfer, when given, is flown separately and reported as an
/// arrival error. The legs still start from `chief_initial` and
/// `deputy_initial`, so their errors do not include it.
///
/// # Algorithm
/// 1. For each leg: propagate chief through nyx, apply departure delta-v to deputy,
///    propagate deputy through nyx, sample, and compare each RIC state with the
///    plan at the same time.
/// 2. At leg boundaries: apply arrival delta-v, advance to next leg.
/// 3. Find the closest distances on the flown path, between samples as well.
/// 4. Compute aggregate statistics and return report.
///
/// # Invariants
/// - `mission.legs` must be non-empty (at least one maneuver leg)
/// - `chief_initial` and `deputy_initial` must be valid bound ECI states at mission start epoch
/// - `almanac` must contain Earth frame data (`IAU_EARTH`) and planetary ephemerides
///
/// # Arguments
/// * `mission` -- Analytical waypoint mission (from `plan_waypoint_mission`)
/// * `chief_initial` -- Chief ECI state at mission start
/// * `deputy_initial` -- Deputy ECI state at mission start
/// * `config` -- Validation settings (sampling density, spacecraft properties)
/// * `almanac` -- Full-physics ANISE almanac (from `load_full_almanac`)
///
/// # Errors
/// Returns [`ValidationError`] if the mission has no legs, almanac frame lookup
/// fails, dynamics setup fails, propagation fails, or safety analysis fails.
/// A run stopped through `control` returns [`NyxBridgeError::Cancelled`] inside
/// [`ValidationError::NyxBridge`].
pub fn validate_mission_nyx(
    pipeline: &ValidationPipelineCtx<'_>,
) -> Result<ValidationReport, ValidationError> {
    let ValidationPipelineCtx {
        mission,
        propagator,
        transfer: _,
        chief_initial,
        deputy_initial,
        config,
        cola,
        almanac,
        dynamics,
        control,
    } = pipeline;

    if mission.legs.is_empty() {
        return Err(ValidationError::EmptyTrajectory);
    }

    let mut chief_state = **chief_initial;
    let mut deputy_state = **deputy_initial;
    let mut cumulative_time = 0.0_f64;
    let mut leg_points = Vec::with_capacity(mission.legs.len());
    let mut cola_effectiveness: Vec<ColaEffectivenessEntry> =
        Vec::with_capacity(cola.burns.len());
    let mut safety_samples = FlownSafetySamples::default();
    let mut eclipse_samples: Vec<EclipseSample> = Vec::new();
    let mut chief_path: Vec<TimedState> = Vec::new();

    let earth_frame = lookup_earth_frame(almanac, mission.eclipse.is_some())?;

    let num_legs = mission.legs.len();
    let meter = FlightMeter::new(
        *control,
        planned_flight_s(pipeline),
        RunStage::Leg { number: 1, total: num_legs },
    );
    let ctx = LegPropagationCtx {
        samples_per_leg: config.samples_per_leg,
        chief_config: &config.chief_config,
        deputy_config: &config.deputy_config,
        almanac,
        dynamics,
        meter: &meter,
    };

    // Pre-COLA pass: when COLA burns exist, propagate without COLA to
    // establish a baseline numerical safety for apples-to-apples comparison.
    // The pre-COLA path threads `cola` through so it can split sampling at
    // the same elapsed_s as the post-COLA path (impulse = None), giving
    // bit-identical segment-1 sampling grids between the two paths.
    let pre_cola_numerical_safety = if cola.burns.is_empty() {
        None
    } else {
        Some(compute_pre_cola_safety(
            mission, chief_initial, deputy_initial, cola, &ctx,
        )?)
    };

    for (leg_idx, leg) in mission.legs.iter().enumerate() {
        meter.enter(RunStage::Leg { number: leg_idx + 1, total: num_legs });
        let burn = cola.burns.iter().find(|c| c.leg_index == leg_idx).map(|c| MidLegBurn {
            elapsed_s: c.elapsed_s,
            impulse_dv_ric_km_s: Some(c.dv_ric_km_s),
        });
        let flown = propagate_leg(&chief_state, &deputy_state, leg, burn.as_ref(), &ctx)?;
        collect_cola_effectiveness(&flown, leg_idx, cola, &mut cola_effectiveness);

        let planned = PlannedLegCtx {
            leg,
            leg_index: leg_idx,
            propagator,
            start_s: cumulative_time,
        };
        let leg_output = build_leg_comparison_points(&flown, &planned, earth_frame, almanac)?;
        eclipse_samples.extend(leg_output.eclipse_samples);
        leg_points.push(leg_output.points);
        safety_samples.push_leg(flown.snapshots(cumulative_time), &flown.reported);
        chief_path.extend(flown.chief_path(cumulative_time));

        (chief_state, deputy_state) = advance_leg_states(
            &flown.chief_results,
            &flown.deputy_results,
            &leg.arrival_maneuver.dv_ric_km_s,
        )?;
        cumulative_time += leg.tof_s;
    }

    let numerical_safety = safety_samples.metrics(&safety_samples.reported_states()?)?;

    // Compute eclipse validation if eclipse data is present
    let eclipse_validation = match mission.eclipse.as_ref() {
        Some(planned) => {
            let flown = find_flown_eclipses(&chief_path, almanac)?;
            build_eclipse_validation(planned, &eclipse_samples, &flown.intervals)
        }
        None => None,
    };

    // Compute per-leg summaries (single pass), then derive aggregate stats
    let leg_summaries = compute_leg_summaries(&leg_points);
    let stats = compute_report_statistics(&leg_summaries);

    Ok(ValidationReport {
        transfer: check_transfer(pipeline, &meter)?,
        leg_points,
        max_position_error_km: stats.max_position_error_km,
        mean_position_error_km: stats.mean_position_error_km,
        rms_position_error_km: stats.rms_position_error_km,
        max_velocity_error_km_s: stats.max_velocity_error_km_s,
        analytical_safety: mission.safety,
        numerical_safety,
        pre_cola_numerical_safety,
        chief_config: config.chief_config,
        deputy_config: config.deputy_config,
        eclipse_validation,
        cola_effectiveness,
        leg_summaries,
    })
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Mutex;

    use nalgebra::Vector3;

    use super::{
        validate_mission_nyx, NyxBridgeError, RunControl, RunStage, ValidationConfig,
        ValidationError, ValidationPipelineCtx, ValidationReport,
    };
    use crate::nyx_bridge;
    use crate::run_control::{with_busy_global_pool, RunProgress};
    use rpo_core::mission::config::MissionConfig;
    use rpo_core::mission::types::Waypoint;
    use rpo_core::propagation::propagator::PropagationModel;
    use rpo_core::test_helpers::{DMF_RATE_NONZERO_LOWER_BOUND, DMF_RATE_UPPER_BOUND};
    use rpo_core::types::SpacecraftConfig;

    use super::super::cola::{ColaBurn, ColaValidationInput};
    use crate::validation::test_scenario;

    // =========================================================================
    // Full-Physics Integration Tests
    // =========================================================================

    /// Position tolerance for a single-leg transfer (~1 orbit).
    /// Unmodeled perturbations (drag, SRP, 3rd-body) contribute ~50m total;
    /// 10x margin gives 0.5 km.
    const FULL_PHYSICS_SINGLE_LEG_POS_TOL_KM: f64 = 0.5;

    /// Position tolerance for a multi-leg mission (~3 legs x 0.75 period each).
    /// ~3x single-leg tolerance plus maneuver state mismatch across legs.
    const FULL_PHYSICS_MULTI_LEG_POS_TOL_KM: f64 = 3.0;

    /// Position tolerance for drag STM vs nyx comparison.
    /// DMF linear fit error + unmodeled SRP/3rd-body over 1 orbit.
    const DRAG_STM_VS_NYX_POS_TOL_KM: f64 = 1.0;

    /// Guard threshold for improvement ratio computation (km).
    /// When the J2-only error is below this threshold, the improvement ratio
    /// is numerically meaningless (division by near-zero). Skip the diagnostic.
    const IMPROVEMENT_RATIO_GUARD_KM: f64 = 1e-10;

    /// Agreement between runs that differ only in how many samples they report.
    /// They integrate the same motion with different step boundaries and
    /// interpolate about 1 mm off at most; 1 cm leaves margin for both.
    const SAMPLING_INDEPENDENCE_TOL_KM: f64 = 1.0e-5;

    /// The closest distances and the position error at a given time are facts
    /// about the flight. They must not depend on `samples_per_leg`, also when it
    /// does not divide the planner's trajectory steps.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn results_do_not_depend_on_sampling() {
        use test_scenario::{
            iss_formation_roe, plan_mission, validate_planned, PlanAndValidateInput,
            ValidationContext,
        };

        let ctx = ValidationContext::iss_with_formation(&iss_formation_roe(0.3, -0.2, 0.2, 0.0));
        let period = ctx.chief_elements.period().unwrap();
        let waypoint = |r, i, c| Waypoint {
            position_ric_km: Vector3::new(r, i, c),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(0.7 * period),
        };
        let waypoints = [waypoint(0.5, 2.0, 0.5), waypoint(-0.3, -1.5, 0.2)];
        let config = MissionConfig::default();
        let cola = ColaValidationInput::default();
        let input = |samples_per_leg| PlanAndValidateInput {
            waypoints: &waypoints,
            config: &config,
            propagator: &PropagationModel::J2Stm,
            chief_config: SpacecraftConfig::SERVICER_500KG,
            deputy_config: SpacecraftConfig::SERVICER_500KG,
            samples_per_leg,
            cola_input: &cola,
        };
        let mission = plan_mission(&ctx, &input(1));
        let reference = validate_planned(&ctx, &mission, &input(330));

        for samples_per_leg in [0_u32, 1, 3, 11, 110] {
            let report = validate_planned(&ctx, &mission, &input(samples_per_leg));
            let (found, expected) =
                (report.numerical_safety.operational, reference.numerical_safety.operational);
            for (name, a, b) in [
                ("3D", found.min_distance_3d_km, expected.min_distance_3d_km),
                ("R/C", found.min_rc_separation_km, expected.min_rc_separation_km),
            ] {
                assert!(
                    (a - b).abs() < SAMPLING_INDEPENDENCE_TOL_KM,
                    "{name} at {samples_per_leg} samples: {a} km, at 330: {b} km",
                );
            }

            let expected_len = usize::try_from(samples_per_leg).unwrap() + 1;
            for (points, reference_points) in report.leg_points.iter().zip(&reference.leg_points) {
                assert_eq!(points.len(), expected_len);
                for p in points {
                    let same_time = reference_points
                        .iter()
                        .find(|q| (q.elapsed_s - p.elapsed_s).abs() < 1.0e-6)
                        .expect("330 is a multiple of every tested count");
                    assert!(
                        (p.position_error_km - same_time.position_error_km).abs()
                            < SAMPLING_INDEPENDENCE_TOL_KM,
                        "position error at {} s with {samples_per_leg} samples: {} km, \
                         with 330: {} km",
                        p.elapsed_s, p.position_error_km, same_time.position_error_km,
                    );
                }
            }
        }
    }

    /// Single-leg transfer with nonzero initial ROE and mixed-axis waypoint,
    /// validated against nyx full-physics propagation.
    ///
    /// Chief: ISS-like orbit. Deputy: ~300m-scale formation (nonzero dex, dey, dix).
    /// Waypoint: [0.5, 3.0, 1.0] RIC km, TOF = 0.8 orbital periods.
    /// Non-integer period avoids CW singularity at nt = 2pi (rank-1 `phi_rv`).
    /// 50 samples for detailed error characterization.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn validate_full_physics_single_leg() {
        use test_scenario::{
            iss_formation_roe, plan_and_validate, DEFAULT_VALIDATION_SAMPLES_PER_LEG,
            PlanAndValidateInput, ValidationContext,
        };

        let formation_roe = iss_formation_roe(0.3, -0.2, 0.2, 0.0);
        let ctx = ValidationContext::iss_with_formation(&formation_roe);
        let period = ctx.chief_elements.period().unwrap();
        let waypoints = [Waypoint {
            position_ric_km: Vector3::new(0.5, 3.0, 1.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(0.8 * period),
        }];

        let report = plan_and_validate(
            &ctx,
            &PlanAndValidateInput {
                waypoints: &waypoints,
                config: &MissionConfig::default(),
                propagator: &PropagationModel::J2Stm,
                chief_config: SpacecraftConfig::SERVICER_500KG,
                deputy_config: SpacecraftConfig::SERVICER_500KG,
                samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
                cola_input: &ColaValidationInput::default(),
            },
        );

        // Per-point error logging (every 10th sample)
        for (leg_idx, points) in report.leg_points.iter().enumerate() {
            for (i, p) in points.iter().enumerate() {
                if i % 10 == 0 || i == points.len() - 1 {
                    eprintln!(
                        "  leg {leg_idx} sample {i:>3}: t={:.0}s  pos_err={:.4} km",
                        p.elapsed_s, p.position_error_km,
                    );
                }
            }
        }

        eprintln!(
            "Full-physics single-leg: max={:.4} km, mean={:.4} km, rms={:.4} km",
            report.max_position_error_km,
            report.mean_position_error_km,
            report.rms_position_error_km,
        );

        assert_eq!(report.leg_points.len(), 1, "should have 1 leg");
        assert!(
            report.max_position_error_km < FULL_PHYSICS_SINGLE_LEG_POS_TOL_KM,
            "max position error = {:.4} km (expected < {FULL_PHYSICS_SINGLE_LEG_POS_TOL_KM})",
            report.max_position_error_km,
        );
        assert!(
            report.rms_position_error_km <= report.max_position_error_km,
            "RMS ({:.4}) should be <= max ({:.4})",
            report.rms_position_error_km,
            report.max_position_error_km,
        );
    }

    /// Multi-waypoint mission with nonzero initial ROE and mixed-axis waypoints,
    /// validated against nyx full-physics propagation.
    ///
    /// Chief: ISS-like orbit. Deputy: ~300m-scale formation.
    /// 3 waypoints with 0.75-period TOF each, spanning R/I/C axes.
    /// Per-leg error characterization and error-growth logging.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn validate_full_physics_multi_waypoint() {
        use test_scenario::{
            iss_formation_roe, plan_and_validate, DEFAULT_VALIDATION_SAMPLES_PER_LEG,
            PlanAndValidateInput, ValidationContext,
        };

        let formation_roe = iss_formation_roe(0.3, -0.2, 0.2, 0.0);
        let ctx = ValidationContext::iss_with_formation(&formation_roe);
        let period = ctx.chief_elements.period().unwrap();
        let tof = 0.75 * period;
        let waypoints = [
            Waypoint {
                position_ric_km: Vector3::new(0.5, 3.0, 0.5),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
            },
            Waypoint {
                position_ric_km: Vector3::new(1.0, -2.0, 1.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
            },
            Waypoint {
                position_ric_km: Vector3::new(0.0, 1.0, 0.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
            },
        ];

        let report = plan_and_validate(
            &ctx,
            &PlanAndValidateInput {
                waypoints: &waypoints,
                config: &MissionConfig::default(),
                propagator: &PropagationModel::J2Stm,
                chief_config: SpacecraftConfig::SERVICER_500KG,
                deputy_config: SpacecraftConfig::SERVICER_500KG,
                samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
                cola_input: &ColaValidationInput::default(),
            },
        );

        // Per-leg error characterization
        for (leg_idx, points) in report.leg_points.iter().enumerate() {
            let leg_max = points
                .iter()
                .map(|p| p.position_error_km)
                .fold(0.0_f64, f64::max);
            eprintln!("  leg {leg_idx}: max_pos_err = {leg_max:.4} km ({} samples)", points.len());
        }

        eprintln!(
            "Full-physics multi-waypoint: max={:.4} km, mean={:.4} km, rms={:.4} km",
            report.max_position_error_km,
            report.mean_position_error_km,
            report.rms_position_error_km,
        );

        assert_eq!(report.leg_points.len(), 3, "should have 3 legs");
        assert!(
            report.max_position_error_km < FULL_PHYSICS_MULTI_LEG_POS_TOL_KM,
            "max position error = {:.4} km (expected < {FULL_PHYSICS_MULTI_LEG_POS_TOL_KM})",
            report.max_position_error_km,
        );
    }

    /// End-to-end drag STM validation: extract DMF rates from nyx, plan with
    /// J2+drag STM, validate against nyx full-physics propagation.
    ///
    /// 1. ISS-like orbit, deputy colocated (zero ROE)
    /// 2. Chief: `SERVICER_500KG` (B*=0.0044), Deputy: 200kg/2m2 (B*=0.022, ~5x higher)
    /// 3. Extract DMF rates -> `DragConfig`
    /// 4. Plan with `J2DragStm`: single V-bar waypoint [0,5,0], 0.8 periods
    ///    (non-integer period avoids CW singularity at nt = 2pi)
    /// 5. Plan same with `J2Stm` for comparison
    /// 6. Validate both against nyx
    /// 7. Assert drag-aware error < tolerance; log improvement ratio
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn validate_drag_stm_vs_nyx_drag() {
        use test_scenario::{
            plan_and_validate, DEFAULT_VALIDATION_SAMPLES_PER_LEG, PlanAndValidateInput,
            ValidationContext,
        };

        let ctx = ValidationContext::iss_colocated();
        let chief_config = SpacecraftConfig::SERVICER_500KG;
        let deputy_config = SpacecraftConfig {
            dry_mass_kg: 200.0,
            drag_area_m2: 2.0,
            ..SpacecraftConfig::SERVICER_500KG
        };

        // Step 1: Extract DMF rates (uses the shared almanac from `ctx`).
        let drag = nyx_bridge::extract_dmf_rates(
            &ctx.chief_state,
            &ctx.deputy_state,
            &chief_config,
            &deputy_config,
            &ctx.almanac,
        )
        .expect("DMF extraction should succeed");

        eprintln!(
            "DMF rates: da_dot={:.4e}, dex_dot={:.4e}, dey_dot={:.4e}",
            drag.da_dot, drag.dex_dot, drag.dey_dot,
        );

        assert!(
            drag.da_dot.abs() > DMF_RATE_NONZERO_LOWER_BOUND,
            "da_dot should be nonzero, got {:.2e}",
            drag.da_dot,
        );
        assert!(
            drag.da_dot < 0.0,
            "da_dot should be negative (deputy decays faster), got {:.2e}",
            drag.da_dot,
        );
        assert!(
            drag.da_dot.abs() < DMF_RATE_UPPER_BOUND,
            "da_dot = {:.2e} seems unreasonably large",
            drag.da_dot,
        );

        // Step 2: plan & validate with both propagators, sharing scaffolding.
        let period = ctx.chief_elements.period().unwrap();
        let waypoints = [Waypoint {
            position_ric_km: Vector3::new(0.0, 5.0, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(0.8 * period),
        }];
        let config = MissionConfig::default();
        let default_cola = ColaValidationInput::default();

        let drag_propagator = PropagationModel::J2DragStm { drag };
        let drag_report = plan_and_validate(
            &ctx,
            &PlanAndValidateInput {
                waypoints: &waypoints,
                config: &config,
                propagator: &drag_propagator,
                chief_config,
                deputy_config,
                samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
                cola_input: &default_cola,
            },
        );

        let j2_propagator = PropagationModel::J2Stm;
        let j2_report = plan_and_validate(
            &ctx,
            &PlanAndValidateInput {
                waypoints: &waypoints,
                config: &config,
                propagator: &j2_propagator,
                chief_config,
                deputy_config,
                samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
                cola_input: &default_cola,
            },
        );

        eprintln!(
            "Drag STM vs nyx: max={:.4} km, mean={:.4} km, rms={:.4} km",
            drag_report.max_position_error_km,
            drag_report.mean_position_error_km,
            drag_report.rms_position_error_km,
        );
        eprintln!(
            "J2-only vs nyx:  max={:.4} km, mean={:.4} km, rms={:.4} km",
            j2_report.max_position_error_km,
            j2_report.mean_position_error_km,
            j2_report.rms_position_error_km,
        );

        // Diagnostic: improvement ratio (not hard-asserted -- SRP/3rd-body may dominate)
        if j2_report.max_position_error_km > IMPROVEMENT_RATIO_GUARD_KM {
            let improvement = j2_report.max_position_error_km / drag_report.max_position_error_km;
            eprintln!("Drag/J2 improvement ratio: {improvement:.2}x");
            if improvement < 1.0 {
                eprintln!(
                    "  Note: drag STM did not improve over J2-only for this scenario. \
                     For short single-orbit transfers with colocated start, differential \
                     drag effect may be negligible vs unmodeled perturbations (SRP, 3rd-body)."
                );
            }
        }

        assert!(
            drag_report.max_position_error_km < DRAG_STM_VS_NYX_POS_TOL_KM,
            "drag STM max error = {:.4} km (expected < {DRAG_STM_VS_NYX_POS_TOL_KM})",
            drag_report.max_position_error_km,
        );
    }

    /// Safety metrics comparison: analytical (ROE-based) vs numerical (nyx) safety.
    ///
    /// Chief: ISS-like. Deputy: formation with perpendicular e/i vectors for
    /// meaningful e/i separation (dex=0.5/a, diy=0.5/a).
    /// 3 waypoints with 0.75-period TOF, safety analysis enabled.
    /// Compares R/C separation, 3D distance, and e/i separation between
    /// analytical and numerical trajectories.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn validate_safety_full_physics() {
        use rpo_core::mission::config::SafetyConfig;

        use test_scenario::{
            assert_safety_agreement, iss_formation_roe, plan_and_validate,
            DEFAULT_VALIDATION_SAMPLES_PER_LEG, PlanAndValidateInput, ValidationContext,
        };

        // Perpendicular e/i vectors: dex along ex, diy along iy -> meaningful separation.
        let formation_roe = iss_formation_roe(0.5, 0.0, 0.0, 0.5);
        let ctx = ValidationContext::iss_with_formation(&formation_roe);

        let period = ctx.chief_elements.period().unwrap();
        let tof = 0.75 * period;
        let waypoints = [
            Waypoint {
                position_ric_km: Vector3::new(0.0, 3.0, 0.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
            },
            Waypoint {
                position_ric_km: Vector3::new(0.5, 5.0, 0.5),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
            },
            Waypoint {
                position_ric_km: Vector3::new(0.0, 2.0, 0.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
            },
        ];
        let config = MissionConfig {
            safety: Some(SafetyConfig::default()),
            ..MissionConfig::default()
        };

        let report = plan_and_validate(
            &ctx,
            &PlanAndValidateInput {
                waypoints: &waypoints,
                config: &config,
                propagator: &PropagationModel::J2Stm,
                chief_config: SpacecraftConfig::SERVICER_500KG,
                deputy_config: SpacecraftConfig::SERVICER_500KG,
                samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
                cola_input: &ColaValidationInput::default(),
            },
        );

        // Analytical safety must be present (we enabled it via SafetyConfig).
        let analytical = report
            .analytical_safety
            .as_ref()
            .expect("analytical safety should be present (SafetyConfig enabled)");
        assert_safety_agreement(analytical, &report.numerical_safety);
    }

    /// End-to-end COLA effectiveness validation.
    ///
    /// Plans a mission with a close POCA, computes avoidance, validates with nyx,
    /// and asserts that the burn fires before the pass, that nyx sees the pass
    /// without the burn, and that nyx meets the target after it.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    #[allow(clippy::too_many_lines)]
    fn validate_cola_effectiveness() {
        use rpo_core::mission::closest_approach::find_closest_approaches;
        use rpo_core::mission::config::SafetyConfig;
        use rpo_core::mission::{assess_cola, ClosestApproach, ColaAssessment, ColaConfig};

        use test_scenario::{
            assert_cola_effectiveness, iss_formation_roe, plan_mission, validate_planned,
            DEFAULT_VALIDATION_SAMPLES_PER_LEG, PlanAndValidateInput, ValidationContext,
        };

        // Deputy: formation sized so POCA ~ 0.1 km (below 0.2 km threshold).
        let formation_roe = iss_formation_roe(0.0, 0.1, 0.1, 0.0);
        let ctx = ValidationContext::iss_with_formation(&formation_roe);

        // Waypoint: along-track displacement over 1.3 periods. The pass comes late
        // in the leg, which leaves room for a burn location ahead of it.
        let period = ctx.chief_elements.period().unwrap();
        let waypoints = [Waypoint {
            position_ric_km: Vector3::new(0.0, 0.3, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(1.3 * period),
        }];
        let propagator = PropagationModel::J2Stm;
        let config = MissionConfig {
            safety: Some(SafetyConfig {
                min_distance_3d_km: 0.2,
                min_ei_separation_km: 0.0,
            }),
            ..MissionConfig::default()
        };

        // Plan the mission once (no nyx validation yet) so we can compute
        // POCA + assess COLA off the planned trajectory.
        let default_cola = ColaValidationInput::default();
        let plan_input = PlanAndValidateInput {
            waypoints: &waypoints,
            config: &config,
            propagator: &propagator,
            chief_config: SpacecraftConfig::SERVICER_500KG,
            deputy_config: SpacecraftConfig::SERVICER_500KG,
            samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
            cola_input: &default_cola,
        };
        let mission = plan_mission(&ctx, &plan_input);

        // COLA assessment: target distance intentionally modest.
        let cola_config = ColaConfig {
            target_distance_km: 0.2,
            max_dv_km_s: 0.01,
        };
        let poca: Vec<Vec<ClosestApproach>> = mission
            .legs
            .iter()
            .enumerate()
            .map(|(i, leg)| {
                find_closest_approaches(&leg.coast_departure(), leg.tof_s, &propagator, i)
                .expect("POCA computation should succeed for test formation")
            })
            .collect();
        let assessment = assess_cola(&mission, &poca, &propagator, &cola_config);
        let maneuvers = match &assessment {
            ColaAssessment::Avoidance { maneuvers, skipped } => {
                // The formation starts inside the target distance. That is
                // reported, and the later pass still gets its burn.
                assert_eq!(skipped.len(), 1, "only the start: {skipped:?}");
                assert!(skipped[0].error_message.contains("starts"), "{skipped:?}");
                maneuvers.clone()
            }
            other => panic!("expected an avoidance burn on the leg, got {other:?}"),
        };
        assert_eq!(maneuvers.len(), 1, "one violating leg needs one burn");

        // The burn must precede the first pass below the target.
        let leg_start = mission.legs[0].departure_maneuver.epoch;
        let burn_s = (maneuvers[0].epoch - leg_start).to_seconds();
        let first_pass_s = poca[0]
            .iter()
            .filter(|p| {
                !p.is_at_leg_start() && p.distance_km < cola_config.target_distance_km
            })
            .map(|p| p.elapsed_s)
            .fold(f64::INFINITY, f64::min);
        assert!(
            burn_s < first_pass_s,
            "burn at {burn_s:.0} s must precede the pass at {first_pass_s:.0} s",
        );

        let cola_burns = super::super::cola::convert_cola_to_burns(Some(&maneuvers), &mission)
            .expect("COLA burn conversion should succeed");
        let cola_input = ColaValidationInput {
            burns: cola_burns,
            analytical_maneuvers: maneuvers.clone(),
            target_distance_km: Some(cola_config.target_distance_km),
        };

        // Now validate the (same) planned mission against nyx, passing the
        // populated COLA input so the report carries effectiveness data.
        let validate_input = PlanAndValidateInput {
            cola_input: &cola_input,
            ..plan_input
        };
        let report = validate_planned(&ctx, &mission, &validate_input);

        // Assert effectiveness data is populated, then check each entry.
        assert!(
            !report.cola_effectiveness.is_empty(),
            "COLA effectiveness should be populated when COLA burns are present",
        );
        for eff in &report.cola_effectiveness {
            assert_cola_effectiveness(eff);
        }

        // nyx must meet the target after the burn. The deputy departs inside the
        // target distance, so only the part after the burn can be held to it.
        assert_eq!(
            report.cola_effectiveness[0].threshold_met,
            Some(true),
            "nyx should clear the target after the burn: {:?}",
            report.cola_effectiveness[0],
        );

        // Without the burn nyx must see the close pass. A baseline minimum below
        // the whole-leg minimum with the burn means the burn removed that pass.
        let target_km = cola_config.target_distance_km;
        let baseline_km = report
            .pre_cola_numerical_safety
            .as_ref()
            .expect("pre-COLA baseline should be present when COLA burns are injected")
            .operational
            .min_distance_3d_km;
        let with_burn_km = report.numerical_safety.operational.min_distance_3d_km;
        assert!(
            baseline_km < target_km && baseline_km < with_burn_km,
            "nyx min distance without burn {baseline_km:.3} km, with burn {with_burn_km:.3} km, \
             target {target_km:.3} km",
        );
    }

    /// End-to-end regression: pre-COLA baseline safety must match post-COLA
    /// safety in the pre-burn window, since COLA cannot affect the pre-burn
    /// portion of the trajectory. This is the test that would have caught
    /// the sampling artifact where post-COLA looked worse than pre-COLA in
    /// the validate.md Safety Comparison table.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn pre_cola_and_post_cola_pre_burn_window_match_within_sampling_tolerance() {
        use rpo_core::constants::{TEST_F64_POSITION_NOISE_KM, TEST_SAMPLING_REGRESSION_TOL_KM};
        use rpo_core::mission::config::MissionConfig;
        use rpo_core::mission::types::Waypoint;

        use test_scenario::{
            iss_formation_roe, plan_mission, DEFAULT_VALIDATION_SAMPLES_PER_LEG,
            PlanAndValidateInput, ValidationContext,
        };

        // Mid-coast COLA burn time, prime-ish to avoid coinciding with sampling grid points.
        const MID_COAST_BURN_ELAPSED_S: f64 = 709.0;

        // Build a single-leg mission with a nonzero formation so the ROE
        // trajectory is interesting. COLA burn will be injected at mid-leg.
        let formation = iss_formation_roe(0.3, -0.2, 0.2, 0.0);
        let ctx = ValidationContext::iss_with_formation(&formation);

        let period = ctx.chief_elements.period().unwrap();
        let waypoint = Waypoint {
            position_ric_km: Vector3::new(0.5, 3.0, 1.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(0.8 * period),
        };

        let default_cola = ColaValidationInput::default();
        let propagator = PropagationModel::J2Stm;
        let input = PlanAndValidateInput {
            waypoints: &[waypoint],
            config: &MissionConfig::default(),
            propagator: &propagator,
            chief_config: SpacecraftConfig::SERVICER_500KG,
            deputy_config: SpacecraftConfig::SERVICER_500KG,
            samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
            cola_input: &default_cola,
        };
        let mission = plan_mission(&ctx, &input);

        // COLA burn at MID_COAST_BURN_ELAPSED_S. The dv is small enough not to
        // blow up the trajectory but large enough that the post-burn segment
        // diverges from the baseline.
        let leg_tof_s = mission.legs[0].tof_s;
        assert!(MID_COAST_BURN_ELAPSED_S < leg_tof_s, "burn time must be inside leg tof");
        let cola = ColaValidationInput {
            burns: vec![ColaBurn {
                leg_index: 0,
                elapsed_s: MID_COAST_BURN_ELAPSED_S,
                dv_ric_km_s: Vector3::new(0.0, 0.001, 0.0),
            }],
            analytical_maneuvers: vec![],
            target_distance_km: None,
        };

        let val_config = super::ValidationConfig {
            samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
            chief_config: SpacecraftConfig::SERVICER_500KG,
            deputy_config: SpacecraftConfig::SERVICER_500KG,
        };

        let dynamics = crate::nyx_bridge::build_full_physics_dynamics(&ctx.almanac)
            .expect("dynamics should build from test almanac");
        let pipeline = crate::validation::ValidationPipelineCtx {
            mission: &mission,
            propagator: &PropagationModel::J2Stm,
            transfer: None,
            chief_initial: &ctx.chief_state,
            deputy_initial: &ctx.deputy_state,
            config: &val_config,
            cola: &cola,
            almanac: &ctx.almanac,
            dynamics: &dynamics,
            control: None,
        };
        let report = crate::validation::validate_mission_nyx(&pipeline)
            .expect("validation should succeed");

        let pre_cola = report
            .pre_cola_numerical_safety
            .as_ref()
            .expect("pre_cola_numerical_safety must be populated when COLA is present");
        let post_cola_min_3d_km = report.numerical_safety.operational.min_distance_3d_km;
        let pre_cola_min_3d_km = pre_cola.operational.min_distance_3d_km;

        // COLA can only reduce the post-burn minimum; it cannot affect
        // pre-burn. So pre_cola_min_3d must be <= post_cola_min_3d +
        // sampling_tolerance.
        let delta_km = (pre_cola_min_3d_km - post_cola_min_3d_km).abs();
        assert!(
            delta_km < TEST_SAMPLING_REGRESSION_TOL_KM
                || pre_cola_min_3d_km <= post_cola_min_3d_km + TEST_SAMPLING_REGRESSION_TOL_KM,
            "pre-COLA min ({pre_cola_min_3d_km:.9} km) must be <= post-COLA min ({post_cola_min_3d_km:.9} km) \
             within sampling tolerance; delta = {delta_km:.9} km"
        );

        assert!(
            (pre_cola_min_3d_km - post_cola_min_3d_km).abs() < TEST_F64_POSITION_NOISE_KM
                || pre_cola_min_3d_km <= post_cola_min_3d_km,
            "pre-COLA min must equal post-COLA min or be strictly less (COLA only acts post-split); \
             pre = {pre_cola_min_3d_km:.12} km, post = {post_cola_min_3d_km:.12} km"
        );
    }

    /// Validate a one-leg mission with an avoidance burn, which is flown twice,
    /// and pass every progress report and the cancel flag to `follow`.
    fn validate_followed(
        follow: &(dyn Fn(RunProgress, &AtomicBool) + Sync),
    ) -> Result<ValidationReport, ValidationError> {
        use test_scenario::{iss_formation_roe, plan_mission, PlanAndValidateInput, ValidationContext};

        let ctx = ValidationContext::iss_with_formation(&iss_formation_roe(0.3, -0.2, 0.2, 0.0));
        let config = ValidationConfig {
            samples_per_leg: 10,
            chief_config: SpacecraftConfig::SERVICER_500KG,
            deputy_config: SpacecraftConfig::SERVICER_500KG,
        };
        let mission = plan_mission(&ctx, &PlanAndValidateInput {
            waypoints: &[rpo_core::mission::types::Waypoint {
                position_ric_km: Vector3::new(0.5, 3.0, 1.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(4200.0),
            }],
            config: &rpo_core::mission::config::MissionConfig::default(),
            propagator: &PropagationModel::J2Stm,
            chief_config: config.chief_config,
            deputy_config: config.deputy_config,
            samples_per_leg: config.samples_per_leg,
            cola_input: &ColaValidationInput::default(),
        });
        let cola = ColaValidationInput {
            burns: vec![ColaBurn {
                leg_index: 0,
                elapsed_s: 709.0,
                dv_ric_km_s: Vector3::new(0.0, 0.001, 0.0),
            }],
            analytical_maneuvers: vec![],
            target_distance_km: None,
        };
        let cancel = AtomicBool::new(false);
        let on_progress = |progress| follow(progress, &cancel);
        validate_mission_nyx(&ValidationPipelineCtx {
            mission: &mission,
            propagator: &PropagationModel::J2Stm,
            transfer: None,
            chief_initial: &ctx.chief_state,
            deputy_initial: &ctx.deputy_state,
            config: &config,
            cola: &cola,
            almanac: &ctx.almanac,
            dynamics: &nyx_bridge::build_full_physics_dynamics(&ctx.almanac).unwrap(),
            control: Some(&RunControl { cancel: &cancel, on_progress: &on_progress }),
        })
    }

    /// Progress covers both passes, never goes back and ends at the planned
    /// total.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn validation_reports_its_flight_time() {
        // Rounding of a sum of a few hundred steps of up to 90 s.
        const FRACTION_TOL: f64 = 1e-9;
        let seen = Mutex::new(Vec::new());
        validate_followed(&|progress, _| seen.lock().unwrap().push(progress)).unwrap();

        let seen = seen.into_inner().unwrap();
        assert!(seen.windows(2).all(|w| w[1].fraction >= w[0].fraction));
        let baseline_end = seen
            .iter()
            .rfind(|p| matches!(p.stage, RunStage::BaselineLeg { number: 1, total: 1 }))
            .unwrap();
        assert!((baseline_end.fraction - 0.5).abs() < FRACTION_TOL, "{baseline_end:?}");
        let end = seen.last().unwrap();
        assert_eq!(end.stage, RunStage::Leg { number: 1, total: 1 });
        assert!((end.fraction - 1.0).abs() < FRACTION_TOL, "{end:?}");
    }

    /// A validation cancelled partway stops there instead of flying on.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn cancelled_validation_stops_partway() {
        let last = Mutex::new(0.0);
        let result = validate_followed(&|progress, cancel| {
            *last.lock().unwrap() = progress.fraction;
            if progress.fraction > 0.2 {
                cancel.store(true, Ordering::Relaxed);
            }
        });
        assert!(
            matches!(&result, Err(ValidationError::NyxBridge(e)) if matches!(**e, NyxBridgeError::Cancelled)),
            "{:?}",
            result.err()
        );
        // Chief and deputy can each finish the step they were on.
        let last = last.into_inner().unwrap();
        assert!(last < 0.3, "flew on to {last}");
    }

    /// A validation can be cancelled while an ensemble keeps the global pool
    /// busy, so it must not wait for that pool.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn validation_is_cancelled_while_the_global_pool_is_busy() {
        // Load it first: the time limit is for the validation alone.
        let _almanac = nyx_bridge::shared_almanac_for_tests();
        let result = with_busy_global_pool(|| {
            validate_followed(&|_, cancel| cancel.store(true, Ordering::Relaxed))
        })
        .expect("the validation waited for the global pool");
        assert!(
            matches!(&result, Err(ValidationError::NyxBridge(e)) if matches!(**e, NyxBridgeError::Cancelled)),
            "{:?}",
            result.err()
        );
    }
}
