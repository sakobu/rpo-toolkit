//! Mission-level validation orchestrator: assembles per-leg propagation and the
//! final [`ValidationReport`].

use std::sync::Arc;

use anise::constants::frames::EARTH_J2000 as ANISE_EARTH_J2000;
use anise::prelude::Almanac;
use nyx_space::md::prelude::SpacecraftDynamics;

use rpo_core::mission::types::{
    TransferValidation, ValidationReport, WaypointMission,
};
use rpo_core::propagation::propagator::PropagationModel;
use rpo_core::types::{SpacecraftConfig, StateVector};

use super::super::eclipse::{build_eclipse_validation, find_flown_eclipses, EclipseSample};
use super::super::errors::ValidationError;
use super::super::statistics::{compute_leg_summaries, compute_report_statistics};
use super::super::transfer::{validate_transfer, TransferFlightCtx, TransferLeg};
use super::leg::{
    build_leg_comparison_points, propagate_leg, LegPropagationCtx, PlannedLegCtx,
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

/// Flight time the validation simulates, summed over both spacecraft (s).
fn planned_flight_s(pipeline: &ValidationPipelineCtx<'_>) -> f64 {
    let legs_s: f64 = pipeline.mission.legs.iter().map(|leg| leg.tof_s).sum();
    let transfer_s = pipeline.transfer.map_or(0.0, |leg| leg.transfer.tof_s);
    2.0 * (legs_s + transfer_s)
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
/// 1. For each leg: apply the departure delta-v to the deputy and propagate both
///    through nyx, then the same from each COLA and rejoin burn on the leg.
///    Compare each sampled RIC state with the plan at the same time.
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
    let mut cola_effectiveness = Vec::new();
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

    for (leg_idx, leg) in mission.legs.iter().enumerate() {
        meter.enter(RunStage::Leg { number: leg_idx + 1, total: num_legs });
        let flown = propagate_leg(&chief_state, &deputy_state, leg, &ctx)?;
        cola_effectiveness.extend(flown.cola_effectiveness(leg, leg_idx));

        let planned =
            PlannedLegCtx { leg_index: leg_idx, propagator, start_s: cumulative_time };
        let leg_output = build_leg_comparison_points(&flown, &planned, earth_frame, almanac)?;
        eclipse_samples.extend(leg_output.eclipse_samples);
        leg_points.push(leg_output.points);
        safety_samples.push_leg(flown.snapshots(cumulative_time), &flown.reported());
        chief_path.extend(flown.chief_path(cumulative_time));

        (chief_state, deputy_state) = flown.arrive(leg)?;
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
    use rpo_core::types::SpacecraftConfig;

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

    /// Position tolerance of a drag-aware plan over one leg (km). Measured:
    /// 0.44 m, for a drag effect of 35 m.
    const DRAG_PLAN_POS_TOL_KM: f64 = 5.0e-4;

    /// How many times worse the same leg must be when drag is left out.
    const DRAG_PLAN_MIN_IMPROVEMENT: f64 = 10.0;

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
            cola: None,
        };
        let waypoints = [waypoint(0.5, 2.0, 0.5), waypoint(-0.3, -1.5, 0.2)];
        let config = MissionConfig::default();
        let input = |samples_per_leg| PlanAndValidateInput {
            waypoints: &waypoints,
            config: &config,
            propagator: &PropagationModel::J2Stm,
            chief_config: SpacecraftConfig::SERVICER_500KG,
            deputy_config: SpacecraftConfig::SERVICER_500KG,
            samples_per_leg,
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
            cola: None,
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
                cola: None,
            },
            Waypoint {
                position_ric_km: Vector3::new(1.0, -2.0, 1.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
                cola: None,
            },
            Waypoint {
                position_ric_km: Vector3::new(0.0, 1.0, 0.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
                cola: None,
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

    /// A plan that knows the differential drag is flown as planned.
    ///
    /// Chief and deputy start together, with a five times larger area to mass
    /// ratio on the deputy, and fly one leg to 5 km along track. The same leg
    /// planned without drag shows that drag is what the plan gets right.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn drag_aware_plan_is_flown_as_planned() {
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
        let drag = nyx_bridge::extract_drag_rates(
            &ctx.chief_state,
            &chief_config,
            &deputy_config,
            &ctx.almanac,
            &AtomicBool::new(false),
        )
        .expect("drag extraction should succeed");

        let waypoints = [Waypoint {
            position_ric_km: Vector3::new(0.0, 5.0, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(0.8 * ctx.chief_elements.period().unwrap()),
            cola: None,
        }];
        let max_error_km = |propagator: &PropagationModel| {
            plan_and_validate(
                &ctx,
                &PlanAndValidateInput {
                    waypoints: &waypoints,
                    config: &MissionConfig::default(),
                    propagator,
                    chief_config,
                    deputy_config,
                    samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
                },
            )
            .max_position_error_km
        };

        let with_drag_km = max_error_km(&PropagationModel::J2DragStm { drag });
        let without_drag_km = max_error_km(&PropagationModel::J2Stm);
        eprintln!("max error: {with_drag_km} km with drag, {without_drag_km} km without");
        assert!(with_drag_km < DRAG_PLAN_POS_TOL_KM, "{with_drag_km} km");
        assert!(
            without_drag_km > DRAG_PLAN_MIN_IMPROVEMENT * with_drag_km,
            "{without_drag_km} km without drag, {with_drag_km} km with drag"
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
                cola: None,
            },
            Waypoint {
                position_ric_km: Vector3::new(0.5, 5.0, 0.5),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
                cola: None,
            },
            Waypoint {
                position_ric_km: Vector3::new(0.0, 2.0, 0.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
                cola: None,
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
            },
        );

        // Analytical safety must be present (we enabled it via SafetyConfig).
        let analytical = report
            .analytical_safety
            .as_ref()
            .expect("analytical safety should be present (SafetyConfig enabled)");
        assert_safety_agreement(analytical, &report.numerical_safety);
    }

    /// A planned COLA keeps its distance in full physics, as the plan says, and
    /// the same leg without it does not. The waypoint is still reached.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn planned_cola_is_flown_as_planned() {
        use rpo_core::mission::ColaConfig;
        use test_scenario::{
            iss_formation_roe, plan_and_validate, DEFAULT_VALIDATION_SAMPLES_PER_LEG,
            PlanAndValidateInput, ValidationContext,
        };

        /// J2 plan against full physics over one leg at a few hundred meters (km).
        /// Drag on equal spacecraft cancels, so what is left is well below this.
        const FLOWN_TOL_KM: f64 = 0.005;

        // Crosses the chief's radius twice and passes it at about 100 m.
        let ctx = ValidationContext::iss_with_formation(&iss_formation_roe(0.0, 0.1, 0.1, 0.0));
        let period = ctx.chief_elements.period().unwrap();
        let cola = ColaConfig { target_distance_km: 0.2, max_dv_km_s: 0.01 };
        let fly = |cola: Option<ColaConfig>| {
            plan_and_validate(
                &ctx,
                &PlanAndValidateInput {
                    waypoints: &[Waypoint {
                        position_ric_km: Vector3::new(0.0, 0.3, 0.0),
                        velocity_ric_km_s: Some(Vector3::zeros()),
                        tof_s: Some(1.3 * period),
                        cola,
                    }],
                    config: &MissionConfig::default(),
                    propagator: &PropagationModel::J2Stm,
                    chief_config: SpacecraftConfig::SERVICER_500KG,
                    deputy_config: SpacecraftConfig::SERVICER_500KG,
                    samples_per_leg: DEFAULT_VALIDATION_SAMPLES_PER_LEG,
                },
            )
        };

        let plain = fly(None);
        assert!(plain.cola_effectiveness.is_empty());
        let with_cola = fly(Some(cola));
        let [flown] = with_cola.cola_effectiveness[..] else {
            panic!("one COLA: {:?}", with_cola.cola_effectiveness)
        };
        println!("{flown:?}, max error {} km", with_cola.max_position_error_km);
        assert!((flown.flown_poca_km - flown.planned_poca_km).abs() < FLOWN_TOL_KM, "{flown:?}");
        assert!(flown.shortfall_km() < FLOWN_TOL_KM, "{flown:?}");
        assert!(with_cola.max_position_error_km < FLOWN_TOL_KM);
        assert!(plain.numerical_safety.operational.min_distance_3d_km < cola.target_distance_km);

        // Two more points at each of the two burns, just before and after it.
        let (points, plain_points) = (&with_cola.leg_points[0], &plain.leg_points[0]);
        assert_eq!(points.len(), plain_points.len() + 4);
        let burns: Vec<_> = points
            .windows(2)
            .filter(|w| (w[1].elapsed_s - w[0].elapsed_s).abs() < 1.0e-9)
            .collect();
        assert_eq!(burns.len(), 2);
        for burn in burns {
            let moved = burn[1].numerical_ric.position_ric_km - burn[0].numerical_ric.position_ric_km;
            let turned =
                burn[1].numerical_ric.velocity_ric_km_s - burn[0].numerical_ric.velocity_ric_km_s;
            assert!(moved.norm() < SAMPLING_INDEPENDENCE_TOL_KM && turned.norm() > 1.0e-6);
        }
    }

    /// Validate a one-leg mission and pass every progress report and the cancel flag to `follow`.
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
                cola: None,
            }],
            config: &rpo_core::mission::config::MissionConfig::default(),
            propagator: &PropagationModel::J2Stm,
            chief_config: config.chief_config,
            deputy_config: config.deputy_config,
            samples_per_leg: config.samples_per_leg,
        });
        let cancel = AtomicBool::new(false);
        let on_progress = |progress| follow(progress, &cancel);
        validate_mission_nyx(&ValidationPipelineCtx {
            mission: &mission,
            propagator: &PropagationModel::J2Stm,
            transfer: None,
            chief_initial: &ctx.chief_state,
            deputy_initial: &ctx.deputy_state,
            config: &config,
            almanac: &ctx.almanac,
            dynamics: &nyx_bridge::build_full_physics_dynamics(&ctx.almanac).unwrap(),
            control: Some(&RunControl { cancel: &cancel, on_progress: &on_progress }),
        })
    }

    /// Progress never goes back and ends at the planned total.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn validation_reports_its_flight_time() {
        // Rounding of a sum of a few hundred steps of up to 90 s.
        const FRACTION_TOL: f64 = 1e-9;
        let seen = Mutex::new(Vec::new());
        validate_followed(&|progress, _| seen.lock().unwrap().push(progress)).unwrap();

        let seen = seen.into_inner().unwrap();
        assert!(seen.windows(2).all(|w| w[1].fraction >= w[0].fraction));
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
