//! The demo missions of the web app keep showing what they claim.
//!
//! The app (`rpo-app/src/features/setup/demoMissions.ts`) opens the same files
//! and states these results on screen. When a test here fails after an engine
//! change, either the engine or the text on screen is wrong.

use std::sync::atomic::AtomicBool;

use rpo_core::constants::{J2, R_EARTH};
use rpo_core::elements::{compute_roe, state_to_mean};
use rpo_core::mission::config::SafetyConfig;
use rpo_core::mission::formation::waypoint::design_passively_safe_arrival;
use rpo_core::mission::formation::{EiAlignment, SafetyRequirements, DEFAULT_COAST_S};
use rpo_core::mission::monte_carlo::{MonteCarloConfig, MonteCarloMode, MonteCarloReport};
use rpo_core::mission::safety::compute_ei_separation;
use rpo_core::mission::types::{ValidationReport, WaypointMission};
use rpo_core::pipeline::{
    compute_mission_covariance, compute_safety_analysis, compute_transfer, plan_waypoints_from_transfer, PipelineInput,
    SafetyAnalysis, TransferComputationInput, TransferResult,
};
use rpo_core::propagation::PropagationModel;
use rpo_core::test_helpers::damico_table21_chief;
use rpo_core::types::{MeanElements, QuasiNonsingularROE, SpacecraftConfig};
use rpo_nyx::monte_carlo::{run_monte_carlo, MonteCarloInput};
use rpo_nyx::nyx_bridge::{
    build_full_physics_dynamics, extract_drag_rates, shared_almanac_for_tests,
};
use rpo_nyx::validation::{
    validate_mission_nyx, TransferLeg, ValidationConfig, ValidationPipelineCtx,
};

const RENDEZVOUS: &str = include_str!("../../rpo-app/public/missions/rendezvous.json");
const KEEP_OUT: &str = include_str!("../../rpo-app/public/missions/keep-out.json");
const DRAG: &str = include_str!("../../rpo-app/public/missions/drag.json");
const RECONFIGURATION: &str = include_str!("../../rpo-app/public/missions/reconfiguration.json");

/// Samples per leg the app validates with.
const SAMPLES_PER_LEG: u32 = 50;

/// Below this many sigma between the chief and the deputy the app warns.
const MIN_SIGMA_DISTANCE: f64 = 3.0;

/// The app shows less than this as "< 0.01%".
const MAX_KEEP_OUT_PROBABILITY: f64 = 1.0e-4;

struct Planned {
    input: PipelineInput,
    transfer: TransferResult,
    propagator: PropagationModel,
    mission: WaypointMission,
    safety: SafetyAnalysis,
}

fn read(json: &str) -> PipelineInput {
    serde_json::from_str(json).expect("mission file")
}

fn spacecraft(input: &PipelineInput) -> (SpacecraftConfig, SpacecraftConfig) {
    let resolve = |choice: Option<rpo_core::pipeline::SpacecraftChoice>| {
        choice.expect("spacecraft").resolve()
    };
    (resolve(input.chief_config), resolve(input.deputy_config))
}

fn limits(input: &PipelineInput) -> SafetyConfig {
    input.base.config.safety.expect("safety limits")
}

fn plan(json: &str) -> Planned {
    plan_input(read(json))
}

fn plan_input(input: PipelineInput) -> Planned {
    let transfer = compute_transfer(&TransferComputationInput::from(&input)).expect("transfer");
    plan_with(input, transfer, PropagationModel::J2Stm)
}

/// The same mission planned with the drag the app's server estimates.
fn plan_with_drag(json: &str) -> Planned {
    let input = read(json);
    let transfer = compute_transfer(&TransferComputationInput::from(&input)).expect("transfer");
    let (chief, deputy) = spacecraft(&input);
    let drag = extract_drag_rates(
        &transfer.perch_chief,
        &chief,
        &deputy,
        &shared_almanac_for_tests(),
        &AtomicBool::new(false),
    )
    .expect("drag rates");
    plan_with(input, transfer, PropagationModel::J2DragStm { drag })
}

fn plan_with(input: PipelineInput, transfer: TransferResult, propagator: PropagationModel) -> Planned {
    let mission =
        plan_waypoints_from_transfer(&transfer, &input.base, &propagator).expect("plan");
    let safety = compute_safety_analysis(
        &mission,
        &input.base.config,
        input.base.cola.as_ref(),
        &propagator,
    );
    assert!(safety.failures.is_empty(), "{:?}", safety.failures);
    Planned { input, transfer, propagator, mission, safety }
}

fn closest_km(mission: &WaypointMission) -> f64 {
    mission.safety.as_ref().expect("safety").operational.min_distance_3d_km
}

/// Smallest distance perpendicular to the flight direction over one revolution
/// (km): the minimum of D'Amico Eq. 2.21 over the argument of latitude, sampled
/// here to check the closed form of the engine.
fn min_cross_flight_distance_km(roe: &QuasiNonsingularROE, a_km: f64) -> f64 {
    // A tenth of a degree, which is under 1 m on a 500 m relative orbit.
    const STEPS: u32 = 3600;
    (0..STEPS)
        .map(|k| {
            let (sin, cos) = (std::f64::consts::TAU * f64::from(k) / f64::from(STEPS)).sin_cos();
            let radial = roe.da - roe.dex * cos - roe.dey * sin;
            let cross_track = roe.dix * sin - roe.diy * cos;
            a_km * radial.hypot(cross_track)
        })
        .fold(f64::INFINITY, f64::min)
}

/// Every arrival keeps the passive separation for a day without burns, so that
/// formation design has nothing to change.
fn assert_arrivals_hold(Planned { input, propagator, mission, .. }: &Planned) {
    let requirements = SafetyRequirements {
        min_separation_km: limits(input).min_ei_separation_km,
        coast_s: DEFAULT_COAST_S,
        alignment: EiAlignment::Parallel,
    };
    for (i, leg) in mission.legs.iter().enumerate() {
        let arrival = design_passively_safe_arrival(
            &leg.to_position_ric_km,
            Some(&leg.target_velocity_ric_km_s),
            &leg.arrival_chief_mean,
            &requirements,
            propagator,
        )
        .expect("safe arrival");
        assert!(arrival.perturbation_norm < f64::EPSILON, "arrival {} is changed", i + 1);
    }
}

/// Assert everything the app needs to show a plan without any warning.
fn assert_no_warnings(planned: &Planned) {
    let Planned { input, transfer, propagator, mission, safety, .. } = planned;
    let limits = limits(input);

    assert!(closest_km(mission) > limits.min_distance_3d_km);

    let passive = mission.safety.as_ref().expect("safety").passive;
    assert!(
        passive.min_ei_separation_km > limits.min_ei_separation_km,
        "e/i separation {} km",
        passive.min_ei_separation_km
    );

    // The engine finds the same on every leg, also while it drifts. Measured
    // 134 m (rendezvous, leg 2) and 196 m (reconfiguration, leg 2).
    for (i, leg) in mission.legs.iter().enumerate() {
        let (roe, chief) = (&leg.post_departure_roe, &leg.arrival_chief_mean);
        let sampled_km = min_cross_flight_distance_km(roe, chief.a_km);
        let engine_km = compute_ei_separation(roe, chief).min_separation_km;
        assert!((engine_km - sampled_km).abs() < 1e-3, "leg {}: {engine_km} {sampled_km}", i + 1);
        assert!(engine_km > limits.min_ei_separation_km, "leg {}: {engine_km} km", i + 1);
    }
    assert_arrivals_hold(planned);

    for (i, missed) in safety.free_drift.as_ref().expect("missed burns").iter().enumerate() {
        let closest_km = missed.safety.operational.min_distance_3d_km;
        assert!(closest_km > limits.min_distance_3d_km, "missed burn {}: {closest_km} km", i + 1);
    }

    let covariance = compute_mission_covariance(
        mission,
        &transfer.plan.chief_at_arrival,
        input.base.navigation_accuracy.as_ref().expect("navigation accuracy"),
        input.base.maneuver_uncertainty.as_ref(),
        propagator,
        Some(&limits),
    )
    .expect("covariance");
    assert!(
        covariance.min_mahalanobis_distance > MIN_SIGMA_DISTANCE,
        "{} sigma",
        covariance.min_mahalanobis_distance
    );
    let inside = covariance.max_keep_out_probability.expect("keep-out probability");
    assert!(inside < MAX_KEEP_OUT_PROBABILITY, "{inside}");
}

fn fly_plan(planned: &Planned) -> ValidationReport {
    let Planned { input, transfer, propagator, mission, .. } = planned;
    let almanac = shared_almanac_for_tests();
    let (chief_config, deputy_config) = spacecraft(input);
    let leg = transfer.plan.transfer.clone().map(|transfer| TransferLeg {
        chief_departure: input.base.chief,
        transfer,
    });
    validate_mission_nyx(&ValidationPipelineCtx {
        mission,
        propagator,
        transfer: leg.as_ref(),
        chief_initial: &transfer.perch_chief,
        deputy_initial: &transfer.perch_deputy,
        config: &ValidationConfig { samples_per_leg: SAMPLES_PER_LEG, chief_config, deputy_config },
        almanac: &almanac,
        dynamics: &build_full_physics_dynamics(&almanac).expect("dynamics"),
        control: None,
    })
    .expect("validation")
}

fn flown_closest_km(report: &ValidationReport) -> f64 {
    report.numerical_safety.operational.min_distance_3d_km
}

// ---- Rendezvous ----

#[test]
fn rendezvous_plan_passes_every_check() {
    let planned = plan(RENDEZVOUS);
    let transfer = planned.transfer.plan.transfer.as_ref().expect("far-field start");
    assert!(!transfer.feasibility.is_sub_surface());
    // The app says 71 m/s.
    let dv_m_s = planned.transfer.lambert_dv_km_s * 1e3;
    assert!((70.5..71.5).contains(&dv_m_s), "{dv_m_s} m/s");

    assert_no_warnings(&planned);

    // Centered relative orbit (D'Amico Eq. 2.32): the mean offset is gone.
    let end = planned.mission.legs.last().expect("legs");
    let offset_km = end.post_arrival_roe.dlambda * end.arrival_chief_mean.a_km;
    assert!(offset_km.abs() < 0.002, "{offset_km} km");
}

#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn rendezvous_stays_clear_in_full_physics() {
    let planned = plan(RENDEZVOUS);
    let report = fly_plan(&planned);
    // Measured 18 m, most of it the 2 percent difference in ballistic coefficient.
    // It must stay below what the plan has to spare, or the app warns.
    let margin_km = closest_km(&planned.mission) - limits(&planned.input).min_distance_3d_km;
    assert!(report.max_position_error_km < 0.03, "{} km", report.max_position_error_km);
    assert!(report.max_position_error_km < margin_km);
    assert!(flown_closest_km(&report) > limits(&planned.input).min_distance_3d_km);
}

/// Measured with more runs than here: one of the app's 100 (same seed) enters the
/// 100 m keep-out sphere, and 3 of 500 with other seeds do. The median miss stays
/// at 34 to 157 m instead of growing with every waypoint. These few runs notice a
/// broken mission in a tenth of the time.
#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn rendezvous_stays_clear_in_monte_carlo() {
    assert_few_runs_stay_clear(&plan(RENDEZVOUS));
}

fn assert_few_runs_stay_clear(planned: &Planned) {
    let report = fly_few_runs(planned);
    assert!(report.statistics.keepout_violation_rate <= 0.0);
}

/// Flies ten runs with the uncertainties of the mission file, closed loop.
fn fly_few_runs(planned: &Planned) -> MonteCarloReport {
    let Planned { input, transfer, propagator, mission, .. } = planned;
    let (chief_config, deputy_config) = spacecraft(input);
    let config = MonteCarloConfig {
        num_samples: 10,
        dispersions: rpo_core::mission::monte_carlo::DispersionConfig::default(),
        mode: MonteCarloMode::ClosedLoop,
        seed: Some(42),
        trajectory_steps: SAMPLES_PER_LEG,
    }
    .with_resolved_dispersions(
        input.base.navigation_accuracy.as_ref(),
        input.base.maneuver_uncertainty.as_ref(),
    );
    let report = run_monte_carlo(&MonteCarloInput {
        nominal_mission: mission,
        initial_chief: &transfer.perch_chief,
        initial_deputy: &transfer.perch_deputy,
        config: &config,
        mission_config: &input.base.config,
        chief_config: &chief_config,
        deputy_config: &deputy_config,
        propagator,
        almanac: &shared_almanac_for_tests(),
        covariance_report: None,
        control: None,
    })
    .expect("Monte Carlo");
    assert_eq!(report.num_failures, 0);
    report
}

/// Drag of the real spacecraft takes less than 1 m from the separation of the
/// relative orbits that the passively safe missions fly.
#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn passively_safe_missions_hold_with_drag() {
    for mission in [RENDEZVOUS, RECONFIGURATION] {
        assert_arrivals_hold(&plan_with_drag(mission));
    }
}

// ---- Keep-out violation ----

/// The same mission with the suggested COLA on its second leg.
fn keep_out_with_cola() -> Planned {
    let mut input = read(KEEP_OUT);
    input.base.waypoints[1].cola = input.base.cola;
    plan_input(input)
}

#[test]
fn keep_out_is_entered_between_waypoints_and_a_cola_clears_it() {
    let planned = plan(KEEP_OUT);
    let keep_out_km = limits(&planned.input).min_distance_3d_km;
    for leg in &planned.mission.legs {
        assert!(leg.from_position_ric_km.norm() > keep_out_km);
        assert!(leg.to_position_ric_km.norm() > keep_out_km);
    }
    // Measured 149 m against the 200 m limit.
    assert!(closest_km(&planned.mission) < 0.75 * keep_out_km);

    let assessment = planned.safety.cola.as_ref().expect("COLA assessment");
    assert!(assessment.skipped.is_empty());
    let [suggestion] = assessment.suggestions[..] else { panic!("{assessment:?}") };
    assert_eq!(suggestion.leg_index, 1);

    let accepted = keep_out_with_cola();
    // The target is 250 m, 50 m outside the keep-out.
    let target_km = accepted.input.base.cola.expect("COLA target").target_distance_km;
    assert!(closest_km(&accepted.mission) >= target_km - 1.0e-6);
    let left = accepted.safety.cola.as_ref().expect("COLA assessment");
    assert!(left.suggestions.is_empty() && left.skipped.is_empty());

    // The other legs stay as they are, and the COLA takes 0.43 m/s (measured).
    let cola = accepted.mission.legs[1].cola.expect("COLA on the second leg");
    assert!((cola.extra_dv_km_s - 4.3e-4).abs() < 5.0e-6, "{} km/s", cola.extra_dv_km_s);
    let added_km_s = accepted.mission.total_dv_km_s - planned.mission.total_dv_km_s;
    println!("{} km/s, {} added", accepted.mission.total_dv_km_s, added_km_s);
    assert!((added_km_s - cola.extra_dv_km_s).abs() < 1.0e-8, "{added_km_s} km/s added");
    for i in [0, 2] {
        let (a, b) = (&planned.mission.legs[i], &accepted.mission.legs[i]);
        assert!((a.total_dv_km_s - b.total_dv_km_s).abs() < 1.0e-8);
    }
}

#[test]
fn a_longer_crossing_clears_the_keep_out_without_a_cola() {
    let mut input = read(KEEP_OUT);
    // The 120 minutes the app's text suggests for the second leg.
    input.base.waypoints[1].tof_s = Some(7200.0);
    let planned = plan_input(input);
    // Measured 273 m.
    assert!(closest_km(&planned.mission) > limits(&planned.input).min_distance_3d_km);
    let assessment = planned.safety.cola.as_ref().expect("COLA assessment");
    assert!(assessment.suggestions.is_empty() && assessment.skipped.is_empty());
}

#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn cola_clears_the_keep_out_in_full_physics() {
    let keep_out_km = limits(&read(KEEP_OUT)).min_distance_3d_km;
    let without = flown_closest_km(&fly_plan(&plan(KEEP_OUT)));
    assert!(without < 0.75 * keep_out_km, "{without} km without the COLA");

    let accepted = keep_out_with_cola();
    let report = fly_plan(&accepted);
    let [flown] = report.cola_effectiveness[..] else { panic!("one COLA") };
    println!("{flown:?}, off by {} km", report.max_position_error_km);
    assert!(flown_closest_km(&report) > keep_out_km);
    assert!(flown.shortfall_km() < 0.005, "{flown:?}");
    // The waypoint after the COLA is reached as planned.
    assert!(report.max_position_error_km < 0.03, "{} km", report.max_position_error_km);
}

/// Every run of the plan without a COLA enters the keep-out sphere on leg 2, and no
/// run does so there with it. Measured over the app's 100 runs, same seed: 100 and 0,
/// closest 106 m and 233 m. Legs 1 and 3 fly no COLA. Their margin is smaller than
/// the dispersions, so a few runs in a hundred enter it there with either plan.
#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn cola_keeps_its_leg_clear_in_monte_carlo() {
    const COLA_LEG: usize = 1;
    let planned = plan(KEEP_OUT);
    let keep_out_km = limits(&planned.input).min_distance_3d_km;
    let runs_inside = |planned: &Planned| {
        fly_few_runs(planned)
            .samples
            .iter()
            .filter_map(|sample| sample.safety.map(|safety| safety.operational))
            .filter(|flown| flown.min_3d_leg_index == COLA_LEG)
            .filter(|flown| flown.min_distance_3d_km < keep_out_km)
            .count()
    };
    assert_eq!(runs_inside(&planned), 10);
    assert_eq!(runs_inside(&keep_out_with_cola()), 0);
}

// ---- Differential drag ----

#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn drag_mission_needs_the_drag_model() {
    let j2 = plan(DRAG);
    let keep_out_km = limits(&j2.input).min_distance_3d_km;
    assert!(closest_km(&j2.mission) > keep_out_km, "the J2 plan itself must look fine");
    let flown = fly_plan(&j2);
    // Measured 1.05 km off, 23 m from the chief.
    assert!(flown.max_position_error_km > 0.9, "{} km", flown.max_position_error_km);
    assert!(flown_closest_km(&flown) < keep_out_km, "{} km", flown_closest_km(&flown));

    let drag = plan_with_drag(DRAG);
    let flown = fly_plan(&drag);
    // Measured 0.9 m. The app says within 5 m.
    assert!(flown.max_position_error_km < 0.005, "{} km", flown.max_position_error_km);
    assert!(flown_closest_km(&flown) > keep_out_km);
}

// ---- D'Amico Table 2.4 ----

/// D'Amico Table 2.4: `[aδa, aδλ, aδex, aδey, aδix, aδiy]` of each formation (m).
const TABLE_2_4_M: [[f64; 6]; 3] = [
    [0.0, 0.0, 86.8241, 492.4039, 192.8363, 229.8133],
    [0.0, 100.0, 0.0, 400.0, 0.0, 200.0],
    [0.0, 200.0, -52.0944, 295.4423, 0.0, 600.0],
];

/// How closely the file reproduces an element of Table 2.4 (m). Its waypoints
/// are rounded to 0.1 m and 0.1 mm/s, and 0.1 mm/s over the mean motion of
/// this orbit is 0.1 m, twice that in δa and δe.
const TABLE_TOL_M: f64 = 0.3;

fn roe_m(roe: &QuasiNonsingularROE, chief: &MeanElements) -> [f64; 6] {
    [roe.da, roe.dlambda, roe.dex, roe.dey, roe.dix, roe.diy].map(|x| x * chief.a_km * 1e3)
}

fn assert_formation(name: &str, actual_m: [f64; 6], expected_m: [f64; 6]) {
    for (k, (actual, expected)) in actual_m.iter().zip(expected_m).enumerate() {
        assert!((actual - expected).abs() < TABLE_TOL_M, "{name}, element {k}: {actual} m");
    }
}

#[test]
fn reconfiguration_flies_the_formations_of_damico_table_2_4() {
    let planned = plan(RECONFIGURATION);

    // Chief orbit: Table 2.1, read as mean elements.
    let chief = state_to_mean(&planned.input.base.chief).expect("chief");
    let paper = damico_table21_chief();
    assert!((chief.a_km - paper.a_km).abs() < 1e-5);
    assert!((chief.i_rad - paper.i_rad).abs() < 1e-8);
    assert!((chief.raan_rad - paper.raan_rad).abs() < 1e-8);
    assert!((chief.e * chief.aop_rad.cos() - paper.e).abs() < 1e-8);
    assert!((chief.e * chief.aop_rad.sin()).abs() < 1e-8);

    let deputy = state_to_mean(&planned.input.base.deputy).expect("deputy");
    let start = compute_roe(&chief, &deputy).expect("start");
    assert_formation("start", roe_m(&start, &chief), TABLE_2_4_M[0]);
    let legs = &planned.mission.legs;
    for (leg, formation) in [(1, TABLE_2_4_M[1]), (3, TABLE_2_4_M[2])] {
        let actual = roe_m(&legs[leg].post_arrival_roe, &legs[leg].arrival_chief_mean);
        assert_formation(&format!("leg {}", leg + 1), actual, formation);
    }

    // The other legs coast, so they only correct the rounding of the file.
    for coast in [0, 2, 4] {
        assert!(legs[coast].total_dv_km_s < 1e-6, "leg {}", coast + 1);
    }
    assert_no_warnings(&planned);
}

/// The coast in configuration 1 drifts as the thesis says: Eqs. 2.72 and 2.74
/// give control windows of 0.7826 m and 0.9306 m per revolution, each half of
/// the drift in that time.
#[test]
fn reconfiguration_coast_drifts_as_damico_predicts() {
    let planned = plan(RECONFIGURATION);
    let coast = &planned.mission.legs[0];
    let chief = coast.departure_chief_mean;
    let revolutions = coast.tof_s / chief.period().expect("period");
    let before = roe_m(&coast.post_departure_roe, &chief);
    let after = roe_m(&coast.pre_arrival_roe, &coast.arrival_chief_mean);

    let di_m = after[5] - before[5];
    let de_m = (after[2] - before[2]).hypot(after[3] - before[3]);
    // The thesis drops terms of order e and rounds to four digits.
    const DRIFT_TOL_M: f64 = 0.02;
    assert!((di_m / revolutions - 2.0 * 0.7826).abs() < DRIFT_TOL_M, "{di_m} m");
    assert!((de_m / revolutions - 2.0 * 0.9306).abs() < DRIFT_TOL_M, "{de_m} m");

    // Eq. 2.30 turns the relative eccentricity vector clockwise on this orbit.
    let gamma = 0.5 * J2 * (R_EARTH / chief.a_km).powi(2) / (1.0 - chief.e * chief.e).powi(2);
    let turn = 1.5 * gamma * (5.0 * chief.i_rad.cos().powi(2) - 1.0) * std::f64::consts::TAU;
    let phase = |m: [f64; 6]| m[3].atan2(m[2]);
    assert!(turn < 0.0);
    assert!(((phase(after) - phase(before)) / revolutions - turn).abs() < 1e-4);
}

/// Minimum separation perpendicular to the flight direction of each formation,
/// from D'Amico Eq. 2.22 written in magnitudes and the enclosed angle.
#[test]
fn reconfiguration_formations_keep_their_passive_separation() {
    let chief = damico_table21_chief();
    for ([_, _, ex, ey, ix, iy], angle_deg) in TABLE_2_4_M.into_iter().zip([30.0_f64, 0.0, 10.0]) {
        let (e, i) = (ex.hypot(ey), ix.hypot(iy));
        let cos = angle_deg.to_radians().cos();
        let (sum, difference) = (
            (e * e + i * i + 2.0 * e * i * cos).sqrt(),
            (e * e + i * i - 2.0 * e * i * cos).sqrt(),
        );
        let expected_m = 2.0_f64.sqrt() * e * i * cos / (e * e + i * i + sum * difference).sqrt();
        let scale = chief.a_km * 1e3;
        let roe = QuasiNonsingularROE {
            dex: ex / scale,
            dey: ey / scale,
            dix: ix / scale,
            diy: iy / scale,
            ..QuasiNonsingularROE::default()
        };
        let actual_m = compute_ei_separation(&roe, &chief).min_separation_km * 1e3;
        assert!((actual_m - expected_m).abs() < 0.01, "{angle_deg} deg: {actual_m} {expected_m}");
        assert!(actual_m > 150.0, "TanDEM-X threshold of Sec. 2.2: {actual_m} m");
    }
}

/// D'Amico Table 3.5: mass (kg), drag area (m^2), drag coefficient, SRP area
/// (m^2) and SRP coefficient.
#[test]
fn reconfiguration_flies_the_prisma_spacecraft() {
    let (target, main) = spacecraft(&read(RECONFIGURATION));
    let values = |s: SpacecraftConfig| {
        [s.dry_mass_kg, s.drag_area_m2, s.coeff_drag, s.srp_area_m2, s.coeff_reflectivity]
    };
    for (actual, paper) in [
        (values(main), [154.4, 1.3, 2.5, 2.5, 1.32]),
        (values(target), [42.5, 0.38, 2.25, 0.55, 1.2]),
    ] {
        for (a, p) in actual.into_iter().zip(paper) {
            assert!((a - p).abs() < 1e-12, "{a} {p}");
        }
    }
}

#[test]
#[ignore = "requires MetaAlmanac (network on first run)"]
fn reconfiguration_matches_full_physics() {
    let planned = plan(RECONFIGURATION);
    let report = fly_plan(&planned);
    // Measured 1.9 m over 8.8 hours.
    assert!(report.max_position_error_km < 0.004, "{} km", report.max_position_error_km);
    assert!(flown_closest_km(&report) > limits(&planned.input).min_distance_3d_km);
}
