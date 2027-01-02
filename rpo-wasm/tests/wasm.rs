//! Smoke tests for rpo-wasm WASM exports.
//!
//! Tests are split into two groups:
//! - **Native tests** (`#[test]`): error mapping and serde roundtrips that don't
//!   touch `JsValue`. Run via `cargo test -p rpo-wasm`.
//! - **WASM tests** (`#[wasm_bindgen_test]`): end-to-end boundary tests that
//!   exercise `serde_wasm_bindgen` serialization. Run via `wasm-pack test --node`.
//!
//! Algorithm-level tests live in rpo-core; these focus on the WASM boundary.

use hifitime::Epoch;
use nalgebra::Vector3;
use rpo_core::constants::MU_EARTH;
use rpo_core::elements::mean_to_state;
use rpo_core::mission::config::MissionConfig;
use rpo_core::mission::formation::EiAlignment;
use rpo_core::mission::types::{MissionPhase, MissionPlan, PerchGeometry, Waypoint, WaypointMission};
use rpo_core::pipeline::types::{MissionInput, PropagatorChoice, TransferResult, WaypointInput};
use rpo_core::propagation::PropagationModel;
use rpo_core::test_helpers::{as_osculating, circular_equatorial_elements, iss_like_elements, test_epoch};
use rpo_core::types::{KeplerianElements, DepartureState, MeanElements, QuasiNonsingularROE, StateVector};

// ---------------------------------------------------------------------------
// Test constants — named per Codebase Tolerance Policy
// ---------------------------------------------------------------------------

/// SMA offset to place the deputy in the proximity regime.
const TEST_SMA_OFFSET_KM: f64 = 1.0;

/// SMA offset for synthetic Lambert transfer in eclipse test.
const TEST_LAMBERT_SMA_OFFSET_KM: f64 = 10.0;

/// Proximity-regime separation (matches classification output for 1 km SMA offset).
const TEST_PROXIMITY_SEPARATION_KM: f64 = 1.0;

/// Proximity-regime `delta_r/r` (matches classification output for 1 km SMA offset).
const TEST_PROXIMITY_DELTA_R_OVER_R: f64 = 0.0001;

/// Safety config: minimum e/i vector separation.
const TEST_MIN_EI_SEPARATION_KM: f64 = 0.2;

/// Safety config: minimum 3D distance.
const TEST_MIN_DISTANCE_3D_KM: f64 = 0.1;

/// Formation safety: minimum separation threshold.
const TEST_MIN_SEPARATION_KM: f64 = 0.15;

/// COLA config: target avoidance distance.
const TEST_COLA_TARGET_DIST_KM: f64 = 0.2;

/// COLA config: maximum delta-v budget.
const TEST_COLA_MAX_DV_KM_S: f64 = 0.01;

/// COLA config: maximum delta-v for avoidance-nominal test (larger budget).
const TEST_COLA_MAX_DV_LARGE_KM_S: f64 = 1.0;

/// Multiplier on POCA distance to set COLA target above actual, ensuring solver has work.
const COLA_TARGET_MARGIN_FACTOR: f64 = 2.0;

/// Elapsed time known to exceed any test mission duration.
const BEYOND_ANY_MISSION_DURATION_S: f64 = 1e9;

/// Number of resampling steps for trajectory tests.
const TEST_RESAMPLE_STEPS: usize = 50;

/// Number of arc densification steps for eclipse tests.
const TEST_ARC_STEPS: u32 = 20;

/// V-bar perch along-track distance for test scenarios.
const TEST_PERCH_ALONG_TRACK_KM: f64 = 5.0;

/// Lambert time-of-flight for test scenarios.
const TEST_LAMBERT_TOF_S: f64 = 3600.0;

/// Tolerance: DCM rows are orthonormal within f64 round-off for two
/// cross products + three norms. 1e-14 is conservative.
const DCM_ROW_ORTHONORMALITY_TOL: f64 = 1e-14;

/// Tolerance: rotating an ECI vector through the exposed DCM agrees with
/// the rpo-core function applied to the same matrix. Both paths do the
/// exact same arithmetic; agreement should be exact to 1 ULP.
const DCM_ROUNDTRIP_TOL: f64 = 1e-15;

// ---------------------------------------------------------------------------
// Shared test fixtures
// ---------------------------------------------------------------------------

/// Small nonzero ROE for structural/boundary tests (not paper-traced).
/// Same values used across native and WASM-target test suites.
fn test_roe() -> QuasiNonsingularROE {
    QuasiNonsingularROE {
        da: 0.0,
        dlambda: 0.001,
        dex: 0.0001,
        dey: -0.0001,
        dix: 0.0001,
        diy: -0.0001,
    }
}

/// ISS-like proximity pair: deputy [`TEST_SMA_OFFSET_KM`] higher than chief.
fn proximity_pair() -> (MeanElements, MeanElements, StateVector, StateVector, Epoch) {
    let epoch = test_epoch();
    let chief_ke = iss_like_elements();
    let mut deputy_ke = chief_ke;
    deputy_ke.a_km += TEST_SMA_OFFSET_KM;
    let chief = mean_to_state(&chief_ke, epoch).expect("chief state");
    let deputy = mean_to_state(&deputy_ke, epoch).expect("deputy state");
    (chief_ke, deputy_ke, chief, deputy, epoch)
}

/// Single in-track waypoint at \[0, 0.5, 0\] km — shared between native and WASM tests.
fn test_waypoint_input() -> WaypointInput {
    WaypointInput {
        position_ric_km: [0.0, 0.5, 0.0],
        velocity_ric_km_s: None,
        tof_s: None,
        label: None,
        cola: None,
    }
}

/// `DepartureState` built from `iss_like_elements()` + `test_epoch()` + `test_roe()`.
fn test_departure() -> DepartureState {
    DepartureState {
        roe: test_roe(),
        chief: iss_like_elements(),
        epoch: test_epoch(),
    }
}

/// Plan a single-waypoint mission at \[0, 0.5, 0\] km in-track.
/// Calls rpo-core directly (not the WASM wrapper).
fn test_mission() -> WaypointMission {
    let departure = test_departure();
    let waypoints = vec![Waypoint {
        position_ric_km: Vector3::new(0.0, 0.5, 0.0),
        velocity_ric_km_s: None,
        tof_s: None,
        cola: None,
    }];
    rpo_core::mission::waypoints::plan_waypoint_mission(
        &departure,
        &waypoints,
        &MissionConfig::default(),
        &PropagationModel::J2Stm,
    )
    .expect("test fixture: plan_waypoint_mission must succeed")
}

/// Proximity `TransferResult` — no Lambert, ISS-like orbit, same ROE as `test_departure`.
fn test_transfer_result() -> TransferResult {
    let (chief_ke, deputy_ke, chief, deputy, epoch) = proximity_pair();
    let roe = test_roe();

    TransferResult {
        plan: MissionPlan {
            phase: MissionPhase::Proximity {
                roe,
                chief_elements: chief_ke,
                deputy_elements: deputy_ke,
                separation_km: TEST_PROXIMITY_SEPARATION_KM,
                delta_r_over_r: TEST_PROXIMITY_DELTA_R_OVER_R,
            },
            transfer: None,
            perch_roe: roe,
            chief_at_arrival: chief_ke,
        },
        perch_chief: chief,
        perch_deputy: deputy,
        arrival_epoch: epoch,
        lambert_dv_km_s: 0.0,
        arc_samples_eci_km: Vec::new(),
        arc_sampling_error: None,
    }
}

/// `MissionInput` matching `test_transfer_result` — single waypoint at \[0, 0.5, 0\] km.
fn test_mission_input() -> MissionInput {
    let (_chief_ke, _deputy_ke, chief, deputy, _epoch) = proximity_pair();

    MissionInput {
        chief,
        deputy,
        waypoints: vec![test_waypoint_input()],
        config: MissionConfig::default(),
        propagator: PropagatorChoice::J2,
        perch: PerchGeometry::VBar { along_track_km: TEST_PERCH_ALONG_TRACK_KM },
        navigation_accuracy: None,
        maneuver_uncertainty: None,
        cola: None,
        safety_requirements: None,
    }
}

// ---------------------------------------------------------------------------
// Native tests: error mapping + serde roundtrips
// ---------------------------------------------------------------------------

#[test]
fn pipeline_error_maps_to_correct_code() {
    use rpo_core::pipeline::PipelineError;
    use rpo_wasm::error::{WasmError, WasmErrorCode};

    let err = PipelineError::MissingField {
        field: "chief",
        context: "classification",
    };
    let wasm_err = WasmError::from(err);
    assert!(matches!(wasm_err.code, WasmErrorCode::MissingField));

    let err = PipelineError::EmptyTrajectory;
    let wasm_err = WasmError::from(err);
    assert!(matches!(wasm_err.code, WasmErrorCode::EmptyTrajectory));
}

#[test]
fn mission_error_maps_to_mission_code() {
    use rpo_core::mission::MissionError;
    use rpo_wasm::error::{WasmError, WasmErrorCode};

    let err = MissionError::EmptyWaypoints;
    let wasm_err = WasmError::from(err);
    assert!(matches!(wasm_err.code, WasmErrorCode::Mission));
}

#[test]
fn propagation_error_maps_to_propagation_code() {
    use rpo_core::propagation::PropagationError;
    use rpo_wasm::error::{WasmError, WasmErrorCode};

    let err = PropagationError::ZeroSteps;
    let wasm_err = WasmError::from(err);
    assert!(matches!(wasm_err.code, WasmErrorCode::Propagation));
}

#[test]
fn covariance_error_maps_to_covariance_code() {
    use rpo_core::propagation::CovarianceError;
    use rpo_wasm::error::{WasmError, WasmErrorCode};

    let err = CovarianceError::SingularTMatrix;
    let wasm_err = WasmError::from(err);
    assert!(matches!(wasm_err.code, WasmErrorCode::Covariance));
}

#[test]
fn eclipse_error_maps_to_eclipse_code() {
    use rpo_core::mission::MissionEclipseError;
    use rpo_wasm::error::{WasmError, WasmErrorCode};

    let err = MissionEclipseError::NoLegs;
    let wasm_err = WasmError::from(err);
    assert!(matches!(wasm_err.code, WasmErrorCode::Eclipse));
}

#[test]
fn wasm_error_serializes_all_fields() {
    use rpo_wasm::error::{WasmError, WasmErrorCode};

    let err = WasmError {
        code: WasmErrorCode::Mission,
        message: "test error".to_string(),
        details: Some("inner cause".to_string()),
    };
    let json = serde_json::to_string(&err).expect("serialize WasmError");
    let value: serde_json::Value = serde_json::from_str(&json).expect("parse JSON");
    assert_eq!(value["code"], "mission");
    assert_eq!(value["message"], "test error");
    assert_eq!(value["details"], "inner cause");
}

#[test]
fn wasm_error_without_details_omits_field() {
    use rpo_wasm::error::{WasmError, WasmErrorCode};

    let err = WasmError {
        code: WasmErrorCode::Mission,
        message: "something broke".to_string(),
        details: None,
    };
    let json = serde_json::to_string(&err).expect("serialize");
    assert!(
        !json.contains(r#""details""#),
        "None details should omit the key: {json}"
    );
}

#[test]
fn wasm_error_code_all_variants_serialize() {
    use rpo_wasm::error::WasmErrorCode;

    let expected = [
        (WasmErrorCode::Mission, "\"mission\""),
        (WasmErrorCode::Propagation, "\"propagation\""),
        (WasmErrorCode::Covariance, "\"covariance\""),
        (WasmErrorCode::Avoidance, "\"avoidance\""),
        (WasmErrorCode::MissingField, "\"missing_field\""),
        (WasmErrorCode::EmptyTrajectory, "\"empty_trajectory\""),
        (WasmErrorCode::Eclipse, "\"eclipse\""),
        (WasmErrorCode::Formation, "\"formation\""),
        (WasmErrorCode::Deserialization, "\"deserialization\""),
    ];
    for (variant, want) in expected {
        let json = serde_json::to_string(&variant).expect("serialize");
        assert_eq!(json, want, "serialization mismatch for {variant:?}");
    }
}

#[test]
fn classify_separation_proximity() {
    let (_chief_ke, _deputy_ke, chief, deputy, _epoch) = proximity_pair();

    let config = rpo_core::mission::config::ProximityConfig::default();
    let result = rpo_wasm::planning::classify_separation(chief, deputy, config);
    assert!(result.is_ok(), "classify_separation should succeed for proximity pair");
}

// ---------------------------------------------------------------------------
// mission.rs boundary tests
// ---------------------------------------------------------------------------

#[test]
fn execute_mission_from_transfer_nominal() {
    let transfer = test_transfer_result();
    let input = test_mission_input();
    let result = rpo_wasm::mission::execute_mission_from_transfer(transfer, input);
    assert!(result.is_ok(), "execute_mission_from_transfer should succeed: {result:?}");
    let mission_result = result.unwrap();
    assert!(
        !mission_result.output.mission.legs.is_empty(),
        "mission should have at least one leg"
    );
}

#[test]
fn execute_mission_from_transfer_empty_waypoints() {
    let transfer = test_transfer_result();
    let mut input = test_mission_input();
    input.waypoints.clear();
    let result = rpo_wasm::mission::execute_mission_from_transfer(transfer, input);
    assert!(result.is_err(), "should fail with empty waypoints");
    let err = result.unwrap_err();
    assert!(
        matches!(err.code, rpo_wasm::error::WasmErrorCode::Mission),
        "expected Mission error code, got {:?}",
        err.code
    );
}

#[test]
fn replan_from_transfer_nominal() {
    let transfer = test_transfer_result();
    let input = test_mission_input();
    let result = rpo_wasm::mission::replan_from_transfer(
        transfer,
        input,
        0,
        None,
    );
    assert!(result.is_ok(), "replan_from_transfer should succeed: {result:?}");
}

#[test]
fn replan_from_transfer_index_out_of_bounds() {
    let transfer = test_transfer_result();
    let input = test_mission_input();
    let result = rpo_wasm::mission::replan_from_transfer(
        transfer,
        input,
        999,
        None,
    );
    assert!(result.is_err(), "should fail with out-of-bounds index");
    let err = result.unwrap_err();
    assert!(
        matches!(err.code, rpo_wasm::error::WasmErrorCode::Mission),
        "expected Mission error code, got {:?}",
        err.code
    );
}

// ---------------------------------------------------------------------------
// analysis.rs boundary tests
// ---------------------------------------------------------------------------

#[test]
fn compute_mission_covariance_nominal() {
    use rpo_core::mission::config::SafetyConfig;
    use rpo_core::propagation::covariance::types::NavigationAccuracy;

    let mission = test_mission();
    let chief_at_arrival = iss_like_elements();
    let nav = NavigationAccuracy::default();
    let result = rpo_wasm::analysis::compute_mission_covariance(
        mission,
        chief_at_arrival,
        nav,
        None,
        PropagatorChoice::J2,
        Some(SafetyConfig::default()),
    );
    let report = result.expect("compute_mission_covariance should succeed");
    assert!(report.max_keep_out_probability.is_some());
}

#[test]
fn compute_mission_covariance_invalid_chief() {
    use rpo_core::propagation::covariance::types::NavigationAccuracy;
    use rpo_core::types::MeanElements;

    let mission = test_mission();
    // Zero semi-major axis → invalid chief → CovarianceError
    let bad_chief = MeanElements {
        a_km: 0.0,
        ..iss_like_elements()
    };
    let nav = NavigationAccuracy::default();
    let result = rpo_wasm::analysis::compute_mission_covariance(
        mission,
        bad_chief,
        nav,
        None,
        PropagatorChoice::J2,
        None,
    );
    assert!(result.is_err(), "should fail with invalid chief elements");
    let err = result.unwrap_err();
    assert!(
        matches!(err.code, rpo_wasm::error::WasmErrorCode::Covariance),
        "expected Covariance error code, got {:?}",
        err.code
    );
}

#[test]
fn compute_free_drift_analysis_nominal() {
    let mission = test_mission();
    let result = rpo_wasm::analysis::compute_free_drift_analysis(
        mission,
        PropagatorChoice::J2,
    );
    assert!(result.is_ok(), "free-drift analysis should succeed: {result:?}");
    let fd = result.unwrap();
    assert!(
        !fd.analyses.is_empty(),
        "should have at least one per-leg analysis"
    );
}

#[test]
fn compute_free_drift_analysis_empty_legs() {
    let mut mission = test_mission();
    mission.legs.clear();
    let result = rpo_wasm::analysis::compute_free_drift_analysis(
        mission,
        PropagatorChoice::J2,
    );
    assert!(result.is_ok(), "no legs is not a failure: {result:?}");
    assert!(result.unwrap().analyses.is_empty(), "analyses should be empty");
}

#[test]
fn compute_poca_analysis_nominal() {
    let mission = test_mission();
    let result = rpo_wasm::analysis::compute_poca_analysis(
        mission,
        PropagatorChoice::J2,
    );
    assert!(result.is_ok(), "POCA analysis should succeed: {result:?}");
    let poca = result.unwrap();
    assert!(!poca.legs.is_empty(), "should have at least one leg of POCAs");
}

/// A chief on a hyperbolic orbit, which cannot be propagated.
fn mission_that_cannot_be_checked() -> WaypointMission {
    let mut mission = test_mission();
    mission.legs[0].departure_chief_mean.e = 1.2;
    mission
}

#[test]
fn failed_leg_analysis_throws_with_leg_and_cause() {
    let errors = [
        rpo_wasm::analysis::compute_free_drift_analysis(
            mission_that_cannot_be_checked(),
            PropagatorChoice::J2,
        )
        .unwrap_err(),
        rpo_wasm::analysis::compute_poca_analysis(
            mission_that_cannot_be_checked(),
            PropagatorChoice::J2,
        )
        .unwrap_err(),
    ];
    for err in errors {
        assert!(matches!(err.code, rpo_wasm::error::WasmErrorCode::Propagation), "{err:?}");
        assert!(err.message.contains("leg 1"), "{}", err.message);
        assert!(err.details.is_some_and(|cause| cause.contains("1.2")));
    }
}

#[test]
fn compute_transit_safety_covers_every_leg() {
    let requirements = rpo_core::mission::formation::SafetyRequirements {
        min_separation_km: 0.1,
        coast_s: rpo_core::mission::formation::DEFAULT_COAST_S,
        alignment: rpo_core::mission::formation::EiAlignment::default(),
    };
    let planned = test_mission();
    // Too few points for the assessment, as on a leg that spans many orbits.
    let mut sparse = test_mission();
    for leg in &mut sparse.legs {
        leg.trajectory.truncate(2);
        leg.tof_s *= 3.0;
    }
    for mission in [planned, sparse] {
        let legs = mission.legs.len();
        let result = rpo_wasm::analysis::compute_transit_safety(
            mission,
            requirements,
            PropagatorChoice::J2,
        );
        assert_eq!(result.legs.iter().flatten().count(), legs);
    }
}

#[test]
fn compute_poca_analysis_empty_legs() {
    let mut mission = test_mission();
    mission.legs.clear();
    let result = rpo_wasm::analysis::compute_poca_analysis(
        mission,
        PropagatorChoice::J2,
    );
    assert!(result.is_ok(), "no legs is not a failure: {result:?}");
    assert!(result.unwrap().legs.is_empty(), "legs should be empty");
}

#[test]
fn resample_leg_trajectory_nominal() {
    let mission = test_mission();
    let leg = mission.legs[0].clone();
    let result = rpo_wasm::analysis::resample_leg_trajectory(
        leg,
        TEST_RESAMPLE_STEPS,
        PropagatorChoice::J2,
    );
    assert!(result.is_ok(), "resample should succeed: {result:?}");
    let resampled = result.unwrap();
    assert_eq!(resampled.states.len(), TEST_RESAMPLE_STEPS + 1, "expected n_steps + 1 resampled states (including endpoints)");
}

#[test]
fn resample_leg_trajectory_zero_steps() {
    let mission = test_mission();
    let leg = mission.legs[0].clone();
    let result = rpo_wasm::analysis::resample_leg_trajectory(
        leg,
        0,
        PropagatorChoice::J2,
    );
    assert!(result.is_err(), "should fail with zero steps");
    let err = result.unwrap_err();
    assert!(
        matches!(err.code, rpo_wasm::error::WasmErrorCode::Propagation),
        "expected Propagation error code, got {:?}",
        err.code
    );
}

// ---------------------------------------------------------------------------
// eclipse.rs boundary tests
// ---------------------------------------------------------------------------

#[test]
fn compute_mission_eclipse_nominal() {
    let mission = test_mission();
    let result = rpo_wasm::eclipse::compute_mission_eclipse(mission, PropagatorChoice::J2);
    assert!(result.is_ok(), "compute_mission_eclipse should succeed: {result:?}");
}

#[test]
fn compute_transfer_eclipse_nominal() {
    use rpo_core::propagation::lambert::{LambertTransfer, TransferDirection};

    let epoch = test_epoch();
    let chief_ke = iss_like_elements();
    let chief_state = mean_to_state(&chief_ke, epoch).expect("chief state");

    // Construct a synthetic LambertTransfer with the ISS-like departure.
    // densify_arc only uses departure_state + tof_s, so other fields
    // are set to physically plausible but arbitrary values.
    let mut deputy_ke = chief_ke;
    deputy_ke.a_km += TEST_LAMBERT_SMA_OFFSET_KM;
    let arrival_epoch = epoch + hifitime::Duration::from_seconds(TEST_LAMBERT_TOF_S);
    let arrival_state = mean_to_state(&deputy_ke, arrival_epoch).expect("arrival state");
    let transfer = LambertTransfer {
        departure_state: chief_state,
        arrival_state,
        departure_dv_eci_km_s: Vector3::new(0.001, 0.0, 0.0),
        arrival_dv_eci_km_s: Vector3::new(-0.001, 0.0, 0.0),
        total_dv_km_s: 0.002,
        tof_s: TEST_LAMBERT_TOF_S,
        specific_energy_km2_s2: -30.0,
        direction: TransferDirection::Auto,
        revolutions: 0,
        feasibility: rpo_core::propagation::lambert::TransferFeasibility::from_state(
            chief_state.position_eci_km,
            chief_state.velocity_eci_km_s,
        )
        .expect("test fixture has valid position vector"),
        dynamics: rpo_core::propagation::lambert::TransferDynamics::TwoBody,
    };

    let result = rpo_wasm::eclipse::compute_transfer_eclipse(transfer, chief_state, TEST_ARC_STEPS);
    assert!(result.is_ok(), "compute_transfer_eclipse should succeed: {result:?}");
}

// ---------------------------------------------------------------------------
// query.rs boundary tests
// ---------------------------------------------------------------------------

#[test]
fn get_mission_state_at_time_nominal() {
    let mission = test_mission();
    let result = rpo_wasm::query::get_mission_state_at_time(
        mission,
        100.0, // 100 seconds into the mission
        PropagatorChoice::J2,
    );
    assert!(result.is_ok(), "get_mission_state_at_time should succeed: {result:?}");
    assert!(result.unwrap().is_some(), "100s should be within mission duration");
}

#[test]
fn get_mission_state_at_time_beyond_mission() {
    let mission = test_mission();
    let result = rpo_wasm::query::get_mission_state_at_time(
        mission,
        BEYOND_ANY_MISSION_DURATION_S,
        PropagatorChoice::J2,
    );
    assert!(result.is_ok(), "should succeed but return None");
    assert!(result.unwrap().is_none(), "time beyond mission should return None");
}

// ---------------------------------------------------------------------------
// safety.rs boundary tests
// ---------------------------------------------------------------------------

#[test]
fn compute_safety_analysis_with_config() {
    use rpo_core::mission::config::SafetyConfig;

    let mission = test_mission();
    let safety = SafetyConfig {
        min_ei_separation_km: TEST_MIN_EI_SEPARATION_KM,
        min_distance_3d_km: TEST_MIN_DISTANCE_3D_KM,
    };
    let result = rpo_wasm::safety::compute_safety_analysis(
        mission,
        MissionConfig { safety: Some(safety), ..MissionConfig::default() },
        None,
        PropagatorChoice::J2,
    );
    assert!(result.free_drift.is_some() && result.poca.is_some());
    assert!(result.failures.is_empty(), "{:?}", result.failures);
}

#[test]
fn compute_safety_analysis_says_which_checks_failed() {
    let result = rpo_wasm::safety::compute_safety_analysis(
        mission_that_cannot_be_checked(),
        MissionConfig {
            safety: Some(rpo_core::mission::config::SafetyConfig::default()),
            ..MissionConfig::default()
        },
        None,
        PropagatorChoice::J2,
    );
    let failures = serde_json::to_value(&result).unwrap()["failures"].clone();
    let checks: Vec<_> = failures.as_array().unwrap().iter().map(|f| &f["check"]).collect();
    assert_eq!(checks, ["free_drift", "closest_approach", "free_drift_closest_approach"]);
    assert_eq!(failures[0]["leg_index"], 0);
}

#[test]
fn compute_safety_analysis_without_config() {
    let mission = test_mission();
    let result = rpo_wasm::safety::compute_safety_analysis(
        mission,
        MissionConfig::default(),
        None,
        PropagatorChoice::J2,
    );
    // Should return without panic even with no safety config.
    let _ = format!("{result:?}");
}

/// An accepted design is what the plan then flies.
#[test]
fn accepted_cola_suggestion_is_flown() {
    use rpo_core::mission::avoidance::ColaConfig;

    // To 350 m behind the chief, then past it to 350 m ahead.
    let departure = test_departure();
    let config = MissionConfig::default();
    let period_s = departure.chief.period().unwrap();
    let stop = |in_track_km: f64, periods: f64| Waypoint {
        position_ric_km: Vector3::new(0.0, in_track_km, 0.0),
        velocity_ric_km_s: Some(Vector3::zeros()),
        tof_s: Some(periods * period_s),
        cola: None,
    };
    let waypoints = vec![stop(-0.35, 0.7), stop(0.35, 0.8)];
    let plan = |waypoints: &[Waypoint]| {
        rpo_core::mission::plan_waypoint_mission(
            &departure,
            waypoints,
            &config,
            &PropagationModel::J2Stm,
        )
        .unwrap()
    };
    let cola = ColaConfig {
        target_distance_km: TEST_COLA_TARGET_DIST_KM,
        max_dv_km_s: TEST_COLA_MAX_DV_KM_S,
    };
    let assess = |mission| {
        rpo_wasm::safety::assess_cola(mission, cola, config.targeting, PropagatorChoice::J2)
    };
    let suggestions = assess(plan(&waypoints)).suggestions;
    assert_eq!(suggestions.len(), 1);
    assert_eq!(suggestions[0].leg_index, 1);
    let suggested = suggestions[0].cola;

    let mut accepted = waypoints;
    accepted[1].cola = Some(suggested.config);
    let replanned = plan(&accepted);
    let flown = replanned.legs[1].cola.expect("COLA in the plan");
    assert!((flown.extra_dv_km_s - suggested.extra_dv_km_s).abs() < 1e-12);
    assert!(assess(replanned).suggestions.is_empty());
}

#[test]
fn compute_avoidance_nominal() {
    use rpo_core::mission::avoidance::ColaConfig;

    let mission = test_mission();
    let poca_result = rpo_wasm::analysis::compute_poca_analysis(
        mission.clone(),
        PropagatorChoice::J2,
    );
    assert!(poca_result.is_ok(), "need POCA data for avoidance test: {poca_result:?}");
    let poca_data = poca_result.unwrap();

    // Find the first POCA across all legs.
    let first_poca = poca_data.legs.iter()
        .flatten()
        .next()
        .expect("should have at least one POCA");

    let leg = &mission.legs[0];
    let config = ColaConfig {
        target_distance_km: first_poca.distance_km * COLA_TARGET_MARGIN_FACTOR,
        max_dv_km_s: TEST_COLA_MAX_DV_LARGE_KM_S,
    };
    let epoch_str = "2024-01-01T00:00:00 UTC".to_string();

    let result = rpo_wasm::safety::compute_avoidance(
        first_poca.clone(),
        leg.post_departure_roe,
        leg.departure_chief_mean,
        epoch_str,
        leg.tof_s,
        PropagatorChoice::J2,
        config,
    );
    assert!(result.is_ok(), "compute_avoidance should succeed: {result:?}");
}

#[test]
fn compute_avoidance_bad_epoch() {
    use rpo_core::mission::avoidance::ColaConfig;
    use rpo_core::mission::closest_approach::ClosestApproach;

    let mission = test_mission();
    let leg = &mission.legs[0];
    // Construct a minimal ClosestApproach — fields don't matter because
    // epoch parsing fails before the avoidance solver runs.
    let poca = ClosestApproach {
        epoch: test_epoch(),
        elapsed_s: 100.0,
        distance_km: 0.05,
        position_ric_km: Vector3::new(0.01, 0.03, 0.01),
        velocity_ric_km_s: Vector3::new(0.0, 0.001, 0.0),
        leg_index: 0,
        is_global_minimum: true,
    };
    let config = ColaConfig {
        target_distance_km: TEST_COLA_TARGET_DIST_KM,
        max_dv_km_s: TEST_COLA_MAX_DV_KM_S,
    };

    let result = rpo_wasm::safety::compute_avoidance(
        poca,
        leg.post_departure_roe,
        leg.departure_chief_mean,
        "not-a-valid-epoch".to_string(),
        leg.tof_s,
        PropagatorChoice::J2,
        config,
    );
    assert!(result.is_err(), "should fail with invalid epoch");
    let err = result.unwrap_err();
    assert!(
        matches!(err.code, rpo_wasm::error::WasmErrorCode::Frame),
        "expected Frame error code (epoch parse falls under the frame category per WasmErrorCode docs), got {:?}",
        err.code
    );
}

// ---------------------------------------------------------------------------
// formation.rs boundary tests
// ---------------------------------------------------------------------------

#[test]
fn proximity_start_has_no_perch_to_design() {
    use rpo_core::mission::formation::{PerchDesign, SafetyRequirements};

    let transfer = test_transfer_result();
    let mut input = test_mission_input();
    input.safety_requirements = Some(SafetyRequirements {
        min_separation_km: TEST_MIN_SEPARATION_KM,
        coast_s: rpo_core::mission::formation::DEFAULT_COAST_S,
        alignment: EiAlignment::default(),
    });

    // Get a design first (needs safety_requirements).
    let design = rpo_wasm::formation::design_perch_for_mission(transfer.clone(), input)
        .expect("perch design should succeed")
        .expect("safety_requirements are set");
    assert!(matches!(design, PerchDesign::ProximityStart));

    // Applying it leaves the start where the deputy is.
    let start = transfer.plan.perch_roe;
    let applied = rpo_wasm::formation::apply_perch_design(transfer, design)
        .expect("a proximity start is a no-op");
    assert_eq!(applied.plan.perch_roe.to_vector(), start.to_vector());
}

#[test]
fn accept_passively_safe_arrival_nominal() {
    let input = test_mission_input();
    let transfer = test_transfer_result();
    let safe_roe = QuasiNonsingularROE {
        da: 0.0,
        dlambda: 0.001,
        dex: 0.0002,
        dey: -0.0002,
        dix: 0.0002,
        diy: -0.0002,
    };
    let chief_at_waypoint = iss_like_elements();

    let result = rpo_wasm::formation::accept_passively_safe_arrival(
        input,
        transfer,
        0, // waypoint_index: first and only waypoint
        safe_roe,
        chief_at_waypoint,
    );
    assert!(result.is_ok(), "accept_passively_safe_arrival should succeed");
}

#[test]
fn accept_passively_safe_arrival_index_out_of_bounds() {
    let input = test_mission_input();
    let transfer = test_transfer_result();
    let roe = test_roe();

    let result = rpo_wasm::formation::accept_passively_safe_arrival(
        input,
        transfer,
        999, // way beyond the 1 waypoint
        roe,
        iss_like_elements(),
    );
    assert!(result.is_err(), "should fail with out-of-bounds index");
    let err = result.unwrap_err();
    assert!(
        matches!(err.code, rpo_wasm::error::WasmErrorCode::Mission),
        "expected Mission error code, got {:?}",
        err.code
    );
}

// ---------------------------------------------------------------------------
// Frame exports: ECI → RIC DCM
// ---------------------------------------------------------------------------

/// 7000 km circular equatorial LEO used for frame tests.
fn leo_chief_state() -> StateVector {
    let a_km = 7000.0;
    // v = sqrt(mu / a) for circular orbit.
    let v_circular_km_s = (MU_EARTH / a_km).sqrt();
    StateVector {
        epoch: test_epoch(),
        position_eci_km: Vector3::new(a_km, 0.0, 0.0),
        velocity_eci_km_s: Vector3::new(0.0, v_circular_km_s, 0.0),
    }
}

#[test]
fn eci_to_ric_dcm_rows_are_orthonormal() {
    let chief = leo_chief_state();
    let m = rpo_wasm::frames::eci_to_ric_dcm(chief).expect("DCM should succeed for LEO chief");
    let rows = [
        Vector3::new(m.0[0][0], m.0[0][1], m.0[0][2]),
        Vector3::new(m.0[1][0], m.0[1][1], m.0[1][2]),
        Vector3::new(m.0[2][0], m.0[2][1], m.0[2][2]),
    ];
    for (i, row) in rows.iter().enumerate() {
        let norm_err = (row.norm() - 1.0).abs();
        assert!(
            norm_err < DCM_ROW_ORTHONORMALITY_TOL,
            "row {i} not unit norm: err = {norm_err}"
        );
    }
    // Pairwise orthogonality
    for i in 0..3 {
        for j in (i + 1)..3 {
            let dot = rows[i].dot(&rows[j]).abs();
            assert!(
                dot < DCM_ROW_ORTHONORMALITY_TOL,
                "rows {i} and {j} not orthogonal: |dot| = {dot}"
            );
        }
    }
}

#[test]
fn eci_to_ric_dcm_rotates_position_to_radial_axis() {
    // For the LEO chief (position along +X ECI), applying the DCM to the
    // chief's own position yields a pure radial vector: [|r|, 0, 0] in RIC.
    let chief = leo_chief_state();
    let m = rpo_wasm::frames::eci_to_ric_dcm(chief).expect("DCM should succeed");
    let r_eci = chief.position_eci_km;
    let r_ric_x = m.0[0][0] * r_eci.x + m.0[0][1] * r_eci.y + m.0[0][2] * r_eci.z;
    let r_ric_y = m.0[1][0] * r_eci.x + m.0[1][1] * r_eci.y + m.0[1][2] * r_eci.z;
    let r_ric_z = m.0[2][0] * r_eci.x + m.0[2][1] * r_eci.y + m.0[2][2] * r_eci.z;
    assert!((r_ric_x - r_eci.norm()).abs() < DCM_ROUNDTRIP_TOL);
    assert!(r_ric_y.abs() < DCM_ROUNDTRIP_TOL);
    assert!(r_ric_z.abs() < DCM_ROUNDTRIP_TOL);
}

#[test]
fn eci_to_ric_dcm_matches_core_function() {
    // The WASM export must return exactly the same matrix rpo-core produces.
    let chief = leo_chief_state();
    let wasm_m = rpo_wasm::frames::eci_to_ric_dcm(chief).expect("DCM should succeed");
    let core_m = rpo_core::elements::eci_ric_dcm::eci_to_ric_dcm(&chief)
        .expect("core DCM should succeed");
    for i in 0..3 {
        for j in 0..3 {
            let diff = (wasm_m.0[i][j] - core_m[(i, j)]).abs();
            assert!(
                diff < DCM_ROUNDTRIP_TOL,
                "[{i}][{j}] mismatch: wasm = {}, core = {}, diff = {diff}",
                wasm_m.0[i][j],
                core_m[(i, j)]
            );
        }
    }
}

#[test]
fn eci_to_ric_dcm_rejects_rectilinear_orbit() {
    // velocity parallel to position → r × v = 0 → ZeroAngularMomentum.
    let chief = StateVector {
        epoch: test_epoch(),
        position_eci_km: Vector3::new(7000.0, 0.0, 0.0),
        velocity_eci_km_s: Vector3::new(1.0, 0.0, 0.0),
    };
    let result = rpo_wasm::frames::eci_to_ric_dcm(chief);
    assert!(result.is_err(), "rectilinear orbit should error");
    let err = result.unwrap_err();
    assert!(
        matches!(err.code, rpo_wasm::error::WasmErrorCode::Frame),
        "expected Frame error code, got {:?}",
        err.code
    );
}

#[test]
fn eci_to_ric_dcm_rejects_zero_position() {
    let chief = StateVector {
        epoch: test_epoch(),
        position_eci_km: Vector3::zeros(),
        velocity_eci_km_s: Vector3::new(0.0, 7.5, 0.0),
    };
    let result = rpo_wasm::frames::eci_to_ric_dcm(chief);
    assert!(result.is_err(), "zero-position chief should error");
    let err = result.unwrap_err();
    assert!(matches!(err.code, rpo_wasm::error::WasmErrorCode::Frame));
}

// ---------------------------------------------------------------------------
// constants.rs boundary tests
// ---------------------------------------------------------------------------

#[test]
fn engine_constants_round_trip_canonical_values() {
    let c = rpo_wasm::constants::engine_constants();
    assert!(
        (c.linearization_perturbation_bound
            - rpo_core::mission::formation::LINEARIZATION_PERTURBATION_BOUND)
            .abs()
            < f64::EPSILON,
        "linearization_perturbation_bound drift",
    );
    assert!(
        (c.earth_radius_km - rpo_core::constants::R_EARTH).abs() < f64::EPSILON,
        "earth_radius_km drift",
    );
    assert!(
        (c.roe_threshold_default - rpo_core::mission::config::ROE_THRESHOLD_DEFAULT).abs()
            < f64::EPSILON,
        "roe_threshold_default drift",
    );
}

// ---------------------------------------------------------------------------
// elements.rs boundary tests
// ---------------------------------------------------------------------------

/// Roundtrip tolerance for SMA recovered through state_to_mean after
/// mean_to_state. The inverse iteration stops at about 1e-9 km.
const MEAN_SMA_ROUNDTRIP_TOL_KM: f64 = 1e-8;

#[test]
fn state_to_mean_recovers_sma() {
    let epoch = test_epoch();
    let ke = iss_like_elements();
    let sv = mean_to_state(&ke, epoch).expect("mean_to_state");

    let recovered = rpo_wasm::elements::state_to_mean(sv).expect("state_to_mean");
    assert!(
        (recovered.a_km - ke.a_km).abs() < MEAN_SMA_ROUNDTRIP_TOL_KM,
        "SMA roundtrip error: {} km",
        (recovered.a_km - ke.a_km).abs()
    );
}

#[test]
fn state_to_mean_rejects_zero_position() {
    let state = StateVector {
        epoch: test_epoch(),
        position_eci_km: Vector3::zeros(),
        velocity_eci_km_s: Vector3::new(0.0, 7.5, 0.0),
    };
    let result = rpo_wasm::elements::state_to_mean(state);
    assert!(result.is_err(), "zero position should error");
    let err = result.unwrap_err();
    assert!(
        matches!(err.code, rpo_wasm::error::WasmErrorCode::Frame),
        "expected Frame error code, got {:?}",
        err.code
    );
}

#[test]
fn state_to_mean_rejects_unbound_orbit() {
    let state = StateVector {
        epoch: test_epoch(),
        position_eci_km: Vector3::new(7000.0, 0.0, 0.0),
        velocity_eci_km_s: Vector3::new(0.0, 15.0, 0.0), // well above escape velocity
    };
    let result = rpo_wasm::elements::state_to_mean(state);
    assert!(result.is_err(), "unbound orbit should error");
    let err = result.unwrap_err();
    assert!(matches!(err.code, rpo_wasm::error::WasmErrorCode::Frame));
}

#[test]
fn mean_to_state_matches_core() {
    let ke = iss_like_elements();
    let expected = mean_to_state(&ke, test_epoch()).expect("core mean_to_state");
    let state = rpo_wasm::elements::mean_to_state(ke, &test_epoch().to_string())
        .expect("mean_to_state");
    assert_eq!(state.position_eci_km, expected.position_eci_km);
    assert_eq!(state.velocity_eci_km_s, expected.velocity_eci_km_s);
    assert_eq!(state.epoch, expected.epoch);
}

#[test]
fn mean_to_state_rejects_bad_epoch() {
    let result = rpo_wasm::elements::mean_to_state(iss_like_elements(), "not an epoch");
    assert!(result.is_err(), "unparseable epoch should error");
}

/// Tolerance for orbit-sampling relative-radius check. A circular orbit
/// sampled by `sample_orbit_eci` should produce radii equal to `a` within
/// Kepler solver noise (~1e-14 × a).
const ORBIT_SAMPLE_RADIUS_TOL_KM: f64 = 1e-9;

#[test]
fn sample_orbit_eci_returns_n_points() {
    let ke = as_osculating(iss_like_elements());
    let pts = rpo_wasm::elements::sample_orbit_eci(ke, 32).expect("sample_orbit_eci");
    assert_eq!(pts.len(), 32);
}

#[test]
fn sample_orbit_eci_circular_orbit_constant_radius() {
    let ke = as_osculating(circular_equatorial_elements());
    let pts = rpo_wasm::elements::sample_orbit_eci(ke, 16).expect("sample_orbit_eci");
    for (k, p) in pts.iter().enumerate() {
        let r = (p.0[0].powi(2) + p.0[1].powi(2) + p.0[2].powi(2)).sqrt();
        assert!(
            (r - ke.a_km).abs() < ORBIT_SAMPLE_RADIUS_TOL_KM,
            "sample {k}: r = {r} km, expected a = {}",
            ke.a_km
        );
    }
}

#[test]
fn sample_orbit_eci_rejects_invalid_elements() {
    let ke = KeplerianElements {
        a_km: -100.0,
        ..as_osculating(circular_equatorial_elements())
    };
    let err = rpo_wasm::elements::sample_orbit_eci(ke, 8).expect_err("negative SMA should error");
    assert!(matches!(err.code, rpo_wasm::error::WasmErrorCode::Frame));
}

// ---------------------------------------------------------------------------
// WASM boundary tests: require wasm-pack test --node
//
// These use serde_wasm_bindgen which panics on non-wasm32 targets.
// Gated behind cfg(target_arch = "wasm32") so they're ignored by cargo test.
// ---------------------------------------------------------------------------

#[cfg(target_arch = "wasm32")]
mod wasm_boundary {
    use wasm_bindgen_test::*;

    use rpo_core::mission::config::MissionConfig;
    use rpo_core::mission::formation::SafetyRequirements;
    use rpo_core::pipeline::types::PropagatorChoice;
    use rpo_core::test_helpers::iss_like_elements;
    use rpo_core::types::DepartureState;

    use super::{
        TEST_MIN_SEPARATION_KM, TEST_PROXIMITY_DELTA_R_OVER_R, TEST_PROXIMITY_SEPARATION_KM,
    };

    #[wasm_bindgen_test]
    fn plan_waypoint_mission_nominal() {
        let departure = DepartureState {
            roe: super::test_roe(),
            chief: iss_like_elements(),
            epoch: rpo_core::test_helpers::test_epoch(),
        };
        let waypoints = vec![super::test_waypoint_input()];
        let waypoints_js = serde_wasm_bindgen::to_value(&waypoints)
            .expect("waypoints serialization");

        let result = rpo_wasm::planning::plan_waypoint_mission(
            departure,
            waypoints_js,
            MissionConfig::default(),
            PropagatorChoice::J2,
        );
        assert!(result.is_ok(), "plan_waypoint_mission should succeed: {result:?}");
    }

    #[wasm_bindgen_test]
    fn design_passively_safe_arrival_nominal() {
        let chief_mean = iss_like_elements();
        let pos_js = serde_wasm_bindgen::to_value(&[0.3_f64, 0.5, 0.2]).expect("pos ser");
        let vel_js =
            serde_wasm_bindgen::to_value(&Option::<[f64; 3]>::None).expect("vel ser");
        let requirements = SafetyRequirements {
            min_separation_km: TEST_MIN_SEPARATION_KM,
            coast_s: rpo_core::mission::formation::DEFAULT_COAST_S,
            alignment: Default::default(),
        };

        let result =
            rpo_wasm::formation::design_passively_safe_arrival(
                pos_js, vel_js, chief_mean, requirements, PropagatorChoice::J2,
            );
        assert!(result.is_ok(), "design_passively_safe_arrival should succeed: {result:?}");
    }

    #[wasm_bindgen_test]
    fn roe_to_ric_keeps_safe_arrival_position() {
        /// Above the tolerance that the engine places the arrival with.
        const POSITION_TOL_KM: f64 = 1e-6;
        let position_km = [0.3_f64, 0.5, 0.2];
        let safe = rpo_wasm::formation::design_passively_safe_arrival(
            serde_wasm_bindgen::to_value(&position_km).expect("pos ser"),
            serde_wasm_bindgen::to_value(&Option::<[f64; 3]>::None).expect("vel ser"),
            iss_like_elements(),
            SafetyRequirements {
                min_separation_km: TEST_MIN_SEPARATION_KM,
                coast_s: rpo_core::mission::formation::DEFAULT_COAST_S,
                alignment: Default::default(),
            },
            PropagatorChoice::J2,
        )
        .expect("design_passively_safe_arrival should succeed");

        let ric = rpo_wasm::formation::roe_to_ric(safe.roe, iss_like_elements())
            .expect("roe_to_ric should succeed");
        for (axis, expected_km) in position_km.iter().enumerate() {
            assert!(
                (ric.position_ric_km[axis] - expected_km).abs() < POSITION_TOL_KM,
                "the safe arrival must not move the waypoint: {:?}",
                ric.position_ric_km
            );
        }
    }

    #[wasm_bindgen_test]
    fn design_passively_safe_arrival_bad_position_returns_deserialization_error() {
        let chief_mean = iss_like_elements();
        let bad_pos = serde_wasm_bindgen::to_value("not an array").expect("ser");
        let vel_js =
            serde_wasm_bindgen::to_value(&Option::<[f64; 3]>::None).expect("ser");
        let requirements = SafetyRequirements {
            min_separation_km: TEST_MIN_SEPARATION_KM,
            coast_s: rpo_core::mission::formation::DEFAULT_COAST_S,
            alignment: Default::default(),
        };

        let result =
            rpo_wasm::formation::design_passively_safe_arrival(
                bad_pos, vel_js, chief_mean, requirements, PropagatorChoice::J2,
            );
        assert!(result.is_err(), "should fail on bad position");
        let err = result.unwrap_err();
        assert!(
            matches!(err.code, rpo_wasm::error::WasmErrorCode::Deserialization),
            "expected Deserialization error code, got {:?}",
            err.code
        );
    }

    #[wasm_bindgen_test]
    fn design_perch_for_mission_returns_none_without_requirements() {
        let transfer = super::test_transfer_result();
        let input = super::test_mission_input();

        let result = rpo_wasm::formation::design_perch_for_mission(transfer, input)
            .expect("no requirements should not error");
        assert!(result.is_none(), "should be None without safety_requirements");
    }
}
