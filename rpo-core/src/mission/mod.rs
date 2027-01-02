//! Mission-level orchestration: classification, Lambert transfers, targeting, safety, and validation.

mod arrival_times;
pub mod avoidance;
pub mod burns;
pub mod closest_approach;
mod coast;
mod coast_covariance;
pub mod cola_assessment;
pub mod config;
pub mod covariance;
pub mod distance_search;
pub mod errors;
pub mod formation;
pub mod free_drift;
pub mod monte_carlo;
pub mod planning;
mod rc_ellipse;
pub mod safety;
pub mod targeting;
pub mod types;
pub mod waypoints;

pub use avoidance::{
    apply_cola, compute_avoidance, AvoidanceError, AvoidanceManeuver, ColaConfig, CorrectionType,
};
pub use closest_approach::{
    find_closest_approaches, find_leg_closest_approaches, ClosestApproach,
};
pub use burns::{combine_burns, mission_burns};
pub use cola_assessment::{
    assess_cola, ColaAssessment, ColaSuggestion, SkippedLeg,
};
pub use config::{MissionConfig, ProximityConfig, SafetyConfig, TargetingConfig, TofOptConfig};
pub use covariance::propagate_mission_covariance;
pub use errors::MissionError;
pub use formation::{
    AppliedEiAlignment, EiAlignment, EiSample, PassivelySafeArrival, ArrivalConstraint,
    PerchDesign, FormationDesignError, FormationDesignReport, PassivelySafePerch,
    SafetyRequirements, TransitSafetyReport, ArrivalDesign, DEFAULT_COAST_S,
};
pub use free_drift::{bounded_motion_residual, compute_free_drift, FreeDriftAnalysis, FreeDriftError};
pub use monte_carlo::{
    CovarianceCrossCheck, DispersionConfig, DispersionEnvelope, Distribution,
    EnsembleStatistics, ManeuverDispersion, MonteCarloConfig, MonteCarloError, MonteCarloMode,
    MonteCarloReport, PercentileStats, SampleResult, SpacecraftDispersion, StateDispersion,
};
pub use planning::{
    classify_separation, compute_transfer_eclipse, dimensionless_separation, eci_separation_km,
};
pub use safety::{
    analyze_coast_safety, analyze_mission_safety, analyze_passive_safety, analyze_safety,
    assess_safety, compute_ei_separation,
    EiSeparation, RcContext, SafetyAssessment, SafetyError,
};
pub use targeting::{solve_leg, ArrivalVelocityStrategy};
pub use types::{
    ColaEffectivenessEntry, EclipseIntervalComparison, EclipseValidation, EclipseValidationPoint,
    LegCola, LegSegment, LegValidationSummary, Maneuver, ManeuverLeg, MissionPhase, MissionPlan, OperationalSafety,
    PassiveSafety, PerchGeometry, SafetyMetrics, ValidationPoint, ValidationReport, Waypoint,
    WaypointMission,
};
pub use waypoints::{
    compute_mission_eclipse, get_leg_state_at_time, get_mission_state_at_time, plan_waypoint_mission,
    replan_from_waypoint, resample_leg_trajectory, MissionEclipseError,
};
