//! Mission-level domain types: phases, waypoints, maneuvers, legs, and missions.

use hifitime::Epoch;
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::mission::avoidance::{ColaConfig, CorrectionType};
use crate::propagation::lambert::LambertTransfer;
use crate::propagation::propagator::PropagatedState;
use crate::propagation::covariance::types::MissionCovarianceReport;
use crate::types::{DepartureState, MeanElements, MissionEclipseData, QuasiNonsingularROE, RICState, SpacecraftConfig};

/// Result of analyzing the separation between two spacecraft.
///
/// Determines whether the spacecraft are close enough for linearized
/// ROE operations or require a far-field transfer.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MissionPhase {
    /// Separation within ROE-valid range — proceed with analytical ROE ops.
    Proximity {
        /// Computed quasi-nonsingular ROE state
        roe: QuasiNonsingularROE,
        /// Chief mean elements
        chief_elements: MeanElements,
        /// Deputy mean elements
        deputy_elements: MeanElements,
        /// ECI separation distance (km)
        separation_km: f64,
        /// Dimensionless separation metric δr/r
        delta_r_over_r: f64,
    },
    /// Separation exceeds ROE threshold — far-field transfer required.
    FarField {
        /// Chief mean elements
        chief_elements: MeanElements,
        /// Deputy mean elements
        deputy_elements: MeanElements,
        /// ECI separation distance (km)
        separation_km: f64,
        /// Dimensionless separation metric δr/r
        delta_r_over_r: f64,
    },
}

/// Predefined perch orbit geometries relative to the chief.
///
/// A perch orbit is a safe holding geometry at the boundary of the
/// ROE-valid region, used as the handoff point between far-field
/// Lambert transfers and near-field ROE proximity operations.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PerchGeometry {
    /// V-bar hold: deputy ahead/behind chief along the velocity vector.
    VBar {
        /// Along-track offset (km). Positive = ahead of chief.
        along_track_km: f64,
    },
    /// R-bar hold: deputy above/below chief along the radial vector.
    RBar {
        /// Radial offset (km). Positive = above chief.
        radial_km: f64,
    },
    /// Custom ROE state for advanced perch geometries.
    Custom(QuasiNonsingularROE),
}

/// A complete mission plan from two arbitrary ECI states.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MissionPlan {
    /// Mission phase classification
    pub phase: MissionPhase,
    /// Lambert transfer (only present if `FarField`)
    pub transfer: Option<LambertTransfer>,
    /// Perch orbit ROE state (transfer target / proximity start)
    pub perch_roe: QuasiNonsingularROE,
    /// Chief mean elements at the waypoint mission start epoch.
    ///
    /// For far-field missions, the elements of the chief state propagated with
    /// J2 to the transfer arrival epoch. For proximity missions, same as
    /// departure elements.
    pub chief_at_arrival: MeanElements,
}

/// A target waypoint in RIC space for maneuver targeting.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Waypoint {
    /// Target position in RIC frame (km): [radial, in-track, cross-track]
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub position_ric_km: Vector3<f64>,
    /// Target velocity in RIC frame (km/s): \[radial, in-track, cross-track\].
    ///
    /// - `None`: minimum-norm arrival velocity derived analytically.
    ///   The velocity is that of the smallest relative orbit through the target
    ///   position ([`crate::elements::roe_to_ric::ric_position_to_roe`]).
    ///   For transit waypoints this is typically much cheaper than
    ///   station-keeping. Use `Some([0, 0, 0])` to explicitly request
    ///   station-keeping.
    /// - `Some(v)`: concrete velocity target; solver targets `v` exactly.
    ///
    /// **Formation design** ([`crate::mission::formation::waypoint::design_passively_safe_arrival`]):
    /// a safe arrival is suggested for the position. With `Some(v)` only if the
    /// planned one does not already keep the separation.
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number] | null"))]
    pub velocity_ric_km_s: Option<Vector3<f64>>,
    /// Time of flight to this waypoint (seconds). If `None`, the planner chooses it,
    /// together with every other free TOF, to minimize the total Δv of the mission.
    pub tof_s: Option<f64>,
    /// Fly a COLA on the leg to this waypoint if it passes closer to the chief
    /// than the target distance. The deputy still arrives here on time. See
    /// [`apply_cola`](crate::mission::avoidance::apply_cola).
    #[serde(default)]
    pub cola: Option<ColaConfig>,
}

/// A single impulsive maneuver (Δv) in the RIC frame.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Maneuver {
    /// Δv in RIC frame (km/s): [radial, in-track, cross-track]
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub dv_ric_km_s: Vector3<f64>,
    /// Epoch at which the maneuver is applied
    #[serde(with = "crate::types::state::epoch_serde")]
    #[cfg_attr(feature = "wasm", tsify(type = "string"))]
    pub epoch: Epoch,
}

/// A burn and the coast that follows it, up to the next burn.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct LegSegment {
    /// The burn the segment starts with.
    pub burn: Maneuver,
    /// ROE just before the burn.
    pub pre_burn_roe: QuasiNonsingularROE,
    /// Start of the coast, just after the burn.
    pub coast: DepartureState,
    /// Time of the burn from leg departure (s).
    pub start_s: f64,
    /// Length of the coast (s), positive.
    pub duration_s: f64,
}

/// A collision avoidance (COLA) flown on a leg: a burn that opens up the closest
/// approach, and a rejoin burn after it that leads back to the waypoint.
///
/// The leg keeps its departure burn, its flight time and its waypoint. Only the
/// path in between and the arrival burn change, so the legs after it stay as
/// planned.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct LegCola {
    /// What the COLA was asked to achieve.
    pub config: ColaConfig,
    /// Which relative orbit vectors the COLA burn changes.
    pub correction_type: CorrectionType,
    /// The COLA burn and the coast past the chief.
    pub avoidance: LegSegment,
    /// The rejoin burn and the coast to the waypoint.
    pub rejoin: LegSegment,
    /// Closest approach from the COLA burn to the waypoint (km). Before the burn
    /// only the start of the leg can be closer, which no burn on it can change.
    pub poca_km: f64,
    /// Closest approach between the COLA burn and the arrival time if the rejoin
    /// burn never fires (km).
    pub missed_rejoin_poca_km: f64,
    /// Delta-v the plan takes more than without the COLA (km/s): both burns, plus
    /// the change of the burn at the waypoint. That one is the arrival burn combined
    /// with the next departure, see [`crate::mission::burns`].
    pub extra_dv_km_s: f64,
}

/// A single leg of a waypoint transfer: a departure and an arrival burn with a
/// coast between them, which a COLA may interrupt.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ManeuverLeg {
    /// Departure burn (applied at departure epoch)
    pub departure_maneuver: Maneuver,
    /// Arrival burn (applied at arrival epoch)
    pub arrival_maneuver: Maneuver,
    /// Time of flight for this leg (seconds)
    pub tof_s: f64,
    /// Cost of this leg flown alone, |departure| + |arrival| and the burns of a
    /// COLA (km/s). Legs do not
    /// add up to the mission total: at a waypoint the arrival burn and the next
    /// departure burn are one firing, see [`crate::mission::burns`].
    pub total_dv_km_s: f64,
    /// ROE state before the departure burn (pre-maneuver).
    /// Used for free-drift / abort-case analysis.
    pub pre_departure_roe: QuasiNonsingularROE,
    /// ROE state after departure burn
    pub post_departure_roe: QuasiNonsingularROE,
    /// Chief mean elements at departure epoch
    pub departure_chief_mean: MeanElements,
    /// ROE state at arrival (before arrival burn)
    pub pre_arrival_roe: QuasiNonsingularROE,
    /// ROE state after arrival burn
    pub post_arrival_roe: QuasiNonsingularROE,
    /// Chief mean elements at arrival epoch
    pub arrival_chief_mean: MeanElements,
    /// Samples of the path between departure and arrival burn. At a COLA burn the
    /// sample shows the state after it.
    pub trajectory: Vec<PropagatedState>,
    /// Departure RIC position (km)
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub from_position_ric_km: Vector3<f64>,
    /// Target RIC position (km)
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub to_position_ric_km: Vector3<f64>,
    /// Target RIC velocity (km/s)
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub target_velocity_ric_km_s: Vector3<f64>,
    /// Number of Newton-Raphson iterations used
    pub iterations: u32,
    /// Final position error after convergence (km)
    pub position_error_km: f64,
    /// COLA flown on this leg, if any.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub cola: Option<LegCola>,
}

impl ManeuverLeg {
    /// Every burn of the leg with the coast after it, in order. The arrival burn
    /// ends the last one.
    #[must_use]
    pub fn segments(&self) -> Vec<LegSegment> {
        std::iter::once(self.departure_segment())
            .chain(self.cola.iter().flat_map(|cola| [cola.avoidance, cola.rejoin]))
            .collect()
    }

    /// The departure burn and the coast up to the next burn.
    pub(crate) fn departure_segment(&self) -> LegSegment {
        LegSegment {
            burn: self.departure_maneuver,
            pre_burn_roe: self.pre_departure_roe,
            coast: self.coast_departure(),
            start_s: 0.0,
            duration_s: self.cola.map_or(self.tof_s, |cola| cola.avoidance.start_s),
        }
    }

    /// State at the start of the leg, after the departure burn.
    #[must_use]
    pub fn coast_departure(&self) -> DepartureState {
        DepartureState {
            roe: self.post_departure_roe,
            chief: self.departure_chief_mean,
            epoch: self.departure_maneuver.epoch,
        }
    }
}

/// A complete waypoint-based mission plan.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WaypointMission {
    /// Ordered sequence of maneuver legs
    pub legs: Vec<ManeuverLeg>,
    /// Total Δv of the mission (km/s), with the burns at each waypoint combined,
    /// see [`crate::mission::burns`]
    pub total_dv_km_s: f64,
    /// Total mission duration (seconds)
    pub total_duration_s: f64,
    /// Safety metrics for the full mission (if computed)
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub safety: Option<SafetyMetrics>,
    /// Covariance propagation results (if computed via `propagate_mission_covariance`)
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub covariance: Option<MissionCovarianceReport>,
    /// Eclipse data across all legs. `None` if a degenerate orbit prevents
    /// ECI reconstruction, or if deserialized from JSON without eclipse data.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub eclipse: Option<MissionEclipseData>,
}

/// Operational safety metrics — instantaneous geometric distance measures.
///
/// Meaningful for all mission types including actively guided approaches.
/// These metrics reflect the actual physical separation between vehicles
/// at each trajectory point.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct OperationalSafety {
    /// Minimum instantaneous R/C distance (km): min sqrt(R² + C²) along trajectory.
    pub min_rc_separation_km: f64,
    /// Minimum 3D distance between vehicles (km): min ‖RIC position‖ along trajectory.
    pub min_distance_3d_km: f64,

    /// Leg index (0-based) where minimum R/C separation occurs.
    pub min_rc_leg_index: usize,
    /// Mission elapsed time (s) at minimum R/C separation.
    pub min_rc_elapsed_s: f64,
    /// RIC position (km) at minimum R/C separation.
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub min_rc_ric_position_km: Vector3<f64>,

    /// Leg index (0-based) where minimum 3D distance occurs.
    pub min_3d_leg_index: usize,
    /// Mission elapsed time (s) at minimum 3D distance.
    pub min_3d_elapsed_s: f64,
    /// RIC position (km) at minimum 3D distance.
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub min_3d_ric_position_km: Vector3<f64>,
}

/// Passive / abort safety metrics — orbit-averaged formation geometry bounds
/// derived from D'Amico Eq. 2.21.
///
/// Represents the minimum R/C distance a deputy would achieve in free drift
/// (no maneuvers) based on the relative eccentricity and inclination vectors.
/// Meaningful for:
/// - Abort/contingency analysis ("if guidance fails mid-leg")
/// - Long-coast formation flying
/// - Drift-safe orbit design
///
/// **Not enforced during active waypoint targeting.** High violation rates
/// in guided approach missions are expected and do not indicate operational
/// hazard — they reflect that intermediate ROE geometries during short
/// maneuver legs are not optimized for passive safety.
///
/// # Validity
///
/// - Assumes linearized ROE dynamics with near-circular chief orbit.
/// - Orbit-averaged, so it is defined on ROE of mean elements.
/// - Without relative e/i vectors it is the height difference `a|δa|`.
///
/// See [`crate::mission::safety::analyze_safety`] for the full computation.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PassiveSafety {
    /// Minimum e/i vector separation (km): smallest R/C separation over a
    /// revolution, semi-major axis offset included (minimum of D'Amico Eq. 2.21).
    pub min_ei_separation_km: f64,
    /// Magnitude of relative eccentricity vector (dimensionless).
    pub de_magnitude: f64,
    /// Magnitude of relative inclination vector (dimensionless).
    pub di_magnitude: f64,
    /// Phase angle between e/i vectors (rad). Perpendicular (±π/2) = maximum passive safety.
    pub ei_phase_angle_rad: f64,
}

/// Complete safety analysis combining operational and passive/abort metrics.
///
/// # Safety categories
///
/// - **Operational** ([`OperationalSafety`]): instantaneous 3D distance and R/C
///   separation — meaningful for all mission types.
/// - **Passive / abort** ([`PassiveSafety`]): orbit-averaged e/i vector separation
///   (D'Amico Eq. 2.21) — meaningful for free-drift contingency analysis.
///   Not a planning constraint in the current targeting solver.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SafetyMetrics {
    /// Operational safety: instantaneous geometric distance measures.
    pub operational: OperationalSafety,
    /// Passive / abort safety: orbit-averaged formation geometry bounds.
    pub passive: PassiveSafety,
}

/// Per-timestep comparison between analytical and numerical propagation.
///
/// Defined in rpo-core for WASM serialization. Values are populated by
/// the full-physics nyx validation pipeline.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValidationPoint {
    /// Time since mission start (seconds)
    pub elapsed_s: f64,
    /// Analytical (Phase 4) RIC state
    pub analytical_ric: RICState,
    /// Numerical (nyx) RIC state
    pub numerical_ric: RICState,
    /// Position difference magnitude (km)
    pub position_error_km: f64,
    /// Velocity difference magnitude (km/s)
    pub velocity_error_km_s: f64,
}

/// A planned COLA against the same burns flown in full physics.
///
/// One entry per mission leg with a COLA. Both distances are the smallest from
/// the COLA burn to the waypoint.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ColaEffectivenessEntry {
    /// Mission leg index.
    pub leg_index: usize,
    /// Closest distance in the plan (km).
    pub planned_poca_km: f64,
    /// Closest distance as flown (km).
    pub flown_poca_km: f64,
    /// Distance the COLA was planned to keep (km).
    pub target_distance_km: f64,
}

impl ColaEffectivenessEntry {
    /// How far the flown path comes inside the target distance (km), negative if
    /// it stays outside.
    #[must_use]
    pub fn shortfall_km(&self) -> f64 {
        self.target_distance_km - self.flown_poca_km
    }
}

/// Pre-computed per-leg validation error statistics.
///
/// One entry per leg, aligned with `ValidationReport::leg_points`.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
pub struct LegValidationSummary {
    /// Maximum position error for this leg (km).
    pub max_position_error_km: f64,
    /// Mean position error for this leg (km).
    pub mean_position_error_km: f64,
    /// RMS position error for this leg (km).
    pub rms_position_error_km: f64,
    /// Maximum velocity error for this leg (km/s).
    pub max_velocity_error_km_s: f64,
    /// Number of points used in statistics.
    pub num_points: u32,
}

/// Full-physics check of the far-field transfer that leads to the perch.
///
/// Defined in rpo-core for WASM serialization. Values are populated by
/// the full-physics nyx validation pipeline.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum TransferValidation {
    /// The transfer was flown with both planned burns applied exactly.
    Flown {
        /// Planned deputy position relative to the chief at arrival (km).
        #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
        planned_position_ric_km: Vector3<f64>,
        /// Deputy position relative to the chief at arrival as flown (km).
        #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
        flown_position_ric_km: Vector3<f64>,
        /// Distance between the planned and flown positions (km).
        position_error_km: f64,
        /// Relative velocity error after the arrival burn (km/s).
        velocity_error_km_s: f64,
    },
    /// The planned arc passes too low in the atmosphere to be flown.
    NotFlown {
        /// Lowest altitude along the planned arc (km), negative below the surface.
        min_altitude_km: f64,
    },
}

/// Aggregate validation results for a mission.
///
/// Defined in rpo-core for WASM serialization. Values are populated by
/// the full-physics nyx validation pipeline.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValidationReport {
    /// Check of the far-field transfer. `None` for missions that start in
    /// proximity, or when no transfer was given to validate.
    ///
    /// Leg results do not include this error: the legs start from the planned
    /// perch, as if the arrival had been corrected.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub transfer: Option<TransferValidation>,
    /// Per-leg comparison points. A burn inside a leg has two, just before and
    /// just after it.
    pub leg_points: Vec<Vec<ValidationPoint>>,
    /// Maximum position error across all points (km)
    pub max_position_error_km: f64,
    /// Mean position error across all points (km)
    pub mean_position_error_km: f64,
    /// RMS position error across all points (km)
    pub rms_position_error_km: f64,
    /// Maximum velocity error across all points (km/s)
    pub max_velocity_error_km_s: f64,
    /// Safety metrics from analytical trajectory (from `WaypointMission.safety`)
    pub analytical_safety: Option<SafetyMetrics>,
    /// Safety metrics recomputed from nyx trajectory
    pub numerical_safety: SafetyMetrics,
    /// Chief spacecraft configuration used
    pub chief_config: SpacecraftConfig,
    /// Deputy spacecraft configuration used
    pub deputy_config: SpacecraftConfig,
    /// Eclipse validation (analytical Meeus vs ANISE ephemeris).
    /// Present when the mission includes eclipse data.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub eclipse_validation: Option<EclipseValidation>,
    /// The COLAs of the plan as flown. Empty for a plan without any.
    #[serde(skip_serializing_if = "Vec::is_empty", default)]
    pub cola_effectiveness: Vec<ColaEffectivenessEntry>,
    /// Pre-computed per-leg error statistics.
    /// One entry per leg, aligned with `leg_points`.
    #[serde(skip_serializing_if = "Vec::is_empty", default)]
    pub leg_summaries: Vec<LegValidationSummary>,
}

/// Per-sample eclipse comparison (analytical vs ANISE).
///
/// Defined in rpo-core for WASM serialization. Values are populated by
/// the full-physics nyx validation pipeline (eclipse comparison module).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EclipseValidationPoint {
    /// Time since mission start (seconds).
    pub elapsed_s: f64,
    /// Analytical eclipse percentage (0.0 = sunlit, 100.0 = umbra).
    pub analytical_eclipse_pct: f64,
    /// ANISE eclipse percentage (0.0 = sunlit, 100.0 = umbra).
    pub numerical_eclipse_pct: f64,
    /// Absolute difference in eclipse percentage.
    pub eclipse_pct_error: f64,
    /// Angular error between analytical (Meeus) and ANISE Sun directions (rad).
    pub sun_direction_error_rad: f64,
}

/// Comparison of a single eclipse interval (analytical vs ANISE).
///
/// Defined in rpo-core for WASM serialization. Values are populated by
/// the full-physics nyx validation pipeline (eclipse comparison module).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EclipseIntervalComparison {
    /// Analytical interval start epoch.
    #[serde(with = "crate::types::state::epoch_serde")]
    #[cfg_attr(feature = "wasm", tsify(type = "string"))]
    pub analytical_start: Epoch,
    /// ANISE interval start epoch.
    #[serde(with = "crate::types::state::epoch_serde")]
    #[cfg_attr(feature = "wasm", tsify(type = "string"))]
    pub numerical_start: Epoch,
    /// Entry timing error (seconds). Positive = analytical enters shadow later.
    pub entry_error_s: f64,
    /// Analytical interval end epoch.
    #[serde(with = "crate::types::state::epoch_serde")]
    #[cfg_attr(feature = "wasm", tsify(type = "string"))]
    pub analytical_end: Epoch,
    /// ANISE interval end epoch.
    #[serde(with = "crate::types::state::epoch_serde")]
    #[cfg_attr(feature = "wasm", tsify(type = "string"))]
    pub numerical_end: Epoch,
    /// Exit timing error (seconds). Positive = analytical exits shadow later.
    pub exit_error_s: f64,
    /// Duration error (seconds).
    pub duration_error_s: f64,
}

/// Aggregate eclipse validation results.
///
/// Defined in rpo-core for WASM serialization. Values are populated by
/// the full-physics nyx validation pipeline when the mission includes
/// eclipse data (`WaypointMission.eclipse`).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EclipseValidation {
    /// Per-sample eclipse comparison points.
    pub points: Vec<EclipseValidationPoint>,
    /// Per-interval timing comparison (matched analytical vs ANISE intervals).
    pub interval_comparisons: Vec<EclipseIntervalComparison>,
    /// Maximum Sun direction angular error across all points (rad).
    pub max_sun_direction_error_rad: f64,
    /// Mean Sun direction angular error (rad).
    pub mean_sun_direction_error_rad: f64,
    /// Maximum eclipse entry/exit timing error (seconds).
    pub max_timing_error_s: f64,
    /// Mean absolute eclipse entry/exit timing error (seconds).
    pub mean_timing_error_s: f64,
    /// Number of analytical intervals.
    pub analytical_interval_count: usize,
    /// Number of ANISE intervals.
    pub numerical_interval_count: usize,
    /// Number of matched interval pairs.
    pub matched_interval_count: usize,
    /// Number of unmatched intervals (present in one but not the other).
    pub unmatched_interval_count: usize,
}
