//! Canonical pipeline types: input, output, and intermediate results.
//!
//! [`MissionInput`] contains analytical mission fields shared with WASM.
//! [`PipelineInput`] extends it with nyx-specific fields (Lambert,
//! classification, spacecraft, Monte Carlo) for CLI and API use.

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use super::errors::SafetyAnalysisError;
use crate::mission::cola_assessment::{SecondaryViolation, SkippedLeg, UnverifiedBurn};
use crate::mission::avoidance::{AvoidanceManeuver, ColaConfig};
use crate::mission::closest_approach::ClosestApproach;
use crate::mission::config::{MissionConfig, ProximityConfig};
use crate::mission::formation::{
    EnrichmentSuggestion, FormationDesignReport, SafetyRequirements,
};
use crate::mission::free_drift::FreeDriftAnalysis;
use crate::mission::monte_carlo::{MonteCarloConfig, MonteCarloReport};
use crate::mission::types::{MissionPhase, MissionPlan, PerchGeometry, WaypointMission};
use crate::types::QuasiNonsingularROE;
use crate::propagation::covariance::types::{
    ManeuverUncertainty, MissionCovarianceReport, NavigationAccuracy,
};
use crate::propagation::lambert::{LambertConfig, LambertTransfer};
use crate::propagation::differential_drag::DragConfig;
use crate::types::{SpacecraftConfig, StateVector, TransferEclipseData};

// ---- Defaults ----

/// Default V-bar hold distance for Lambert → proximity handoff (km).
pub const DEFAULT_PERCH_ALONG_TRACK_KM: f64 = 5.0;

/// Default Lambert transfer time-of-flight (seconds, = 1 hour).
pub const DEFAULT_LAMBERT_TOF_S: f64 = 3600.0;

/// Default perch geometry: V-bar hold at [`DEFAULT_PERCH_ALONG_TRACK_KM`] km.
#[must_use]
pub fn default_perch() -> PerchGeometry {
    PerchGeometry::VBar {
        along_track_km: DEFAULT_PERCH_ALONG_TRACK_KM,
    }
}

/// Default Lambert time-of-flight ([`DEFAULT_LAMBERT_TOF_S`] seconds).
fn default_lambert_tof_s() -> f64 {
    DEFAULT_LAMBERT_TOF_S
}

// ---- PropagatorChoice ----

/// User-facing propagator selection.
///
/// Serializes as `"j2"` or `{ "j2_drag": { "drag": { ... } } }`.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum PropagatorChoice {
    /// J2-perturbed analytical propagation (no drag).
    #[default]
    J2,
    /// J2 + differential drag analytical propagation.
    J2Drag {
        /// Differential drag rates.
        drag: DragConfig,
    },
}

// ---- SpacecraftChoice ----

/// User-facing spacecraft configuration selection.
///
/// Serializes as `"cubesat_6u"`, `"servicer_500kg"`, or
/// `{ "custom": { "dry_mass_kg": ..., ... } }`.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub enum SpacecraftChoice {
    /// Typical 6U cubesat: 12 kg, 0.06 m² cross-section.
    #[serde(rename = "cubesat_6u")]
    Cubesat6U,
    /// Typical 500 kg servicer spacecraft.
    #[default]
    #[serde(rename = "servicer_500kg")]
    Servicer500Kg,
    /// Custom spacecraft physical properties.
    #[serde(rename = "custom")]
    Custom(SpacecraftConfig),
}

impl SpacecraftChoice {
    /// Resolve to a concrete [`SpacecraftConfig`].
    #[must_use]
    pub fn resolve(self) -> SpacecraftConfig {
        match self {
            Self::Cubesat6U => SpacecraftConfig::CUBESAT_6U,
            Self::Servicer500Kg => SpacecraftConfig::SERVICER_500KG,
            Self::Custom(config) => config,
        }
    }
}

// ---- WaypointInput ----

/// Waypoint target from user input (array-based for JSON ergonomics).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WaypointInput {
    /// RIC position target \[R, I, C\] in km.
    pub position_ric_km: [f64; 3],
    /// RIC velocity target \[R, I, C\] in km/s. `None` = unspecified:
    /// targeting derives the minimum-norm arrival velocity; enrichment
    /// interprets as 3-DOF freedom. Use `[0, 0, 0]` for a hold.
    #[serde(default)]
    pub velocity_ric_km_s: Option<[f64; 3]>,
    /// Time-of-flight hint (seconds). If None, solver optimizes TOF.
    #[serde(default)]
    pub tof_s: Option<f64>,
    /// Human-readable label for display.
    #[serde(default)]
    pub label: Option<String>,
}

// ---- MissionInput ----

/// Mission input — fields consumed by the analytical mission pipeline.
///
/// This is the type accepted by WASM-exported mission functions and by core
/// pipeline functions that do not require nyx-specific configuration. For
/// the full CLI/API input (which adds Lambert, classification, spacecraft,
/// and Monte Carlo fields), see [`PipelineInput`].
///
/// # Design rationale
///
/// Extracted from `PipelineInput` so that WASM-exported functions accept
/// only the fields they need, without pulling in nyx-dependent types
/// (see Codebase § Crate Boundary Rules).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MissionInput {
    /// Chief spacecraft ECI state.
    pub chief: StateVector,
    /// Deputy spacecraft ECI state.
    pub deputy: StateVector,
    /// Waypoint targets in RIC frame.
    pub waypoints: Vec<WaypointInput>,
    /// Solver configuration (targeting, TOF optimization, safety).
    #[serde(default)]
    pub config: MissionConfig,
    /// Propagator selection: J2 or J2+Drag.
    #[serde(default)]
    pub propagator: PropagatorChoice,
    /// Perch geometry for Lambert → proximity handoff (default: V-bar 5 km).
    #[serde(default = "default_perch")]
    pub perch: PerchGeometry,
    /// Collision avoidance (COLA) configuration.
    #[serde(default)]
    pub cola: Option<ColaConfig>,
    /// Navigation accuracy for covariance propagation.
    #[serde(default)]
    pub navigation_accuracy: Option<NavigationAccuracy>,
    /// Maneuver execution uncertainty for covariance propagation.
    #[serde(default)]
    pub maneuver_uncertainty: Option<ManeuverUncertainty>,
    /// Safety requirements for formation design enrichment.
    /// When `Some`, the perch that the transfer ends at is enriched with safe e/i
    /// vectors before targeting (enforced), and waypoint enrichment + transit safety
    /// are computed (advisory). A mission that starts in proximity has no perch, so
    /// only the advisory part applies.
    #[serde(default)]
    pub safety_requirements: Option<SafetyRequirements>,
}

// ---- PipelineInput ----

/// Full pipeline input for CLI and API — extends [`MissionInput`] with
/// nyx-specific fields (Lambert, classification, spacecraft, Monte Carlo).
///
/// JSON shape is flat (via `#[serde(flatten)]`), so existing CLI JSON files
/// and API payloads are unaffected.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PipelineInput {
    /// Mission-level fields (shared with WASM).
    #[serde(flatten)]
    pub base: MissionInput,
    /// Lambert transfer time-of-flight (seconds, default: 3600).
    #[serde(default = "default_lambert_tof_s")]
    pub lambert_tof_s: f64,
    /// Lambert solver configuration (direction, revolutions).
    #[serde(default)]
    pub lambert_config: LambertConfig,
    /// Classification threshold configuration.
    #[serde(default)]
    pub proximity: ProximityConfig,
    /// Chief spacecraft selection: preset or custom (required for validate/mc/drag).
    #[serde(default)]
    pub chief_config: Option<SpacecraftChoice>,
    /// Deputy spacecraft selection: preset or custom (required for validate/mc/drag).
    #[serde(default)]
    pub deputy_config: Option<SpacecraftChoice>,
    /// Monte Carlo configuration (required for MC only).
    #[serde(default)]
    pub monte_carlo: Option<MonteCarloConfig>,
}

/// Minimal input required to classify separation and compute transfer handoff.
///
/// This keeps the transfer boundary explicit and decoupled from mission-wide
/// fields used by waypoint targeting, covariance, or Monte Carlo execution.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TransferComputationInput {
    /// Chief spacecraft ECI state.
    pub chief: StateVector,
    /// Deputy spacecraft ECI state.
    pub deputy: StateVector,
    /// Perch geometry for Lambert -> proximity handoff.
    pub perch: PerchGeometry,
    /// Classification threshold configuration.
    pub proximity: ProximityConfig,
    /// Lambert transfer time-of-flight (seconds).
    pub lambert_tof_s: f64,
    /// Lambert solver configuration (direction, revolutions).
    pub lambert_config: LambertConfig,
}

impl From<&PipelineInput> for TransferComputationInput {
    fn from(input: &PipelineInput) -> Self {
        Self {
            chief: input.base.chief,
            deputy: input.base.deputy,
            perch: input.base.perch.clone(),
            proximity: input.proximity,
            lambert_tof_s: input.lambert_tof_s,
            lambert_config: input.lambert_config.clone(),
        }
    }
}

// ---- PlanVariant ----

/// Identifies which plan variant the client wants active.
///
/// After `set_waypoints`, both a baseline (unenriched) and an enriched plan
/// may be available. `PlanVariant` selects which is active for downstream
/// operations (validation, Monte Carlo, COLA, etc.).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PlanVariant {
    /// Unenriched geometric perch targeting.
    Baseline,
    /// Enriched perch targeting with safe e/i vectors.
    Enriched,
}

impl Default for PlanVariant {
    fn default() -> Self {
        Self::Baseline
    }
}

// ---- TransferResult ----

/// Intermediate result from classification + Lambert + perch state computation.
///
/// Computed before waypoint targeting so that callers can optionally
/// extract differential drag rates from the perch states. On the server,
/// produced by the nyx Lambert pipeline; WASM clients may construct this
/// from client-side proximity classification.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TransferResult {
    /// Mission plan (phase classification, Lambert transfer, perch ROE).
    pub plan: MissionPlan,
    /// Chief ECI state at transfer arrival, propagated with J2 (or original if
    /// proximity).
    pub perch_chief: StateVector,
    /// Deputy ECI state at perch (or original if proximity).
    pub perch_deputy: StateVector,
    /// Epoch at Lambert arrival.
    #[serde(with = "crate::types::state::epoch_serde")]
    #[cfg_attr(feature = "wasm", tsify(type = "string"))]
    pub arrival_epoch: hifitime::Epoch,
    /// Lambert Δv magnitude (0.0 if proximity).
    pub lambert_dv_km_s: f64,
    /// Densified ECI positions along the transfer arc, under the same gravity
    /// model as the transfer itself (km).
    ///
    /// Populated by [`crate::pipeline::compute_transfer`]. Length is exactly
    /// [`crate::constants::LAMBERT_ARC_SAMPLES`] for far-field plans (from
    /// departure to arrival, covering every revolution flown) and empty for proximity plans or when arc densification fails — see
    /// [`Self::arc_sampling_error`] to distinguish the two empty cases.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number][]"))]
    pub arc_samples_eci_km: Vec<Vector3<f64>>,
    /// Typed diagnostic populated when arc densification failed (e.g. a
    /// hyperbolic transfer arc from a contrived geometry). `None` for
    /// successful densification or proximity plans. Serialized as the
    /// `Display` string at the WASM boundary so the frontend can render it
    /// without knowing the variant tags.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[serde(with = "arc_error_serde")]
    #[cfg_attr(feature = "wasm", tsify(type = "string | null"))]
    pub arc_sampling_error: Option<crate::pipeline::transfer::ArcDensificationError>,
}

/// `serde` adapter for [`crate::pipeline::transfer::ArcDensificationError`].
///
/// The error type carries structured fields (typed `From` impls in
/// [`crate::pipeline::transfer::ArcDensificationError`]) but the wire shape
/// is just the `Display` string — keeps the frontend's `transferResultSchema`
/// trivial (`z.string().nullable()`) while the Rust API surfaces the typed
/// variant.
mod arc_error_serde {
    use crate::pipeline::transfer::ArcDensificationError;
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    // serde's `serialize_with` ABI demands `&Option<T>`; the canonical
    // `Option<&T>` signature isn't accepted.
    #[allow(clippy::ref_option)]
    pub fn serialize<S: Serializer>(
        value: &Option<ArcDensificationError>,
        s: S,
    ) -> Result<S::Ok, S::Error> {
        value.as_ref().map(ToString::to_string).serialize(s)
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(
        d: D,
    ) -> Result<Option<ArcDensificationError>, D::Error> {
        // `arc_sampling_error` is best-effort diagnostic; on the deserialize
        // side we discard the typed structure (the original variant is not
        // recoverable from a string) and store `None`. The frontend never
        // round-trips this field through the serializer, and Rust callers
        // that need the typed variant should consume the value before
        // serialization.
        let _: Option<String> = Option::deserialize(d)?;
        Ok(None)
    }
}

// ---- PipelineOutput ----

/// Canonical mission output — single source of truth for CLI and API.
///
/// Replaces the CLI's `MissionOutput` and the API's `MissionResultPayload`.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PipelineOutput {
    /// Classification result.
    pub phase: MissionPhase,
    /// Lambert transfer (None if proximity).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub transfer: Option<LambertTransfer>,
    /// Eclipse data along Lambert transfer arc.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub transfer_eclipse: Option<TransferEclipseData>,
    /// ROE that waypoint planning starts from: the perch that the transfer ends
    /// at (enriched if [`Self::starts_at_enriched_perch`]), or the deputy's own
    /// ROE for a mission that starts in proximity.
    pub perch_roe: QuasiNonsingularROE,
    /// Waypoint mission result.
    pub mission: WaypointMission,
    /// Total Δv of transfer and waypoints (km/s), burns at the same epoch
    /// combined, see [`crate::pipeline::plan_total_dv_km_s`].
    pub total_dv_km_s: f64,
    /// Combined Lambert + waypoint duration.
    pub total_duration_s: f64,
    /// Auto-derived drag config (if auto-drag was used).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub auto_drag_config: Option<DragConfig>,
    /// Covariance propagation report.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub covariance: Option<MissionCovarianceReport>,
    /// Monte Carlo report (included only when MC is run through pipeline).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub monte_carlo: Option<MonteCarloReport>,
    /// Safety analysis: free-drift, POCA, COLA (computed once, nested under `safety`).
    pub safety: SafetyAnalysis,
    /// Formation design report (perch enrichment, waypoint advisory, transit safety).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub formation_design: Option<FormationDesignReport>,
}

impl PipelineOutput {
    /// True if the transfer ends at a perch designed for passive separation.
    #[must_use]
    pub const fn starts_at_enriched_perch(&self) -> bool {
        matches!(
            self.formation_design,
            Some(FormationDesignReport { perch: EnrichmentSuggestion::Enriched { .. }, .. })
        )
    }
}

/// Complete safety analysis: free-drift, POCA, COLA.
///
/// Computed once, consumed by both validation (for COLA injection) and
/// `build_output` (for report assembly). Nested under `safety` in
/// [`PipelineOutput`].
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafetyAnalysis {
    /// Free-drift (abort-case) analysis per leg.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub free_drift: Option<Vec<FreeDriftAnalysis>>,
    /// Refined closest-approach points per leg (outer Vec = legs, inner = POCAs).
    /// Auto-computed when safety is enabled; empty inner Vec for diverging legs.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub poca: Option<Vec<Vec<ClosestApproach>>>,
    /// Refined closest-approach points for free-drift trajectories per leg.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub free_drift_poca: Option<Vec<Vec<ClosestApproach>>>,
    /// Collision avoidance maneuvers computed for legs with POCA violations.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cola: Option<Vec<AvoidanceManeuver>>,
    /// Secondary conjunction warnings from post-avoidance multi-leg verification.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub secondary_conjunctions: Option<Vec<SecondaryViolation>>,
    /// Legs where COLA was attempted but failed (budget exceeded, degenerate geometry, etc.).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cola_skipped: Option<Vec<SkippedLeg>>,
    /// Avoidance burns whose later legs could not all be checked.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cola_unverified: Option<Vec<UnverifiedBurn>>,
    /// Checks that were requested but could not be completed, so their results
    /// are absent above. Without `poca`, `cola` is absent too. Empty when every
    /// requested check ran.
    pub failures: Vec<SafetyCheckFailure>,
}

/// A safety check that runs on every leg of a planned mission.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SafetyCheck {
    /// Safety if a departure burn is skipped, [`SafetyAnalysis::free_drift`].
    FreeDrift,
    /// Closest approaches of the planned path, [`SafetyAnalysis::poca`].
    ClosestApproach,
    /// Closest approaches if a departure burn is skipped,
    /// [`SafetyAnalysis::free_drift_poca`].
    FreeDriftClosestApproach,
}

/// Why a safety check has no result.
///
/// The serializable form of [`SafetyAnalysisError`], whose sources do not derive
/// `Serialize`.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafetyCheckFailure {
    /// The check that failed.
    pub check: SafetyCheck,
    /// Leg on which it failed, counted from zero.
    pub leg_index: usize,
    /// Human-readable cause, without the check and the leg.
    pub error_message: String,
}

impl From<SafetyAnalysisError> for SafetyCheckFailure {
    fn from(error: SafetyAnalysisError) -> Self {
        let (check, leg_index, error_message) = match error {
            SafetyAnalysisError::FreeDrift { leg_index, source } => {
                (SafetyCheck::FreeDrift, leg_index, source.to_string())
            }
            SafetyAnalysisError::ClosestApproach { leg_index, source } => {
                (SafetyCheck::ClosestApproach, leg_index, source.to_string())
            }
            SafetyAnalysisError::FreeDriftClosestApproach { leg_index, source } => {
                (SafetyCheck::FreeDriftClosestApproach, leg_index, source.to_string())
            }
        };
        Self { check, leg_index, error_message }
    }
}
