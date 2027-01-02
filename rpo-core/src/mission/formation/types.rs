//! Types for formation design: configuration, perch and arrival designs, transit safety.

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::constants::SECONDS_PER_DAY;
use crate::mission::safety::EiSeparation;
use crate::types::QuasiNonsingularROE;

use super::FormationDesignError;

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

/// Coast that a formation has to stay safe over when none is given (s). One
/// day, the time in which an operator can be expected to notice a silent
/// spacecraft and act.
pub const DEFAULT_COAST_S: f64 = SECONDS_PER_DAY;

/// Serde needs a function for a default.
fn default_coast_s() -> f64 {
    DEFAULT_COAST_S
}

/// Passive safety requirements for formation design.
///
/// No `Default` — every construction site must specify a positive
/// `min_separation_km`, a coast and an explicit alignment. The "no requirements requested" state is modeled by the
/// [`PerchDesign::Nominal`] variant rather than a zero-valued
/// sentinel of this struct.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SafetyRequirements {
    /// Minimum R/C separation (km) — maps to `d_min` in D'Amico Eq. 2.24.
    pub min_separation_km: f64,
    /// Time without burns over which the separation has to hold (s). One day by
    /// default. Zero asks for the separation at the start only.
    #[serde(default = "default_coast_s")]
    pub coast_s: f64,
    /// Preferred e/i alignment strategy.
    #[serde(default)]
    pub alignment: EiAlignment,
}

/// E/I vector alignment strategy for formation design.
///
/// Controls how the eccentricity vector is oriented relative to the
/// inclination vector in a passively safe design. Both `Parallel` and `AntiParallel`
/// maximize the passive safety metric (D'Amico Eq. 2.23).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum EiAlignment {
    /// Parallel e/i vectors (φ = θ). Maximizes passive safety.
    #[default]
    Parallel,
    /// Anti-parallel e/i vectors (φ = θ + π). Also maximizes passive safety.
    AntiParallel,
    /// Auto-select whichever alignment requires the smallest perturbation.
    Auto,
}

/// The e/i vector alignment that was applied, after [`EiAlignment::Auto`] has
/// been decided.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AppliedEiAlignment {
    /// Parallel e/i vectors.
    Parallel,
    /// Anti-parallel e/i vectors.
    AntiParallel,
}

impl From<AppliedEiAlignment> for EiAlignment {
    fn from(alignment: AppliedEiAlignment) -> Self {
        match alignment {
            AppliedEiAlignment::Parallel => Self::Parallel,
            AppliedEiAlignment::AntiParallel => Self::AntiParallel,
        }
    }
}

// ---------------------------------------------------------------------------
// Perch and arrival designs
// ---------------------------------------------------------------------------

/// What the plan gives at a waypoint, which sets the nominal arrival that a
/// [`PassivelySafeArrival`] is compared with.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ArrivalConstraint {
    /// Only the position is given. The nominal arrival is the smallest ROE at it.
    PositionOnly,
    /// Position and velocity are given, which determines the nominal arrival. It is kept
    /// if it is safe already, otherwise the safe ROE is a proposal that
    /// needs another velocity.
    VelocityConstrained,
}

/// Arrival at a waypoint that keeps the required separation over the required
/// coast without burns, by e/i separation.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PassivelySafeArrival {
    /// The passively safe ROE target.
    pub roe: QuasiNonsingularROE,
    /// The ROE of the nominal arrival, see [`ArrivalConstraint`].
    pub nominal_roe: QuasiNonsingularROE,
    /// RIC position, the one that was asked for. Both ROE are at it.
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub position_ric_km: Vector3<f64>,
    /// E/I separation of the safe arrival at the waypoint.
    pub safe_ei: EiSeparation,
    /// E/I separation of the nominal arrival at the waypoint.
    pub nominal_ei: EiSeparation,
    /// Smallest separation of the safe arrival over the required coast (km).
    pub safe_coast_min_separation_km: f64,
    /// Smallest separation of the nominal arrival over the required coast (km).
    pub nominal_coast_min_separation_km: f64,
    /// Euclidean norm of the change from the nominal arrival (dimensionless ROE).
    pub perturbation_norm: f64,
    /// What the plan gives at the waypoint.
    pub constraint: ArrivalConstraint,
    /// The e/i alignment that was resolved and applied.
    /// When `SafetyRequirements::alignment` is `Auto`, this reports which
    /// concrete alignment (`Parallel` or `AntiParallel`) was selected.
    /// Resolved once at perch, propagated to all downstream waypoints.
    pub resolved_alignment: AppliedEiAlignment,
}

/// Outcome of looking for a passively safe arrival at one waypoint.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum ArrivalDesign {
    /// There is one, possibly the planned arrival itself.
    Available(PassivelySafeArrival),
    /// There is none.
    Unavailable {
        /// Human-readable cause.
        reason: String,
    },
}

impl ArrivalDesign {
    /// The safe arrival, if there is one.
    #[must_use]
    pub const fn available(&self) -> Option<&PassivelySafeArrival> {
        match self {
            Self::Available(arrival) => Some(arrival),
            Self::Unavailable { .. } => None,
        }
    }
}

impl From<Result<PassivelySafeArrival, FormationDesignError>> for ArrivalDesign {
    fn from(result: Result<PassivelySafeArrival, FormationDesignError>) -> Self {
        result.map_or_else(|error| Self::Unavailable { reason: error.to_string() }, Self::Available)
    }
}

/// Perch that keeps the required separation over the required coast without
/// burns, by e/i separation.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PassivelySafePerch {
    /// ROE of the nominal perch, the one that was asked for.
    pub nominal_roe: QuasiNonsingularROE,
    /// ROE of the passively safe perch.
    pub roe: QuasiNonsingularROE,
    /// E-vector magnitude (km, dimensional = a * |δe|).
    pub de_magnitude_km: f64,
    /// I-vector magnitude (km, dimensional = a * |δi|).
    pub di_magnitude_km: f64,
    /// Smallest R/C separation over the required coast (km).
    pub min_rc_separation_km: f64,
    /// Which alignment was applied.
    pub alignment: AppliedEiAlignment,
}

/// Outcome of designing the perch — what the engine suggests to the caller.
///
/// One of three:
/// - [`Self::PassivelySafe`]: requirements were supplied and can be met;
///   carries the safe perch and the requirements that produced
///   it (with `EiAlignment::Auto` already resolved to a concrete alignment).
/// - [`Self::Nominal`]: no requirements were supplied; carries the
///   ROE of the perch that was asked for, so callers can render it
///   without nullable plumbing.
/// - [`Self::ProximityStart`]: the deputy is already in proximity, so no
///   transfer ends at a perch and there is none to design.
///
/// Design errors propagate as [`super::FormationDesignError`] up
/// the call chain rather than being smuggled into a third "fallback"
/// variant.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum PerchDesign {
    /// The requirements can be met — the safe ROE replaces the nominal
    /// perch as the departure state on accept.
    PassivelySafe {
        /// Safe perch geometry (e/i vectors aligned to maximize passive safety).
        safe_perch: PassivelySafePerch,
        /// Requirements that produced this design. `alignment` reflects
        /// the resolved choice (`Auto` will be `Parallel` or `AntiParallel`).
        requirements: SafetyRequirements,
    },
    /// No requirements requested — the nominal perch stays.
    Nominal {
        /// Nominal perch ROE (unchanged from `transfer.plan.perch_roe`).
        perch_roe: QuasiNonsingularROE,
    },
    /// The mission starts at the deputy's own state, which no design can change.
    ProximityStart,
}

impl PerchDesign {
    /// Resolved requirements of a passively safe perch.
    ///
    /// Returns `Some` only for [`Self::PassivelySafe`]; the requirements'
    /// `alignment` is the concrete choice made in the design (so a
    /// caller that requested `Auto` sees `Parallel` / `AntiParallel`
    /// here). Returns `None` otherwise — callers that need
    /// requirements then must source them elsewhere
    /// (e.g., `MissionInput::safety_requirements`).
    #[must_use]
    pub const fn resolved_requirements(&self) -> Option<&SafetyRequirements> {
        match self {
            Self::PassivelySafe { requirements, .. } => Some(requirements),
            Self::Nominal { .. } | Self::ProximityStart => None,
        }
    }
}

// ---------------------------------------------------------------------------
// Transit safety
// ---------------------------------------------------------------------------

/// Single sample in the e/i separation profile.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EiSample {
    /// Elapsed time from leg departure (seconds).
    pub elapsed_s: f64,
    /// E/I separation at this point (km).
    pub ei_separation_km: f64,
    /// E/I phase angle at this point (rad).
    pub phase_angle_rad: f64,
}

/// E/I separation profile along a coast arc.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TransitSafetyReport {
    /// Minimum e/i separation across the arc (km).
    pub min_ei_separation_km: f64,
    /// Elapsed time at minimum (seconds from leg departure).
    pub min_elapsed_s: f64,
    /// E/I phase angle at minimum (rad). 0 = parallel, π/2 = orthogonal.
    pub min_phase_angle_rad: f64,
    /// Whether the arc satisfies the safety requirement.
    pub satisfies_requirement: bool,
    /// The threshold used for `satisfies_requirement` (km). Makes the report self-documenting.
    pub threshold_km: f64,
    /// Per-sample e/i separation profile.
    pub profile: Vec<EiSample>,
}

// ---------------------------------------------------------------------------
// Mission-level report
// ---------------------------------------------------------------------------

/// Formation design report for a complete mission.
///
/// The `waypoints` and `transit_safety` vectors are indexed by leg — each
/// element corresponds to the leg at the same index.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FormationDesignReport {
    /// Perch design outcome.
    pub perch: PerchDesign,
    /// Passively safe arrival per waypoint (advisory), indexed by leg.
    pub waypoints: Vec<ArrivalDesign>,
    /// Per-leg transit safety profiles, indexed by leg.
    /// `None` if assessment failed for that leg.
    pub transit_safety: Vec<Option<TransitSafetyReport>>,
    /// Mission-wide minimum e/i separation (km).
    /// `None` when no transit assessments succeeded.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mission_min_ei_separation_km: Option<f64>,
}
