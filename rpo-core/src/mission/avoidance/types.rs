//! COLA type definitions, error types, and named constants.
//!
//! All constants that control solver behavior (tolerances, iteration limits,
//! singularity guards) are defined here with named identifiers and physical
//! justification, per the crate tolerance policy.

use hifitime::Epoch;
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::elements::keplerian_conversions::ConversionError;
use crate::propagation::propagator::PropagationError;

// ---------------------------------------------------------------------------
// Named tolerances
// ---------------------------------------------------------------------------

/// How far short of the target distance an avoidance burn may end (km).
/// Scaling closes in on the target from below, so it needs some slack. 1 m is
/// small next to any keep-out distance.
pub(super) const COLA_NEWTON_TOL_KM: f64 = 0.001;

/// Refinement scales toward this multiple of the target distance. Near the
/// target the distance ratio is almost 1, and scaling by it alone runs out of
/// iterations while a slightly larger burn would do.
pub(super) const COLA_AIM_FACTOR: f64 = 1.05;

/// Maximum Newton iterations for distance-ratio refinement.
/// 20 iterations handles nonlinear distance response with margin.
pub(super) const COLA_MAX_ITERATIONS: usize = 20;

/// Minimum ROE e/i vector magnitude for singularity avoidance.
/// Below this, the correction direction is undefined (degenerate geometry).
pub(super) const COLA_MIN_ROE_MAGNITUDE: f64 = 1e-10;

/// |R| / |C| dominance ratio for correction classification.
/// When the radial/in-track (eccentricity) component exceeds the cross-track
/// (inclination) component by this factor, in-plane correction is preferred.
///
/// **Classification heuristic**, not a physics-derived threshold. A 2× factor
/// is conservative: it ensures the axis ranking is stable against small
/// numerical noise in the B-matrix (D'Amico Eq. 2.38/2.44), so round-trip
/// classification won't toggle on a conjunction's sub-meter position
/// uncertainty.
pub(super) const COLA_DOMINANCE_RATIO: f64 = 2.0;

/// Angle below which a burn location counts as already reached (rad).
/// Wrapping accumulates O(1e-15) rad; 1e-9 rad is about a microsecond in LEO.
pub(super) const COLA_LOCATION_TOL_RAD: f64 = 1e-9;

// ---------------------------------------------------------------------------
// Public types
// ---------------------------------------------------------------------------

/// Configuration for collision avoidance maneuver design.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ColaConfig {
    /// Target POCA distance after avoidance (km).
    pub target_distance_km: f64,
    /// Maximum available delta-v budget (km/s).
    pub max_dv_km_s: f64,
}

/// Classification of the avoidance correction type.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum CorrectionType {
    /// Eccentricity vector change only (D'Amico Eq. 2.41). No delta-a change — no drift.
    InPlane,
    /// Inclination vector change only (D'Amico Eq. 2.53).
    CrossTrack,
    /// Combined e + i correction with Newton refinement.
    Combined,
}

/// Avoidance maneuver result from COLA computation.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AvoidanceManeuver {
    /// Epoch of avoidance burn.
    #[serde(with = "crate::types::state::epoch_serde")]
    #[cfg_attr(feature = "wasm", tsify(type = "string"))]
    pub epoch: Epoch,
    /// Delta-v in RIC frame (km/s).
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub dv_ric_km_s: Vector3<f64>,
    /// Mean argument of latitude at burn (rad).
    pub maneuver_location_rad: f64,
    /// Closest distance on the rest of the leg after the burn (km), verified by
    /// re-propagation. The burn comes before every pass that was too close.
    pub post_avoidance_poca_km: f64,
    /// Total fuel cost (km/s).
    pub fuel_cost_km_s: f64,
    /// Which correction type was applied.
    pub correction_type: CorrectionType,
    /// Leg index within the mission.
    pub leg_index: usize,
}

/// Errors from collision avoidance computation.
#[derive(Debug, Clone, thiserror::Error)]
pub enum AvoidanceError {
    /// POCA already satisfies the threshold; no avoidance needed.
    #[error("POCA distance {poca_km:.6} km already exceeds threshold {threshold_km:.6} km")]
    NoPocaViolation {
        /// Current POCA distance (km).
        poca_km: f64,
        /// Required threshold distance (km).
        threshold_km: f64,
    },
    /// Required delta-v exceeds the available budget.
    #[error("required delta-v {required_km_s:.6e} km/s exceeds budget {budget_km_s:.6e} km/s")]
    ExceedsBudget {
        /// Required delta-v magnitude (km/s).
        required_km_s: f64,
        /// Available budget (km/s).
        budget_km_s: f64,
    },
    /// Scaling the burn did not reach the target distance. Either it needs more
    /// iterations or no burn at this location can reach it.
    #[error(
        "burn still {:.1} m short of the target distance after {iterations} tries",
        residual_km * 1000.0
    )]
    NoConvergence {
        /// Number of iterations attempted.
        iterations: usize,
        /// Final residual distance (km).
        residual_km: f64,
    },
    /// The deputy is inside the target distance, or past the pass, before any
    /// effective burn location comes up.
    #[error("no burn location comes up in time for the pass at {first_pass_s:.0} s into the leg")]
    NoBurnOpportunity {
        /// Time of the first violating pass, from leg departure (s).
        first_pass_s: f64,
    },
    /// The leg starts inside the target distance, which no burn on it can change.
    #[error("the leg starts {:.1} m from the chief, inside the target distance", distance_km * 1000.0)]
    StartsTooClose {
        /// Distance at the start of the leg (km).
        distance_km: f64,
    },
    /// ROE geometry is too small for meaningful correction direction.
    #[error("degenerate ROE geometry: |de| = {de_mag:.6e}, |di| = {di_mag:.6e}")]
    DegenerateGeometry {
        /// Eccentricity vector magnitude (dimensionless).
        de_mag: f64,
        /// Inclination vector magnitude (dimensionless).
        di_mag: f64,
    },
    /// Underlying propagation failed.
    #[error(transparent)]
    PropagationFailure(#[from] PropagationError),
    /// GVE maneuver application failed.
    #[error(transparent)]
    GveFailure(#[from] ConversionError),
}
