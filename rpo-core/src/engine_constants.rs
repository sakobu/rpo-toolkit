//! Engine policy constants exposed across the Rust↔WASM boundary.
//!
//! Frontend callers consume [`engine_constants`] (via the `rpo-wasm`
//! re-export) instead of mirroring physical constants and policy
//! thresholds in TypeScript. This keeps `rpo-core` as the single source
//! of truth for values that are physics-grounded (Earth radius) or
//! algorithm-policy-grounded (the ROE linearization bound).
//!
//! Add a field here when a frontend mirror would otherwise need to be
//! hand-maintained. Do **not** add display/UI constants — those belong
//! in the frontend.

use serde::{Deserialize, Serialize};

use crate::constants::{DEFAULT_COLA_BUDGET_KM_S, R_EARTH};
use crate::mission::config::ROE_THRESHOLD_DEFAULT;
use crate::mission::formation::{LINEARIZATION_PERTURBATION_BOUND, VBAR_RBAR_PERTURBATION_RATIO};
use crate::propagation::covariance::types::{ManeuverUncertainty, NavigationAccuracy};

/// Policy and physics constants the frontend reads via WASM rather than
/// mirroring in TypeScript.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct EngineConstants {
    /// Dimensionless ROE perturbation norm bound for linearization validity
    /// (D'Amico §2.3.4). Source: [`LINEARIZATION_PERTURBATION_BOUND`].
    pub linearization_perturbation_bound: f64,
    /// Worst-case ratio of perturbation norm to dimensionless `d_min` for a
    /// V-bar/R-bar parallel perch without e/i vectors. Frontend uses this to
    /// derive the achievable separation cap
    /// `min_separation_km ≤ a · linearization_perturbation_bound
    /// / vbar_rbar_perturbation_ratio`. Source:
    /// [`VBAR_RBAR_PERTURBATION_RATIO`].
    pub vbar_rbar_perturbation_ratio: f64,
    /// WGS-84 equatorial radius (km). Source: [`R_EARTH`].
    pub earth_radius_km: f64,
    /// Recommended default δr/r threshold for proximity classification
    /// (dimensionless). Source: [`ROE_THRESHOLD_DEFAULT`].
    pub roe_threshold_default: f64,
    /// Default collision avoidance delta-v budget (km/s). Source:
    /// [`DEFAULT_COLA_BUDGET_KM_S`].
    pub cola_budget_default_km_s: f64,
    /// Default 1-sigma navigation accuracy for covariance propagation.
    pub navigation_accuracy_default: NavigationAccuracy,
    /// Default 1-sigma maneuver execution error for covariance propagation.
    pub maneuver_uncertainty_default: ManeuverUncertainty,
}

/// Snapshot the engine policy/physics constants exposed to the frontend.
#[must_use]
pub fn engine_constants() -> EngineConstants {
    EngineConstants {
        linearization_perturbation_bound: LINEARIZATION_PERTURBATION_BOUND,
        vbar_rbar_perturbation_ratio: VBAR_RBAR_PERTURBATION_RATIO,
        earth_radius_km: R_EARTH,
        roe_threshold_default: ROE_THRESHOLD_DEFAULT,
        cola_budget_default_km_s: DEFAULT_COLA_BUDGET_KM_S,
        navigation_accuracy_default: NavigationAccuracy::default(),
        maneuver_uncertainty_default: ManeuverUncertainty::default(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn engine_constants_match_canonical_sources() {
        let c = engine_constants();
        assert!(
            (c.linearization_perturbation_bound - LINEARIZATION_PERTURBATION_BOUND).abs()
                < f64::EPSILON,
        );
        assert!(
            (c.vbar_rbar_perturbation_ratio - VBAR_RBAR_PERTURBATION_RATIO).abs()
                < f64::EPSILON,
        );
        assert!((c.earth_radius_km - R_EARTH).abs() < f64::EPSILON);
        assert!((c.roe_threshold_default - ROE_THRESHOLD_DEFAULT).abs() < f64::EPSILON);
        assert!((c.cola_budget_default_km_s - DEFAULT_COLA_BUDGET_KM_S).abs() < f64::EPSILON);
    }
}
