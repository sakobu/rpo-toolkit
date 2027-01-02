//! Mission configuration types: targeting, TOF optimization, and safety.

use serde::{Deserialize, Serialize};

/// Recommended δr/r threshold for proximity classification (dimensionless).
///
/// A policy of this crate, not a published value: D'Amico §2.3.4 validates the
/// linear model only up to δr/r of about 0.0003. Legs and burns are planned with
/// exact maps and do not need a small separation. A leg of 0.8 orbits from this
/// limit stays within 5 m of numerical J2 propagation (test
/// `leg_from_the_proximity_limit_is_flown_as_planned`). What does need a small
/// separation is formation design and covariance, which are linear in it: at
/// 0.005 the terms they drop are about 2.5×10⁻⁵ of the orbit radius, or 170 m in
/// LEO.
///
/// The threshold applies to
/// [`dimensionless_norm`](crate::types::QuasiNonsingularROE::dimensionless_norm),
/// which leaves out the along-track distance.
///
/// Exposed to the frontend via [`crate::engine_constants::EngineConstants`]
/// as `roe_threshold_default`.
pub const ROE_THRESHOLD_DEFAULT: f64 = 0.005;

/// Configuration for mission flow decision-making.
///
/// Controls the threshold at which two spacecraft are considered
/// within ROE-valid proximity vs. requiring a far-field transfer.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ProximityConfig {
    /// Largest dimensionless δr/r that counts as proximity. It compares the
    /// orbits, not the positions: a deputy far ahead on the same orbit has
    /// δr/r = 0.
    ///
    /// Default: [`ROE_THRESHOLD_DEFAULT`] (0.005), where that value is explained.
    pub roe_threshold: f64,
}

impl Default for ProximityConfig {
    fn default() -> Self {
        Self {
            roe_threshold: ROE_THRESHOLD_DEFAULT,
        }
    }
}

/// Configuration for the Newton-Raphson targeting solver.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct TargetingConfig {
    /// Maximum Newton-Raphson iterations (default: 100)
    pub max_iterations: u32,
    /// Position convergence tolerance in km (default: 1e-6, i.e. 1 mm)
    pub position_tol_km: f64,
    /// Initial damping factor (default: 1.0)
    pub initial_damping: f64,
    /// Cap on any Δv component (km/s) (default: 1.0)
    pub dv_cap_km_s: f64,
    /// Number of trajectory steps per leg for output (default: 200)
    pub trajectory_steps: usize,
}

impl Default for TargetingConfig {
    fn default() -> Self {
        Self {
            max_iterations: 100,
            position_tol_km: 1e-6,
            initial_damping: 1.0,
            dv_cap_km_s: 1.0,
            trajectory_steps: 200,
        }
    }
}

/// Configuration for time-of-flight optimization.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct TofOptConfig {
    /// Minimum TOF as fraction of orbital period (default: 0.5)
    pub min_periods: f64,
    /// Maximum TOF as fraction of orbital period (default: 3.0)
    pub max_periods: f64,
    /// TOF samples per orbital period in the first search (default: 24)
    pub steps_per_period: u32,
    /// Number of different plans of the first search to refine (default: 40)
    pub num_candidates: u32,
    /// Time step at which the refinement stops in seconds (default: 1.0)
    pub tol_s: f64,
}

impl Default for TofOptConfig {
    fn default() -> Self {
        Self {
            min_periods: 0.5,
            max_periods: 3.0,
            steps_per_period: 24,
            num_candidates: 40,
            tol_s: 1.0,
        }
    }
}

/// Configuration for safety analysis thresholds.
///
/// Contains thresholds for both operational and passive safety checks:
/// - `min_distance_3d_km`: operational keep-out sphere (3D distance)
/// - `min_ei_separation_km`: passive/abort e/i separation (minimum of D'Amico Eq. 2.21)
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SafetyConfig {
    /// e/i vector separation threshold (km) — passive/abort safety bound
    /// (minimum of D'Amico Eq. 2.21).
    /// Violations indicate the formation geometry would be unsafe in free drift,
    /// not necessarily during active guidance.
    pub min_ei_separation_km: f64,
    /// 3D keep-out sphere threshold (km) — operational safety bound.
    /// Violations indicate actual physical proximity below the threshold.
    pub min_distance_3d_km: f64,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            min_ei_separation_km: 0.2,
            min_distance_3d_km: 0.1,
        }
    }
}

/// Bundled mission configuration: targeting, TOF optimization, and safety.
///
/// Groups the three config structs that always travel together across
/// mission planning functions into a single serializable object.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MissionConfig {
    /// Newton-Raphson targeting solver settings.
    #[serde(default)]
    pub targeting: TargetingConfig,
    /// Time-of-flight optimization settings.
    #[serde(default)]
    pub tof: TofOptConfig,
    /// Optional passive safety analysis settings.
    #[serde(default)]
    pub safety: Option<SafetyConfig>,
}
