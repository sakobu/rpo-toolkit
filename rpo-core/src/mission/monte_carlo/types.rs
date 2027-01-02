//! Monte Carlo domain types: dispersions, configurations, and reports.

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::constants::{
    DEFAULT_MANEUVER_MAGNITUDE_SIGMA, DEFAULT_MANEUVER_POINTING_SIGMA_RAD,
    DEFAULT_NAV_POSITION_SIGMA_KM, DEFAULT_NAV_VELOCITY_SIGMA_KM_S,
};

use crate::mission::types::SafetyMetrics;
use crate::propagation::covariance::types::{ManeuverUncertainty, NavigationAccuracy};

// ---------------------------------------------------------------------------
// Monte Carlo types
// ---------------------------------------------------------------------------

/// Distribution model for scalar uncertainty parameters.
///
/// # Invariants
///
/// - `Gaussian::sigma >= 0.0`
/// - `Uniform::half_width >= 0.0`
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum Distribution {
    /// Gaussian (normal) distribution with given 1-sigma.
    Gaussian {
        /// 1-sigma standard deviation (must be non-negative).
        sigma: f64,
    },
    /// Uniform distribution centered on nominal with given half-width.
    Uniform {
        /// Half-width of the uniform range (must be non-negative).
        half_width: f64,
    },
}

impl Distribution {
    /// Validate that the distribution parameters are non-negative.
    ///
    /// # Errors
    ///
    /// Returns [`super::MonteCarloError::NegativeSigma`] if `sigma < 0.0`,
    /// or [`super::MonteCarloError::NegativeHalfWidth`] if `half_width < 0.0`.
    pub fn validate(&self) -> Result<(), super::MonteCarloError> {
        match *self {
            Self::Gaussian { sigma } if sigma < 0.0 => {
                Err(super::MonteCarloError::NegativeSigma { value: sigma })
            }
            Self::Uniform { half_width } if half_width < 0.0 => {
                Err(super::MonteCarloError::NegativeHalfWidth { value: half_width })
            }
            _ => Ok(()),
        }
    }
}

/// Random error of the deputy state relative to the chief.
///
/// Added to the RIC position and to the RIC velocity, which is the rate seen in
/// the rotating frame. [`NavigationAccuracy`] uses the same definition.
/// Each axis is sampled independently (uncorrelated).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct StateDispersion {
    /// 1-sigma radial position dispersion (km).
    pub position_radial_km: Distribution,
    /// 1-sigma in-track position dispersion (km).
    pub position_intrack_km: Distribution,
    /// 1-sigma cross-track position dispersion (km).
    pub position_crosstrack_km: Distribution,
    /// 1-sigma radial velocity dispersion (km/s).
    pub velocity_radial_km_s: Distribution,
    /// 1-sigma in-track velocity dispersion (km/s).
    pub velocity_intrack_km_s: Distribution,
    /// 1-sigma cross-track velocity dispersion (km/s).
    pub velocity_crosstrack_km_s: Distribution,
}

impl Default for StateDispersion {
    fn default() -> Self {
        Self {
            position_radial_km: Distribution::Gaussian {
                sigma: DEFAULT_NAV_POSITION_SIGMA_KM,
            },
            position_intrack_km: Distribution::Gaussian {
                sigma: DEFAULT_NAV_POSITION_SIGMA_KM,
            },
            position_crosstrack_km: Distribution::Gaussian {
                sigma: DEFAULT_NAV_POSITION_SIGMA_KM,
            },
            velocity_radial_km_s: Distribution::Gaussian {
                sigma: DEFAULT_NAV_VELOCITY_SIGMA_KM_S,
            },
            velocity_intrack_km_s: Distribution::Gaussian {
                sigma: DEFAULT_NAV_VELOCITY_SIGMA_KM_S,
            },
            velocity_crosstrack_km_s: Distribution::Gaussian {
                sigma: DEFAULT_NAV_VELOCITY_SIGMA_KM_S,
            },
        }
    }
}

impl StateDispersion {
    /// Validate all contained distributions.
    ///
    /// # Errors
    /// Returns the first invalid distribution's error.
    pub fn validate(&self) -> Result<(), super::MonteCarloError> {
        self.position_radial_km.validate()?;
        self.position_intrack_km.validate()?;
        self.position_crosstrack_km.validate()?;
        self.velocity_radial_km_s.validate()?;
        self.velocity_intrack_km_s.validate()?;
        self.velocity_crosstrack_km_s.validate()
    }
}

/// Maneuver execution error model (for MC sampling).
///
/// Shares the same (`magnitude_sigma`, `pointing_sigma_rad`) representation as
/// `ManeuverUncertainty` (covariance layer). A `From<ManeuverUncertainty>` impl
/// is provided for convenience.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ManeuverDispersion {
    /// Proportional 1-sigma magnitude error (dimensionless, e.g. 0.01 = 1%).
    pub magnitude_sigma: f64,
    /// 1-sigma pointing error (rad) about each of the two axes perpendicular to the Δv.
    pub pointing_sigma_rad: f64,
}

impl ManeuverDispersion {
    /// Validate that magnitude and pointing sigmas are non-negative.
    ///
    /// # Errors
    /// Returns [`super::MonteCarloError::NegativeSigma`] if either sigma is negative.
    pub fn validate(&self) -> Result<(), super::MonteCarloError> {
        if self.magnitude_sigma < 0.0 {
            return Err(super::MonteCarloError::NegativeSigma {
                value: self.magnitude_sigma,
            });
        }
        if self.pointing_sigma_rad < 0.0 {
            return Err(super::MonteCarloError::NegativeSigma {
                value: self.pointing_sigma_rad,
            });
        }
        Ok(())
    }
}

impl Default for ManeuverDispersion {
    fn default() -> Self {
        Self {
            magnitude_sigma: DEFAULT_MANEUVER_MAGNITUDE_SIGMA,
            pointing_sigma_rad: DEFAULT_MANEUVER_POINTING_SIGMA_RAD,
        }
    }
}

impl From<ManeuverUncertainty> for ManeuverDispersion {
    fn from(u: ManeuverUncertainty) -> Self {
        Self {
            magnitude_sigma: u.magnitude_sigma,
            pointing_sigma_rad: u.pointing_sigma_rad,
        }
    }
}

impl From<NavigationAccuracy> for StateDispersion {
    fn from(nav: NavigationAccuracy) -> Self {
        Self {
            position_radial_km: Distribution::Gaussian {
                sigma: nav.position_sigma_ric_km[0],
            },
            position_intrack_km: Distribution::Gaussian {
                sigma: nav.position_sigma_ric_km[1],
            },
            position_crosstrack_km: Distribution::Gaussian {
                sigma: nav.position_sigma_ric_km[2],
            },
            velocity_radial_km_s: Distribution::Gaussian {
                sigma: nav.velocity_sigma_ric_km_s[0],
            },
            velocity_intrack_km_s: Distribution::Gaussian {
                sigma: nav.velocity_sigma_ric_km_s[1],
            },
            velocity_crosstrack_km_s: Distribution::Gaussian {
                sigma: nav.velocity_sigma_ric_km_s[2],
            },
        }
    }
}

/// Spacecraft property uncertainty (deputy only, full-physics MC).
///
/// No `Default` impl — spacecraft dispersions are always explicitly specified
/// because there are no universal defaults for Cd/area/mass uncertainty.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SpacecraftDispersion {
    /// Drag coefficient (Cd) dispersion (dimensionless).
    pub coeff_drag: Distribution,
    /// Drag cross-sectional area dispersion (m²).
    pub drag_area_m2: Distribution,
    /// Dry mass dispersion (kg).
    pub dry_mass_kg: Distribution,
}

impl SpacecraftDispersion {
    /// Validate all contained distributions.
    ///
    /// # Errors
    /// Returns the first invalid distribution's error.
    pub fn validate(&self) -> Result<(), super::MonteCarloError> {
        self.coeff_drag.validate()?;
        self.drag_area_m2.validate()?;
        self.dry_mass_kg.validate()
    }
}

/// Composite dispersion configuration.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct DispersionConfig {
    /// Offset of the true deputy state from the plan at mission start.
    pub state: Option<StateDispersion>,
    /// Error of the state that closed-loop re-planning starts from, drawn anew at
    /// mission start, at each waypoint and before the rejoin burn of a COLA. `None`
    /// means perfect navigation.
    /// Not used open loop.
    #[serde(default)]
    pub navigation: Option<StateDispersion>,
    /// Maneuver execution uncertainty.
    pub maneuver: Option<ManeuverDispersion>,
    /// Spacecraft property uncertainty (deputy only).
    pub spacecraft: Option<SpacecraftDispersion>,
}

impl DispersionConfig {
    /// Fill `None` fields from top-level covariance types.
    ///
    /// When MC dispersion fields are not explicitly set, derive them from
    /// the top-level `NavigationAccuracy` and `ManeuverUncertainty` to avoid
    /// duplicating identical sigma values in the input JSON. The navigation
    /// accuracy fills both `state` and `navigation`: the plan was made from a
    /// state known that well, and later fixes are as good.
    /// Explicit dispersions are never overwritten.
    #[must_use]
    pub fn resolved(
        &self,
        nav: Option<&NavigationAccuracy>,
        maneuver_unc: Option<&ManeuverUncertainty>,
    ) -> Self {
        Self {
            state: self
                .state
                .or_else(|| nav.map(|n| StateDispersion::from(*n))),
            navigation: self
                .navigation
                .or_else(|| nav.map(|n| StateDispersion::from(*n))),
            maneuver: self
                .maneuver
                .or_else(|| maneuver_unc.map(|m| ManeuverDispersion::from(*m))),
            spacecraft: self.spacecraft,
        }
    }

    /// Validate all present dispersion parameters.
    ///
    /// # Errors
    /// Returns the first invalid parameter's error.
    pub fn validate(&self) -> Result<(), super::MonteCarloError> {
        if let Some(ref s) = self.state {
            s.validate()?;
        }
        if let Some(ref n) = self.navigation {
            n.validate()?;
        }
        if let Some(ref m) = self.maneuver {
            m.validate()?;
        }
        if let Some(ref sc) = self.spacecraft {
            sc.validate()?;
        }
        Ok(())
    }
}

/// Monte Carlo execution mode.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum MonteCarloMode {
    /// Fly the nominal burns with execution errors, without corrections.
    #[default]
    OpenLoop,
    /// Re-plan at mission start, at every waypoint and before the rejoin burn of a COLA.
    ///
    /// Each time the deputy gets its state with a new navigation error
    /// ([`DispersionConfig::navigation`]) and computes from it the arrival burn
    /// and the burn to the next waypoint. Waypoints, flight times and the
    /// planning model stay those of the nominal plan, and there are no
    /// corrections between waypoints except at the rejoin burn of a COLA. If a
    /// re-plan finds no burn, the planned burns are flown instead (for a leg, its
    /// departure burn and its COLA) and the sample counts as not converged.
    ClosedLoop,
}

impl std::fmt::Display for MonteCarloMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::OpenLoop => write!(f, "Open Loop"),
            Self::ClosedLoop => write!(f, "Closed Loop"),
        }
    }
}

/// Monte Carlo configuration.
///
/// All MC runs use nyx full-physics propagation.
/// Must be explicitly constructed — no `Default` impl because `num_samples`
/// and `dispersions` have no meaningful defaults.
///
/// # Invariants
///
/// - `num_samples > 0`
/// - `trajectory_steps > 0`
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MonteCarloConfig {
    /// Number of Monte Carlo samples to run.
    pub num_samples: u32,
    /// Dispersion models for state, maneuver, and spacecraft properties.
    pub dispersions: DispersionConfig,
    /// Open-loop (fly the nominal burns) or closed-loop (re-plan at every waypoint).
    pub mode: MonteCarloMode,
    /// Master RNG seed for deterministic reproducibility (defaults to 42 if None).
    pub seed: Option<u64>,
    /// Number of trajectory sample points per leg for dispersion envelope.
    pub trajectory_steps: u32,
}

impl MonteCarloConfig {
    /// Return a copy with dispersions resolved from top-level covariance types.
    ///
    /// When MC-specific dispersion fields are `None`, derives them from the
    /// top-level [`NavigationAccuracy`] and [`ManeuverUncertainty`] to avoid
    /// duplicating identical sigma values in input JSON. Explicit dispersions
    /// are never overwritten.
    #[must_use]
    pub fn with_resolved_dispersions(
        self,
        nav: Option<&NavigationAccuracy>,
        maneuver_unc: Option<&ManeuverUncertainty>,
    ) -> Self {
        Self {
            dispersions: self.dispersions.resolved(nav, maneuver_unc),
            ..self
        }
    }

    /// Validate configuration invariants.
    ///
    /// Checks `num_samples > 0`, `trajectory_steps > 0`, and delegates to
    /// [`DispersionConfig::validate`] for distribution parameter checks.
    ///
    /// # Errors
    ///
    /// Returns [`super::MonteCarloError`] on the first violated invariant.
    pub fn validate(&self) -> Result<(), super::MonteCarloError> {
        if self.num_samples == 0 {
            return Err(super::MonteCarloError::ZeroSamples);
        }
        if self.trajectory_steps == 0 {
            return Err(super::MonteCarloError::ZeroTrajectorySteps);
        }
        self.dispersions.validate()
    }
}

/// Per-sample result (no full trajectory stored).
///
/// Defined in rpo-core for WASM serialization. Values are populated by
/// the full-physics Monte Carlo runner (nyx integration layer).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SampleResult {
    /// Zero-based sample index.
    pub index: u32,
    /// Total Δv for this sample (km/s).
    pub total_dv_km_s: f64,
    /// Safety metrics for this sample (None if safety analysis not configured).
    pub safety: Option<SafetyMetrics>,
    /// True distance to each waypoint at arrival (km), one entry per waypoint.
    pub waypoint_miss_km: Vec<f64>,
    /// Whether every closed-loop re-plan found a burn. Always true open loop.
    pub converged: bool,
}

/// Percentile statistics for a scalar quantity.
///
/// Empirical (non-parametric) summary computed from MC ensemble samples.
/// Percentiles use nearest-rank method; NaN/Inf values are filtered before
/// computation.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct PercentileStats {
    /// Minimum value.
    pub min: f64,
    /// 1st percentile.
    pub p01: f64,
    /// 5th percentile.
    pub p05: f64,
    /// 25th percentile (first quartile).
    pub p25: f64,
    /// 50th percentile (median).
    pub p50: f64,
    /// 75th percentile (third quartile).
    pub p75: f64,
    /// 95th percentile.
    pub p95: f64,
    /// 99th percentile.
    pub p99: f64,
    /// Maximum value.
    pub max: f64,
    /// Arithmetic mean.
    pub mean: f64,
    /// Sample standard deviation.
    pub std_dev: f64,
}

/// Trajectory dispersion envelope at a single time point.
///
/// Percentile statistics of RIC position across the MC ensemble,
/// sampled at the given mission elapsed time.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DispersionEnvelope {
    /// Elapsed time since mission start (seconds).
    pub elapsed_s: f64,
    /// Radial position dispersion statistics (km).
    pub radial_km: PercentileStats,
    /// In-track position dispersion statistics (km).
    pub in_track_km: PercentileStats,
    /// Cross-track position dispersion statistics (km).
    pub cross_track_km: PercentileStats,
}

/// Aggregate ensemble statistics.
///
/// Defined in rpo-core for WASM serialization. Values are populated by
/// the full-physics Monte Carlo runner (nyx integration layer).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EnsembleStatistics {
    /// Total Δv distribution across samples (km/s).
    pub total_dv_km_s: PercentileStats,
    /// Minimum radial/cross-track separation distribution (km).
    /// `None` when no samples produced safety data.
    pub min_rc_distance_km: Option<PercentileStats>,
    /// Minimum 3D distance distribution (km).
    /// `None` when no samples produced safety data.
    pub min_3d_distance_km: Option<PercentileStats>,
    /// Minimum e/i vector separation distribution (km).
    /// `None` when no samples produced safety data.
    pub min_ei_separation_km: Option<PercentileStats>,
    /// Per-waypoint miss distance distributions (km), one entry per waypoint.
    /// Individual entries are `None` when no finite miss data was available.
    pub waypoint_miss_km: Vec<Option<PercentileStats>>,
    /// Empirical collision probability (fraction of samples violating keep-out).
    pub collision_probability: f64,
    /// Fraction of samples in which every closed-loop re-plan found a burn.
    /// Failed samples count as not converged. Open loop has no re-plans.
    pub convergence_rate: f64,
    /// Fraction of samples where min e/i separation violated the configured threshold.
    /// 0.0 if no `SafetyConfig` was provided.
    pub ei_violation_rate: f64,
    /// Fraction of samples where min 3D distance violated the configured keep-out threshold.
    /// 0.0 if no `SafetyConfig` was provided.
    pub keepout_violation_rate: f64,
    /// Trajectory dispersion envelope at sampled time points.
    pub dispersion_envelope: Vec<DispersionEnvelope>,
}

/// Comparison between linear covariance prediction and MC ensemble.
///
/// Defined in rpo-core for WASM serialization. Values are populated by
/// the full-physics Monte Carlo statistics module (nyx integration layer).
///
/// The covariance model propagates uncertainty along the **nominal mission plan**
/// (open-loop: P = Phi P0 Phi^T). It has no re-planning, so the comparison is made
/// for `OpenLoop` runs only. Sigma ratios near 1.0 indicate a well-calibrated
/// covariance.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CovarianceCrossCheck {
    /// Fraction of MC samples whose terminal RIC position falls within
    /// the covariance-predicted axis-aligned 3-sigma box at mission end.
    ///
    /// At least 0.992 for a well-calibrated Gaussian covariance: 99.73% per axis,
    /// and all three axes must be inside.
    pub terminal_3sigma_containment: f64,
    /// Minimum Mahalanobis distance between nominal deputy and chief across
    /// the covariance-predicted (open-loop) trajectory. Measures closest
    /// approach in sigma-space; values < 1 indicate the deputy is within
    /// the 1-sigma covariance envelope of the chief.
    pub min_mahalanobis_distance: f64,
    /// Ratio of MC sigma to covariance sigma per RIC axis (expect ~1.0).
    #[cfg_attr(feature = "wasm", tsify(type = "[number, number, number]"))]
    pub sigma_ratio_ric: Vector3<f64>,
}

/// Complete Monte Carlo analysis report.
///
/// Defined in rpo-core for WASM serialization. Values are populated by
/// the full-physics Monte Carlo runner (nyx integration layer).
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MonteCarloReport {
    /// Configuration used for this MC run.
    pub config: MonteCarloConfig,
    /// Nominal (undispersed) total Δv (km/s).
    pub nominal_dv_km_s: f64,
    /// Nominal safety metrics (None if safety not configured).
    pub nominal_safety: Option<SafetyMetrics>,
    /// Aggregate ensemble statistics.
    pub statistics: EnsembleStatistics,
    /// Per-sample results (lightweight, no full trajectories).
    pub samples: Vec<SampleResult>,
    /// Number of samples that failed (propagation or convergence).
    pub num_failures: u32,
    /// Wall-clock time for the MC run (seconds).
    pub elapsed_wall_s: f64,
    /// Covariance cross-check against MC ensemble (if covariance report provided).
    pub covariance_cross_check: Option<CovarianceCrossCheck>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::monte_carlo::MonteCarloError;
    use crate::propagation::covariance::types::{ManeuverUncertainty, NavigationAccuracy};
    use nalgebra::Vector3;

    #[test]
    fn test_from_nav_accuracy_for_state_dispersion() {
        let nav = NavigationAccuracy {
            position_sigma_ric_km: Vector3::new(0.1, 0.2, 0.3),
            velocity_sigma_ric_km_s: Vector3::new(0.001, 0.002, 0.003),
        };
        let sd = StateDispersion::from(nav);
        assert_eq!(sd.position_radial_km, Distribution::Gaussian { sigma: 0.1 });
        assert_eq!(
            sd.position_intrack_km,
            Distribution::Gaussian { sigma: 0.2 }
        );
        assert_eq!(
            sd.position_crosstrack_km,
            Distribution::Gaussian { sigma: 0.3 }
        );
        assert_eq!(
            sd.velocity_radial_km_s,
            Distribution::Gaussian { sigma: 0.001 }
        );
        assert_eq!(
            sd.velocity_intrack_km_s,
            Distribution::Gaussian { sigma: 0.002 }
        );
        assert_eq!(
            sd.velocity_crosstrack_km_s,
            Distribution::Gaussian { sigma: 0.003 }
        );
    }

    #[test]
    fn test_dispersion_config_resolved_derives_from_nav() {
        let nav = NavigationAccuracy {
            position_sigma_ric_km: Vector3::new(0.1, 0.1, 0.1),
            velocity_sigma_ric_km_s: Vector3::new(0.0001, 0.0001, 0.0001),
        };
        let mu = ManeuverUncertainty {
            magnitude_sigma: 0.01,
            pointing_sigma_rad: 0.01745,
        };
        let config = DispersionConfig::default(); // all None
        let resolved = config.resolved(Some(&nav), Some(&mu));
        assert!(resolved.state.is_some(), "state should be derived from nav");
        assert!(resolved.navigation.is_some(), "navigation should be derived from nav");
        assert!(
            resolved.maneuver.is_some(),
            "maneuver should be derived from uncertainty"
        );
    }

    #[test]
    fn test_dispersion_config_resolved_explicit_overrides() {
        let nav = NavigationAccuracy {
            position_sigma_ric_km: Vector3::new(0.1, 0.1, 0.1),
            velocity_sigma_ric_km_s: Vector3::new(0.0001, 0.0001, 0.0001),
        };
        let explicit_state = StateDispersion {
            position_radial_km: Distribution::Uniform { half_width: 0.5 },
            position_intrack_km: Distribution::Uniform { half_width: 0.5 },
            position_crosstrack_km: Distribution::Uniform { half_width: 0.5 },
            velocity_radial_km_s: Distribution::Uniform {
                half_width: 0.005,
            },
            velocity_intrack_km_s: Distribution::Uniform {
                half_width: 0.005,
            },
            velocity_crosstrack_km_s: Distribution::Uniform {
                half_width: 0.005,
            },
        };
        let config = DispersionConfig {
            state: Some(explicit_state),
            ..DispersionConfig::default()
        };
        let resolved = config.resolved(Some(&nav), None);
        // Explicit state should NOT be overwritten
        assert_eq!(
            resolved.state.unwrap().position_radial_km,
            Distribution::Uniform { half_width: 0.5 }
        );
    }

    #[test]
    fn test_dispersion_config_resolved_none_stays_none() {
        let config = DispersionConfig::default();
        let resolved = config.resolved(None, None);
        assert!(resolved.state.is_none());
        assert!(resolved.maneuver.is_none());
    }

    // -----------------------------------------------------------------------
    // Validation tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_distribution_validate_gaussian_ok() {
        assert!(Distribution::Gaussian { sigma: 0.0 }.validate().is_ok());
        assert!(Distribution::Gaussian { sigma: 1.0 }.validate().is_ok());
    }

    #[test]
    fn test_distribution_validate_gaussian_negative() {
        let result = Distribution::Gaussian { sigma: -0.1 }.validate();
        assert!(
            matches!(result, Err(MonteCarloError::NegativeSigma { .. })),
            "expected NegativeSigma, got {result:?}"
        );
    }

    #[test]
    fn test_distribution_validate_uniform_ok() {
        assert!(Distribution::Uniform { half_width: 0.0 }.validate().is_ok());
        assert!(Distribution::Uniform { half_width: 1.0 }.validate().is_ok());
    }

    #[test]
    fn test_distribution_validate_uniform_negative() {
        let result = Distribution::Uniform { half_width: -0.5 }.validate();
        assert!(
            matches!(result, Err(MonteCarloError::NegativeHalfWidth { .. })),
            "expected NegativeHalfWidth, got {result:?}"
        );
    }

    #[test]
    fn test_mc_config_validate_ok() {
        let config = MonteCarloConfig {
            num_samples: 10,
            dispersions: DispersionConfig::default(),
            mode: MonteCarloMode::OpenLoop,
            seed: Some(42),
            trajectory_steps: 50,
        };
        assert!(config.validate().is_ok());
    }

    #[test]
    fn test_mc_config_validate_zero_samples() {
        let config = MonteCarloConfig {
            num_samples: 0,
            dispersions: DispersionConfig::default(),
            mode: MonteCarloMode::OpenLoop,
            seed: Some(42),
            trajectory_steps: 50,
        };
        assert!(matches!(
            config.validate(),
            Err(MonteCarloError::ZeroSamples)
        ));
    }

    #[test]
    fn test_mc_config_validate_zero_trajectory_steps() {
        let config = MonteCarloConfig {
            num_samples: 10,
            dispersions: DispersionConfig::default(),
            mode: MonteCarloMode::OpenLoop,
            seed: Some(42),
            trajectory_steps: 0,
        };
        assert!(matches!(
            config.validate(),
            Err(MonteCarloError::ZeroTrajectorySteps)
        ));
    }

    #[test]
    fn test_mc_config_validate_negative_dispersion() {
        let config = MonteCarloConfig {
            num_samples: 10,
            dispersions: DispersionConfig {
                state: Some(StateDispersion {
                    position_radial_km: Distribution::Gaussian { sigma: -1.0 },
                    ..StateDispersion::default()
                }),
                ..DispersionConfig::default()
            },
            mode: MonteCarloMode::OpenLoop,
            seed: Some(42),
            trajectory_steps: 50,
        };
        assert!(matches!(
            config.validate(),
            Err(MonteCarloError::NegativeSigma { .. })
        ));
    }
}
