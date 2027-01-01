//! Safety analysis for rendezvous and proximity operations.
//!
//! Provides two categories of safety metrics:
//!
//! ## Operational safety (active missions)
//!
//! Instantaneous geometric distance measures — meaningful for all mission
//! types including actively guided approaches:
//! - **Minimum 3D distance**: `‖RIC position‖`
//! - **Minimum R/C distance**: `sqrt(R² + C²)` (radial/cross-track plane)
//!
//! ## Passive / abort safety (free drift)
//!
//! Orbit-averaged formation geometry bounds from D'Amico Sec. 2.2 —
//! meaningful for uncontrolled drift, abort/contingency analysis, or
//! long-coast formation flying:
//! - **E/I vector separation** (D'Amico Eq. 2.22): orbit-averaged minimum
//!   R/C bound from relative eccentricity and inclination vector geometry.
//!
//! The passive safety metric is **not enforced during active waypoint
//! targeting** — the planner does not optimize for e/i separation. High
//! violation rates in guided approach missions are expected and do not
//! indicate operational hazard.

use nalgebra::Vector3;

use serde::{Deserialize, Serialize};

use crate::propagation::propagator::{PropagatedState, PropagationError, PropagationModel};
use crate::types::{DepartureState, KeplerError, MeanElements, QuasiNonsingularROE};

use super::config::SafetyConfig;
use super::distance_search::{find_minimum_distance, MAX_SCAN_ARC_RAD};
use super::types::{ManeuverLeg, OperationalSafety, PassiveSafety, SafetyMetrics};

/// Degenerate e/i vector guard for D'Amico Eq. 2.22 — below this magnitude,
/// the e/i separation formula is undefined (division by zero).
pub(crate) const ROE_MAG_EPSILON: f64 = 1e-15;

/// Minimum along-track distance (km) to qualify as along-track dominated.
/// Prevents degenerate classification when both R/C and along-track are
/// near zero.
///
/// **Display-layer only.** This is a threshold for picking the human-readable
/// `RcContext::AlongTrackDominated` label in reports. It does not gate any
/// safety computation and has no physical derivation — 100 m is a
/// "not-effectively-zero" floor chosen by engineering judgement.
const RC_ALONG_TRACK_MIN_KM: f64 = 0.1;

/// Along-track must exceed R/C by this factor to classify as along-track
/// dominated. A ratio of 10 means the along-track separation is at least
/// an order of magnitude larger than the radial/cross-track distance.
///
/// **Display-layer only.** Like `RC_ALONG_TRACK_MIN_KM`, this gates label
/// selection, not any safety computation. The 10× threshold is an engineering
/// heuristic for "order-of-magnitude dominance" and is not derived from any
/// physics model.
const RC_ALONG_TRACK_RATIO: f64 = 10.0;

/// Errors from safety analysis operations.
#[derive(Debug, Clone, thiserror::Error)]
pub enum SafetyError {
    /// Trajectory slice is empty; cannot analyze safety.
    #[error("trajectory is empty; cannot analyze safety")]
    EmptyTrajectory,
    /// Chief elements do not describe a closed orbit.
    #[error(transparent)]
    Kepler(#[from] KeplerError),
    /// Propagation along the coast failed.
    #[error(transparent)]
    Propagation(#[from] PropagationError),
}

/// E/I vector separation metrics for a single ROE state.
///
/// Computed from D'Amico Eq. 2.22. Used by both safety analysis and
/// formation design enrichment.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct EiSeparation {
    /// Minimum R/C separation from e/i geometry (km). D'Amico Eq. 2.22.
    pub min_separation_km: f64,
    /// Eccentricity vector magnitude (dimensionless).
    pub de_magnitude: f64,
    /// Inclination vector magnitude (dimensionless).
    pub di_magnitude: f64,
    /// Phase angle between e/i vectors (rad, 0 = parallel, pi/2 = perpendicular).
    pub phase_angle_rad: f64,
}

/// Compute the minimum radial/cross-track distance from e/i vector geometry.
///
/// Returns separation of 0.0 if either vector magnitude is below `ROE_MAG_EPSILON`.
///
/// # Invariants
/// - `chief_mean.a_km > 0`
/// - `chief_mean.e < 1`
///
/// # Validity regime
/// Near-circular chief (e < ~0.1). Same linearization assumptions as `roe_to_ric.rs`.
///
/// # References
/// - D'Amico Eq. 2.22: `dr_nr^min = sqrt(2)*a*|de*di| / sqrt(|de|^2+|di|^2+|de+di|*|de-di|)`
/// - D'Amico Eq. 2.23: for parallel e/i, `d_min = a*min(|de|,|di|)`
#[must_use]
pub fn compute_ei_separation(
    roe: &QuasiNonsingularROE,
    chief_mean: &MeanElements,
) -> EiSeparation {
    let sma = chief_mean.a_km;

    let ecc_mag = roe.de_magnitude();
    let inc_mag = roe.di_magnitude();

    // Phase angle between e/i vectors (D'Amico Eq. 2.22 context)
    let phase_e = roe.dey.atan2(roe.dex);
    let phase_i = roe.diy.atan2(roe.dix);
    let ei_phase_raw = (phase_e - phase_i).rem_euclid(std::f64::consts::TAU);
    // Normalize to [-pi, pi]
    let ei_phase = if ei_phase_raw > std::f64::consts::PI {
        ei_phase_raw - std::f64::consts::TAU
    } else {
        ei_phase_raw
    };

    // e/i vector separation (D'Amico Eq. 2.22):
    // dr_nr^min = sqrt(2) * a * |de . di| / sqrt(de^2 + di^2 + |de+di|*|de-di|)
    // Dot product |dex*dix + dey*diy| measures e/i parallelism:
    // parallel -> maximum separation (safe), perpendicular -> zero (unsafe).
    let min_separation = if ecc_mag > ROE_MAG_EPSILON && inc_mag > ROE_MAG_EPSILON {
        let dot = (roe.dex * roe.dix + roe.dey * roe.diy).abs();
        let e_plus_i_mag =
            ((roe.dex + roe.dix).powi(2) + (roe.dey + roe.diy).powi(2)).sqrt();
        let e_minus_i_mag =
            ((roe.dex - roe.dix).powi(2) + (roe.dey - roe.diy).powi(2)).sqrt();
        let denom =
            (ecc_mag * ecc_mag + inc_mag * inc_mag + e_plus_i_mag * e_minus_i_mag).sqrt();
        std::f64::consts::SQRT_2 * sma * dot / denom
    } else {
        0.0
    };

    EiSeparation {
        min_separation_km: min_separation,
        de_magnitude: ecc_mag,
        di_magnitude: inc_mag,
        phase_angle_rad: ei_phase,
    }
}

/// Geometric context for the R/C plane minimum distance.
///
/// Classifies whether the R/C minimum is along-track dominated (common
/// for V-bar approach/hold geometries) or reflects genuine proximity in
/// the radial/cross-track plane. The classification is derived purely
/// from the RIC position vector at the minimum point — it does not
/// require knowledge of the perch type or mission design.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum RcContext {
    /// R/C minimum is along-track dominated: radial and cross-track
    /// components are near zero while along-track separation is large.
    /// Common for V-bar approach/hold geometries. The R/C metric is
    /// not operationally meaningful in this configuration.
    AlongTrackDominated {
        /// Along-track component at the R/C minimum point (km).
        along_track_km: f64,
    },
    /// R/C minimum reflects genuine proximity in the radial/cross-track
    /// plane. This includes R-bar geometries, diagonal approaches, and
    /// any configuration where R/C distance is operationally meaningful.
    RadialCrossTrack,
}

/// Interpreted safety assessment combining metrics with thresholds.
///
/// Produced by [`assess_safety`] — separates factual measurements
/// ([`SafetyMetrics`]) from threshold-based verdicts and geometric
/// context. Both CLI and API consumers use this struct instead of
/// reimplementing threshold comparisons.
#[cfg_attr(feature = "wasm", derive(tsify_next::Tsify))]
#[cfg_attr(feature = "wasm", tsify(into_wasm_abi, from_wasm_abi))]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafetyAssessment {
    /// Whether the 3D keep-out distance threshold is satisfied.
    pub distance_3d_pass: bool,
    /// Whether the e/i separation threshold is satisfied.
    pub ei_separation_pass: bool,
    /// Overall safety verdict (both checks must pass).
    pub overall_pass: bool,
    /// Geometric context for the R/C plane minimum.
    pub rc_context: RcContext,
}

/// Assess safety metrics against thresholds and classify R/C geometry.
///
/// This is the interpretation layer — it takes raw measurements from
/// [`SafetyMetrics`] and a [`SafetyConfig`], and produces verdicts
/// plus geometric context for display by CLI, API, or frontend.
///
/// # R/C geometry classification
///
/// When the along-track component is at least `RC_ALONG_TRACK_RATIO` times
/// larger than R/C and exceeds `RC_ALONG_TRACK_MIN_KM`, the geometry is
/// classified as [`RcContext::AlongTrackDominated`].
/// This is a factual geometric observation — it does not depend on the
/// perch type or mission design intent.
///
/// # Arguments
/// * `metrics` — Safety measurements from [`analyze_safety`] or
///   [`analyze_mission_safety`]
/// * `config` — Safety thresholds for PASS/FAIL determination
#[must_use]
pub fn assess_safety(metrics: &SafetyMetrics, config: &SafetyConfig) -> SafetyAssessment {
    let distance_3d_pass = metrics.operational.min_distance_3d_km >= config.min_distance_3d_km;
    let ei_separation_pass =
        metrics.passive.min_ei_separation_km >= config.min_ei_separation_km;
    let overall_pass = distance_3d_pass && ei_separation_pass;

    let along_track = metrics.operational.min_rc_ric_position_km.y.abs();
    let rc = metrics.operational.min_rc_separation_km;
    let rc_context = if along_track > RC_ALONG_TRACK_RATIO * rc
        && along_track > RC_ALONG_TRACK_MIN_KM
    {
        RcContext::AlongTrackDominated {
            along_track_km: along_track,
        }
    } else {
        RcContext::RadialCrossTrack
    };

    SafetyAssessment {
        distance_3d_pass,
        ei_separation_pass,
        overall_pass,
        rc_context,
    }
}

/// Analyze passive safety of a single ROE state plus instantaneous RIC distances.
///
/// Computes:
/// - **Instantaneous R/C distance**: `sqrt(R^2 + C^2)` from the RIC position.
/// - **e/i vector separation** (D'Amico Eq. 2.22): analytic orbit-averaged
///   minimum R/C bound from formation geometry.
///   Parallel e/i vectors → maximum separation (safe);
///   perpendicular → zero separation (unsafe). See D'Amico Sec. 2.2.2.
/// - **3D distance**: `‖RIC position‖`.
///
/// # Arguments
/// * `roe` - Quasi-nonsingular ROE state
/// * `chief` - Chief mean elements (provides semi-major axis `a`)
/// * `ric_position` - Relative position in RIC frame (km)
///
/// # Invariants
/// - `chief.a_km > 0` (used as scaling factor for e/i separation)
/// - ROE and `ric_position` must be at the same epoch
#[must_use]
pub fn analyze_safety(
    roe: &QuasiNonsingularROE,
    chief: &MeanElements,
    ric_position: &Vector3<f64>,
) -> SafetyMetrics {
    let ei = compute_ei_separation(roe, chief);

    // Instantaneous R/C distance: sqrt(R^2 + C^2)
    let rc_instantaneous = (ric_position.x.powi(2) + ric_position.z.powi(2)).sqrt();

    // 3D distance from RIC position
    let dist_3d = ric_position.norm();

    SafetyMetrics {
        operational: OperationalSafety {
            min_rc_separation_km: rc_instantaneous,
            min_distance_3d_km: dist_3d,
            min_rc_leg_index: 0,
            min_rc_elapsed_s: 0.0,
            min_rc_ric_position_km: *ric_position,
            min_3d_leg_index: 0,
            min_3d_elapsed_s: 0.0,
            min_3d_ric_position_km: *ric_position,
        },
        passive: PassiveSafety {
            min_ei_separation_km: ei.min_separation_km,
            de_magnitude: ei.de_magnitude,
            di_magnitude: ei.di_magnitude,
            ei_phase_angle_rad: ei.phase_angle_rad,
        },
    }
}

/// Worst passive safety over a set of states.
///
/// Returns the metrics of the state with the smallest e/i separation (D'Amico
/// Eq. 2.22). That separation is an orbit-averaged bound that only drifts
/// secularly, so it can be read at samples.
///
/// # Errors
/// Returns [`SafetyError::EmptyTrajectory`] if `states` is empty.
pub fn analyze_passive_safety(states: &[PropagatedState]) -> Result<PassiveSafety, SafetyError> {
    let mut worst: Option<PassiveSafety> = None;
    for state in states {
        let ei = compute_ei_separation(&state.roe, &state.chief_mean);
        if worst.is_none_or(|w| ei.min_separation_km < w.min_ei_separation_km) {
            worst = Some(PassiveSafety {
                min_ei_separation_km: ei.min_separation_km,
                de_magnitude: ei.de_magnitude,
                di_magnitude: ei.di_magnitude,
                ei_phase_angle_rad: ei.phase_angle_rad,
            });
        }
    }
    worst.ok_or(SafetyError::EmptyTrajectory)
}

/// Worst-case safety metrics over one coast without maneuvers.
///
/// The closest 3D and R/C distances are those of the continuous path, found by
/// evaluating the closed-form propagation model wherever the search needs it.
/// They do not depend on any trajectory sampling. Both ends of the coast count.
///
/// Leg indices are 0 and times count from the start of the coast.
///
/// # Arguments
/// * `departure`: state at the start of the coast, after any burn there
/// * `duration_s`: length of the coast (seconds)
/// * `propagator`: propagation model
///
/// # Invariants
/// - `duration_s >= 0`
/// - `departure.chief.a_km > 0` and `0 <= departure.chief.e < 1`
///
/// # Validity regime
/// That of `propagator` and of the relative position it returns. The search adds
/// no approximation of the motion.
///
/// # Errors
/// - [`SafetyError::Kepler`] if the chief elements are invalid.
/// - [`SafetyError::Propagation`] if propagation fails.
pub fn analyze_coast_safety(
    departure: &DepartureState,
    duration_s: f64,
    propagator: &PropagationModel,
) -> Result<SafetyMetrics, SafetyError> {
    let states = propagator.propagate_with_steps(
        &departure.roe,
        &departure.chief,
        departure.epoch,
        duration_s,
        scan_steps(&departure.chief, duration_s)?,
    )?;
    let passive = analyze_passive_safety(&states)?;

    let scan: Vec<(f64, PropagatedState)> =
        states.into_iter().map(|state| (state.elapsed_s, state)).collect();
    let state_at = |elapsed_s: f64| {
        propagator
            .propagate(&departure.roe, &departure.chief, departure.epoch, elapsed_s)
            .map_err(SafetyError::from)
    };
    let in_3d = find_minimum_distance(&scan, state_at, |s| Ok(s.ric.position_ric_km.norm()))?
        .ok_or(SafetyError::EmptyTrajectory)?;
    let in_rc = find_minimum_distance(&scan, state_at, |s| {
        Ok(s.ric.position_ric_km.x.hypot(s.ric.position_ric_km.z))
    })?
    .ok_or(SafetyError::EmptyTrajectory)?;

    Ok(SafetyMetrics {
        operational: OperationalSafety {
            min_rc_separation_km: in_rc.distance_km,
            min_distance_3d_km: in_3d.distance_km,
            min_rc_leg_index: 0,
            min_rc_elapsed_s: in_rc.at.elapsed_s,
            min_rc_ric_position_km: in_rc.at.ric.position_ric_km,
            min_3d_leg_index: 0,
            min_3d_elapsed_s: in_3d.at.elapsed_s,
            min_3d_ric_position_km: in_3d.at.ric.position_ric_km,
        },
        passive,
    })
}

/// Number of scan steps that keeps the chief within [`MAX_SCAN_ARC_RAD`] per
/// step, at the angular rate of its perigee `n (1 + e)^2 / (1 - e^2)^(3/2)`.
fn scan_steps(chief: &MeanElements, duration_s: f64) -> Result<usize, SafetyError> {
    chief.validate()?;
    let perigee_rate_rad_s =
        chief.mean_motion()? * (1.0 + chief.e).powi(2) / (1.0 - chief.e * chief.e).powf(1.5);
    let steps = (perigee_rate_rad_s * duration_s / MAX_SCAN_ARC_RAD).ceil().max(1.0);
    // f64 -> usize: positive whole number; the cast saturates, and propagation
    // rejects step counts above u32::MAX.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    Ok(steps as usize)
}

/// Worst-case safety metrics over all legs of a mission.
///
/// Each distance and the e/i separation is the smallest over all legs, with the
/// leg it belongs to and the time from mission start. Returns `None` if there
/// are no legs.
///
/// # Invariants
/// - `legs` must have been planned with `propagator`
///
/// # Errors
/// See [`analyze_coast_safety`].
pub fn analyze_mission_safety(
    legs: &[ManeuverLeg],
    propagator: &PropagationModel,
) -> Result<Option<SafetyMetrics>, SafetyError> {
    let mut worst: Option<SafetyMetrics> = None;
    let mut leg_start_s = 0.0;
    for (leg_index, leg) in legs.iter().enumerate() {
        let departure = DepartureState {
            roe: leg.post_departure_roe,
            chief: leg.departure_chief_mean,
            epoch: leg.departure_maneuver.epoch,
        };
        let mut on_leg = analyze_coast_safety(&departure, leg.tof_s, propagator)?;
        on_leg.operational.min_rc_leg_index = leg_index;
        on_leg.operational.min_3d_leg_index = leg_index;
        on_leg.operational.min_rc_elapsed_s += leg_start_s;
        on_leg.operational.min_3d_elapsed_s += leg_start_s;
        worst = Some(worst.map_or(on_leg, |so_far| worse_of(&so_far, &on_leg)));
        leg_start_s += leg.tof_s;
    }
    Ok(worst)
}

/// Combine two sets of metrics, taking the smaller of each distance together
/// with where it happens. Ties keep `a`.
fn worse_of(a: &SafetyMetrics, b: &SafetyMetrics) -> SafetyMetrics {
    let closer_rc = if b.operational.min_rc_separation_km < a.operational.min_rc_separation_km {
        b.operational
    } else {
        a.operational
    };
    let closer_3d = if b.operational.min_distance_3d_km < a.operational.min_distance_3d_km {
        b.operational
    } else {
        a.operational
    };
    SafetyMetrics {
        operational: OperationalSafety {
            min_rc_separation_km: closer_rc.min_rc_separation_km,
            min_rc_leg_index: closer_rc.min_rc_leg_index,
            min_rc_elapsed_s: closer_rc.min_rc_elapsed_s,
            min_rc_ric_position_km: closer_rc.min_rc_ric_position_km,
            ..closer_3d
        },
        passive: if b.passive.min_ei_separation_km < a.passive.min_ei_separation_km {
            b.passive
        } else {
            a.passive
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_helpers::{damico_table21_case1_roe, damico_table21_chief, iss_like_elements};
    use crate::mission::config::SafetyConfig;

    // Named tolerance constants for safety analysis tests
    //
    // Categories:
    //   SAFETY_METRIC     — analytical safety metric agreement
    //   EI_SEPARATION     — D'Amico Eq. 2.22/2.23 e/i separation
    //   TRAJECTORY_MATCH  — trajectory point lookup and RIC matching
    //   DENSE_SCAN        — refined minimum against a dense scan

    /// Analytical safety metric agreement (e/i separation, 3D distance).
    /// Computed from ROE formulas with O(1e-15) precision; 1e-10 is conservative.
    const SAFETY_METRIC_TOL: f64 = 1e-10;

    /// D'Amico Eq. 2.22 e/i separation, dot-product formula.
    /// 1e-9 km tolerance for separations on the order of 0.200–0.300 km.
    const EI_SEPARATION_TOL_KM: f64 = 1e-9;

    /// RIC position vector matching at trajectory points.
    /// Same propagated value looked up by time; 1e-12 km.
    const RIC_POSITION_MATCH_TOL_KM: f64 = 1e-12;

    /// Slack for a 0.5 s scan: a pass at up to 10 m/s and 1 km lies at most
    /// `(10 * 0.25)^2 / 2000 m = 3 mm` below its nearest scan point. The R/C
    /// distance can reach zero, where the scan is off by up to speed * 0.25 s,
    /// 2.5 m at 10 m/s.
    const DENSE_SCAN_TOL_KM: f64 = 2.5e-3;

    /// Tolerance for `compute_ei_separation` regression tests (km).
    /// 1e-6 km = 1 mm. The formula is exact for the given ROE; the only error
    /// source is f64 rounding in the square root and division (~1e-14 relative).
    /// 1e-6 provides 8 orders of margin.
    const EI_SEPARATION_TEST_TOL: f64 = 1e-6;

    /// Empty trajectory returns `SafetyError::EmptyTrajectory`.
    #[test]
    fn empty_trajectory_returns_error() {
        let result = analyze_passive_safety(&[]);
        assert!(
            matches!(result, Err(SafetyError::EmptyTrajectory)),
            "Empty trajectory should return EmptyTrajectory, got {result:?}"
        );
    }

    /// Zero ROE should be unsafe (zero separation).
    #[test]
    fn zero_roe_unsafe() {
        let chief = iss_like_elements();
        let roe = QuasiNonsingularROE::default();
        let ric_pos = Vector3::zeros();
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            metrics.operational.min_rc_separation_km < SAFETY_METRIC_TOL,
            "Min R/C separation should be ~0"
        );
        assert!(
            metrics.operational.min_distance_3d_km < SAFETY_METRIC_TOL,
            "Min 3D distance should be ~0"
        );
    }

    /// Pure δe separation (no δi) should have zero e/i separation.
    /// RIC [1,0,0] gives instantaneous R/C = 1.0 (radial only).
    #[test]
    fn pure_de_separation_unsafe() {
        let chief = iss_like_elements();
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.001,
            dey: 0.0,
            dix: 0.0,
            diy: 0.0,
        };
        let ric_pos = Vector3::new(1.0, 0.0, 0.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            metrics.passive.min_ei_separation_km < SAFETY_METRIC_TOL,
            "Pure δe with no δi should have zero e/i separation"
        );
        assert!(
            (metrics.operational.min_rc_separation_km - 1.0).abs() < SAFETY_METRIC_TOL,
            "Instantaneous R/C should be 1.0 km for RIC [1,0,0]: {}",
            metrics.operational.min_rc_separation_km,
        );
    }

    /// Perpendicular e/i vectors give zero e/i separation but operational
    /// metrics (R/C, 3D) can still pass when RIC position is far enough.
    #[test]
    fn perpendicular_ei_operational_metrics_pass() {
        let chief = iss_like_elements();
        // δe along x, δi along y → perpendicular → zero e/i separation,
        // but RIC position gives good operational metrics
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.001,
            dey: 0.0,
            dix: 0.0,
            diy: 0.001,
        };
        let ric_pos = Vector3::new(1.0, 2.0, 1.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            metrics.operational.min_rc_separation_km > 0.1,
            "Perpendicular e/i vectors should give good separation: {} km",
            metrics.operational.min_rc_separation_km
        );
        assert!(
            metrics.operational.min_distance_3d_km > 0.1,
            "3D distance should exceed threshold"
        );
    }

    /// Phase angle: perpendicular e/i vectors should give zero e/i separation.
    /// RIC [1,0,0] gives instantaneous R/C = 1.0.
    #[test]
    fn perpendicular_ei_zero_separation() {
        let chief = iss_like_elements();
        // δe along x, δi along y → perpendicular → zero dot product
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.001,
            dey: 0.0,
            dix: 0.0,
            diy: 0.001,
        };
        let ric_pos = Vector3::new(1.0, 0.0, 0.0);
        let config = SafetyConfig::default();
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            metrics.passive.min_ei_separation_km < SAFETY_METRIC_TOL,
            "Perpendicular e/i vectors should give zero e/i separation: {} km",
            metrics.passive.min_ei_separation_km
        );
        assert!(
            metrics.passive.min_ei_separation_km < config.min_ei_separation_km,
            "Perpendicular e/i should fail threshold"
        );
    }

    /// 3D distance below threshold makes formation unsafe even with good e/i separation.
    /// RIC [0.01, 0.01, 0.01] gives instantaneous R/C = sqrt(0.01^2 + 0.01^2) ≈ 0.0141.
    #[test]
    fn small_3d_distance_unsafe() {
        let chief = iss_like_elements();
        // Parallel e/i vectors (both along +y) so e/i separation passes
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: 0.001,
            dix: 0.0,
            diy: 0.001,
        };
        // Very close 3D position
        let ric_pos = Vector3::new(0.01, 0.01, 0.01);
        let config = SafetyConfig {
            min_ei_separation_km: 0.1,
            min_distance_3d_km: 0.1,
        };
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            metrics.passive.min_ei_separation_km > 0.1,
            "e/i separation should be fine: {}",
            metrics.passive.min_ei_separation_km
        );
        assert!(
            metrics.operational.min_distance_3d_km < 0.1,
            "3D distance should be below threshold"
        );
        assert!(
            metrics.operational.min_distance_3d_km < config.min_distance_3d_km,
            "Should fail 3D distance threshold"
        );
    }

    /// V-bar waypoint: R/C = 0 but 3D distance is the in-track offset.
    #[test]
    fn vbar_waypoint_3d_distance() {
        let chief = iss_like_elements();
        let roe = QuasiNonsingularROE::default();
        // Pure in-track offset (V-bar)
        let ric_pos = Vector3::new(0.0, 5.0, 0.0);
        let config = SafetyConfig {
            min_ei_separation_km: 0.1,
            min_distance_3d_km: 0.1,
        };
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            metrics.operational.min_rc_separation_km < SAFETY_METRIC_TOL,
            "R/C separation should be ~0 for zero ROE"
        );
        assert!(
            (metrics.operational.min_distance_3d_km - 5.0).abs() < SAFETY_METRIC_TOL,
            "3D distance should be 5.0 km"
        );
        // e/i fails (zero ROE) but 3D passes
        assert!(
            metrics.passive.min_ei_separation_km < config.min_ei_separation_km,
            "Should fail e/i threshold due to zero ROE"
        );
        assert!(
            metrics.operational.min_distance_3d_km >= config.min_distance_3d_km,
            "3D distance should pass threshold"
        );
    }

    /// Formations whose 3D and R/C distances both oscillate, one of them slowly
    /// drifting past the chief.
    fn oscillating_formations() -> [QuasiNonsingularROE; 3] {
        let base = QuasiNonsingularROE {
            da: 0.0, dlambda: 0.001, dex: 0.001, dey: 0.0, dix: 0.0, diy: 0.001,
        };
        [
            base,
            QuasiNonsingularROE { dex: 0.0, dey: 0.001, ..base },
            QuasiNonsingularROE { da: 5.0e-5, dlambda: 0.0004, dex: 0.0001, diy: 0.0002, ..base },
        ]
    }

    fn coast_from(roe: QuasiNonsingularROE) -> DepartureState {
        DepartureState {
            roe,
            chief: iss_like_elements(),
            epoch: crate::test_helpers::test_epoch(),
        }
    }

    /// Smallest 3D and R/C distance of a dense sampling of the same coast.
    fn sampled_minima_km(departure: &DepartureState, duration_s: f64, n_steps: usize) -> (f64, f64) {
        PropagationModel::J2Stm
            .propagate_with_steps(
                &departure.roe, &departure.chief, departure.epoch, duration_s, n_steps,
            )
            .unwrap()
            .iter()
            .map(|s| s.ric.position_ric_km)
            .fold((f64::INFINITY, f64::INFINITY), |(d3, rc), p| {
                (d3.min(p.norm()), rc.min(p.x.hypot(p.z)))
            })
    }

    /// Distances match a 0.5 s scan of the same model, over several orbits.
    #[test]
    fn coast_distances_match_dense_scan() {
        let duration_s = 3.3 * iss_like_elements().period().unwrap();
        // whole number of 0.5 s steps, positive and far below 2^32
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n_steps = (duration_s / 0.5).ceil() as usize;
        for roe in oscillating_formations() {
            let departure = coast_from(roe);
            let found = analyze_coast_safety(&departure, duration_s, &PropagationModel::J2Stm)
                .unwrap()
                .operational;
            let (d3, rc) = sampled_minima_km(&departure, duration_s, n_steps);
            for (label, found_km, scan_km) in [
                ("3D", found.min_distance_3d_km, d3),
                ("R/C", found.min_rc_separation_km, rc),
            ] {
                assert!(
                    found_km <= scan_km + SAFETY_METRIC_TOL,
                    "{label}: {found_km} km is above the scan, {scan_km} km"
                );
                assert!(
                    scan_km - found_km < DENSE_SCAN_TOL_KM,
                    "{label}: {found_km} km, scan {scan_km} km"
                );
            }
        }
    }

    /// The reported time and position are where the path has that distance.
    #[test]
    fn coast_provenance_is_on_the_path() {
        let duration_s = iss_like_elements().period().unwrap();
        for roe in oscillating_formations() {
            let departure = coast_from(roe);
            let model = PropagationModel::J2Stm;
            let m = analyze_coast_safety(&departure, duration_s, &model).unwrap().operational;
            for (elapsed_s, position, distance_km, p_to_d) in [
                (m.min_3d_elapsed_s, m.min_3d_ric_position_km, m.min_distance_3d_km,
                    (|p| p.norm()) as fn(&Vector3<f64>) -> f64),
                (m.min_rc_elapsed_s, m.min_rc_ric_position_km, m.min_rc_separation_km,
                    |p| p.x.hypot(p.z)),
            ] {
                assert!((0.0..=duration_s).contains(&elapsed_s));
                let there = model
                    .propagate(&departure.roe, &departure.chief, departure.epoch, elapsed_s)
                    .unwrap();
                assert!((there.ric.position_ric_km - position).norm() < RIC_POSITION_MATCH_TOL_KM);
                assert!((p_to_d(&position) - distance_km).abs() < RIC_POSITION_MATCH_TOL_KM);
            }
        }
    }

    /// A deputy that starts at its closest point and drifts away.
    #[test]
    fn coast_counts_its_start() {
        let departure = coast_from(QuasiNonsingularROE {
            da: -1.0e-5, dlambda: 1.0e-4, ..QuasiNonsingularROE::default()
        });
        let m = analyze_coast_safety(&departure, 600.0, &PropagationModel::J2Stm).unwrap();
        assert!(m.operational.min_3d_elapsed_s.abs() < f64::EPSILON);
    }

    /// Passive metrics all come from the state with the smallest separation.
    #[test]
    fn passive_safety_is_the_worst_state() {
        let model = PropagationModel::J2Stm;
        let departure = coast_from(oscillating_formations()[1]);
        let states = model
            .propagate_with_steps(&departure.roe, &departure.chief, departure.epoch, 86_400.0, 50)
            .unwrap();
        let worst = analyze_passive_safety(&states).unwrap();
        let separations: Vec<EiSeparation> =
            states.iter().map(|s| compute_ei_separation(&s.roe, &s.chief_mean)).collect();
        assert!(separations
            .iter()
            .all(|ei| worst.min_ei_separation_km <= ei.min_separation_km));
        assert!(separations.iter().any(|ei| {
            (ei.min_separation_km - worst.min_ei_separation_km).abs() < SAFETY_METRIC_TOL
                && (ei.phase_angle_rad - worst.ei_phase_angle_rad).abs() < SAFETY_METRIC_TOL
        }));
    }

    #[test]
    fn mission_without_legs_has_no_metrics() {
        assert!(analyze_mission_safety(&[], &PropagationModel::J2Stm).unwrap().is_none());
    }

    // --- Paper-traced regression tests (D'Amico Eq. 2.22/2.23) ---

    /// D'Amico Eq. 2.22: perpendicular e/i vectors give zero separation.
    /// δex=d, δiy=d → dot product δex·δix + δey·δiy = d·0 + 0·d = 0.
    /// Perpendicular e/i is the unsafe configuration (D'Amico Sec. 2.2.2).
    #[test]
    fn damico_eq222_perpendicular_gives_zero() {
        let chief = damico_table21_chief();
        let d = 0.200 / chief.a_km; // a·d = 200m = 0.200 km
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: d,
            dey: 0.0,
            dix: 0.0,
            diy: d,
        };
        let ric_pos = Vector3::new(1.0, 2.0, 1.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            metrics.passive.min_ei_separation_km.abs() < SAFETY_METRIC_TOL,
            "Perpendicular e/i should give 0 separation, got {}",
            metrics.passive.min_ei_separation_km
        );
    }

    /// D'Amico Eq. 2.22: perpendicular e/i vectors of unequal magnitude
    /// still give zero separation.
    /// δex=d1, δiy=d2 → dot product = d1·0 + 0·d2 = 0.
    #[test]
    fn damico_eq222_perpendicular_unequal_gives_zero() {
        let chief = MeanElements {
            a_km: 6892.945,
            e: 0.001,
            i_rad: 97.44_f64.to_radians(),
            raan_rad: 0.0,
            aop_rad: 0.0,
            mean_anomaly_rad: 0.0,
        };
        let d1 = 0.300 / chief.a_km; // a·d1 = 300m = 0.300 km
        let d2 = 0.500 / chief.a_km; // a·d2 = 500m = 0.500 km
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: d1,
            dey: 0.0,
            dix: 0.0,
            diy: d2,
        };
        let ric_pos = Vector3::new(1.0, 2.0, 1.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            metrics.passive.min_ei_separation_km.abs() < SAFETY_METRIC_TOL,
            "Perpendicular e/i should give 0 separation, got {}",
            metrics.passive.min_ei_separation_km
        );
    }

    /// D'Amico Eq. 2.22/2.23: parallel e/i vectors give a·min(δe,δi).
    /// D'Amico Table 2.1 Case 1: δey=400m/a, δiy=200m/a (parallel along +y).
    /// Eq. 2.22 reduces to Eq. 2.23: `δr_nr^min` = a·min(δe,δi) = 0.200 km.
    #[test]
    fn damico_eq222_parallel_gives_a_min_de_di() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe(); // δey, δiy both along +y → parallel
        let ric_pos = Vector3::new(1.0, 2.0, 1.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            (metrics.passive.min_ei_separation_km - 0.200).abs() < EI_SEPARATION_TOL_KM,
            "Parallel e/i should give a·min(δe,δi)=0.200 km, got {}",
            metrics.passive.min_ei_separation_km
        );
    }

    /// D'Amico Eq. 2.22/2.23: parallel e/i with equal magnitudes.
    /// δey = δiy = 300m/a → `δr_nr^min` = a·min(δe,δi) = 0.300 km.
    #[test]
    fn damico_eq222_parallel_equal_magnitudes() {
        let chief = damico_table21_chief();
        let d = 0.300 / chief.a_km;
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: d,
            dix: 0.0,
            diy: d,
        };
        let ric_pos = Vector3::new(1.0, 2.0, 1.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            (metrics.passive.min_ei_separation_km - 0.300).abs() < EI_SEPARATION_TOL_KM,
            "Parallel equal e/i should give a·δe = 0.300 km, got {}",
            metrics.passive.min_ei_separation_km
        );
    }

    /// D'Amico Eq. 2.22: 45° phase angle between e/i vectors.
    /// δe along +x, δi at 45° → intermediate separation between 0 and a·min.
    #[test]
    fn damico_eq222_45_degree_phase() {
        let chief = damico_table21_chief();
        let d = 0.300 / chief.a_km;
        let cos45 = std::f64::consts::FRAC_PI_4.cos();
        let sin45 = std::f64::consts::FRAC_PI_4.sin();
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: d,
            dey: 0.0,
            dix: d * cos45,
            diy: d * sin45,
        };
        let ric_pos = Vector3::new(1.0, 2.0, 1.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        // Compute expected from Eq. 2.22 directly
        let dot = (d * d * cos45).abs();
        let ecc_mag = d;
        let inc_mag = d;
        let e_plus_i_mag = ((d + d * cos45).powi(2) + (d * sin45).powi(2)).sqrt();
        let e_minus_i_mag = ((d - d * cos45).powi(2) + (d * sin45).powi(2)).sqrt();
        let denom =
            (ecc_mag * ecc_mag + inc_mag * inc_mag + e_plus_i_mag * e_minus_i_mag).sqrt();
        let expected = std::f64::consts::SQRT_2 * chief.a_km * dot / denom;

        assert!(
            expected > 0.0 && expected < 0.300,
            "45° expected should be between 0 and 0.300 km, got {expected}"
        );
        assert!(
            (metrics.passive.min_ei_separation_km - expected).abs() < EI_SEPARATION_TOL_KM,
            "45° e/i phase: got {}, expected {expected}",
            metrics.passive.min_ei_separation_km
        );
    }

    /// D'Amico Eq. 2.22: anti-parallel e/i vectors give same result as parallel.
    /// δey = +d, δiy = −d → |δe · δi| = d² (same magnitude as parallel dot product).
    /// Expected: a·min(δe,δi) = 0.200 km.
    #[test]
    fn damico_eq222_anti_parallel() {
        let chief = damico_table21_chief();
        let d1 = 0.400 / chief.a_km;
        let d2 = 0.200 / chief.a_km;
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: d1,
            dix: 0.0,
            diy: -d2,
        };
        let ric_pos = Vector3::new(1.0, 2.0, 1.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);

        assert!(
            (metrics.passive.min_ei_separation_km - 0.200).abs() < EI_SEPARATION_TOL_KM,
            "Anti-parallel e/i should give a·min(δe,δi)=0.200 km, got {}",
            metrics.passive.min_ei_separation_km
        );
    }

    // --- compute_ei_separation() direct tests ---
    // These test the extracted function directly, mirroring the damico_eq222_*
    // tests above to confirm the extraction preserves behavior.

    /// Parallel e/i vectors (D'Amico Table 2.1 Case 1): a*min(de,di) = 0.200 km.
    #[test]
    fn compute_ei_separation_parallel_case() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe();
        let ei = compute_ei_separation(&roe, &chief);

        assert!(
            (ei.min_separation_km - 0.200).abs() < EI_SEPARATION_TEST_TOL,
            "Parallel e/i should give 0.200 km, got {}",
            ei.min_separation_km
        );
        assert!(ei.de_magnitude > 0.0);
        assert!(ei.di_magnitude > 0.0);
        assert!(
            ei.phase_angle_rad.abs() < EI_SEPARATION_TEST_TOL,
            "Parallel e/i phase should be ~0, got {}",
            ei.phase_angle_rad
        );
    }

    /// Perpendicular e/i vectors: separation = 0 (unsafe geometry).
    #[test]
    fn compute_ei_separation_perpendicular() {
        let chief = damico_table21_chief();
        let d = 0.300 / chief.a_km;
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: d,
            dey: 0.0,
            dix: 0.0,
            diy: d,
        };
        let ei = compute_ei_separation(&roe, &chief);

        assert!(
            ei.min_separation_km.abs() < EI_SEPARATION_TEST_TOL,
            "Perpendicular e/i should give ~0 separation, got {}",
            ei.min_separation_km
        );
    }

    /// Zero e/i vectors: separation = 0 (degenerate, both magnitudes below epsilon).
    #[test]
    fn compute_ei_separation_zero_vectors() {
        let chief = damico_table21_chief();
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: 0.0,
            dix: 0.0,
            diy: 0.0,
        };
        let ei = compute_ei_separation(&roe, &chief);

        assert!(
            ei.min_separation_km.abs() < EI_SEPARATION_TEST_TOL,
            "Zero e/i should give ~0 separation, got {}",
            ei.min_separation_km
        );
        assert!(ei.de_magnitude.abs() < EI_SEPARATION_TEST_TOL);
        assert!(ei.di_magnitude.abs() < EI_SEPARATION_TEST_TOL);
    }

    /// Anti-parallel e/i vectors: same separation as parallel (|dot| is symmetric).
    #[test]
    fn compute_ei_separation_anti_parallel() {
        let chief = damico_table21_chief();
        let d1 = 0.400 / chief.a_km;
        let d2 = 0.200 / chief.a_km;
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: d1,
            dix: 0.0,
            diy: -d2,
        };
        let ei = compute_ei_separation(&roe, &chief);

        assert!(
            (ei.min_separation_km - 0.200).abs() < EI_SEPARATION_TEST_TOL,
            "Anti-parallel e/i should give 0.200 km, got {}",
            ei.min_separation_km
        );
    }

    // --- SafetyAssessment / assess_safety tests ---

    /// V-bar geometry: R/C = 0, along-track = 5 km → `AlongTrackDominated`.
    #[test]
    fn assess_vbar_along_track_dominated() {
        let chief = iss_like_elements();
        let roe = QuasiNonsingularROE::default();
        let ric_pos = Vector3::new(0.0, 5.0, 0.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);
        let config = SafetyConfig {
            min_ei_separation_km: 0.1,
            min_distance_3d_km: 0.05,
        };
        let assessment = assess_safety(&metrics, &config);

        assert!(
            matches!(assessment.rc_context, RcContext::AlongTrackDominated { along_track_km } if (along_track_km - 5.0).abs() < SAFETY_METRIC_TOL),
            "V-bar [0, 5, 0] should be AlongTrackDominated: {:?}",
            assessment.rc_context
        );
    }

    /// R-bar geometry: R/C = 5 km, along-track = 0 → `RadialCrossTrack`.
    #[test]
    fn assess_rbar_radial_cross_track() {
        let chief = iss_like_elements();
        let roe = QuasiNonsingularROE::default();
        let ric_pos = Vector3::new(5.0, 0.0, 0.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);
        let config = SafetyConfig::default();
        let assessment = assess_safety(&metrics, &config);

        assert_eq!(
            assessment.rc_context,
            RcContext::RadialCrossTrack,
            "R-bar [5, 0, 0] should be RadialCrossTrack"
        );
    }

    /// Diagonal geometry: R/C = √(0.5² + 0.5²) ≈ 0.71 km → `RadialCrossTrack`
    /// even though along-track is larger.
    #[test]
    fn assess_diagonal_radial_cross_track() {
        let chief = iss_like_elements();
        let roe = QuasiNonsingularROE::default();
        let ric_pos = Vector3::new(0.5, 5.0, 0.5);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);
        let config = SafetyConfig::default();
        let assessment = assess_safety(&metrics, &config);

        assert_eq!(
            assessment.rc_context,
            RcContext::RadialCrossTrack,
            "Diagonal [0.5, 5, 0.5] has R/C > threshold → RadialCrossTrack"
        );
    }

    /// Near V-bar geometry: R/C = 12.3 m, along-track = 5 km (ratio ~407:1)
    /// → `AlongTrackDominated`. Previously misclassified by absolute threshold.
    #[test]
    fn assess_near_vbar_along_track_dominated() {
        let chief = iss_like_elements();
        let roe = QuasiNonsingularROE::default();
        let ric_pos = Vector3::new(-0.0035, 5.0, -0.0118);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);
        let config = SafetyConfig::default();
        let assessment = assess_safety(&metrics, &config);

        assert!(
            matches!(assessment.rc_context, RcContext::AlongTrackDominated { along_track_km } if (along_track_km - 5.0).abs() < SAFETY_METRIC_TOL),
            "Near V-bar [-0.0035, 5.0, -0.0118] should be AlongTrackDominated: {:?}",
            assessment.rc_context
        );
    }

    /// PASS/FAIL: 3D distance passes, e/i fails → overall FAIL.
    #[test]
    fn assess_ei_fail_overall_fail() {
        let chief = iss_like_elements();
        let roe = QuasiNonsingularROE::default(); // zero ROE → zero e/i separation
        let ric_pos = Vector3::new(1.0, 2.0, 1.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);
        let config = SafetyConfig {
            min_ei_separation_km: 0.1,
            min_distance_3d_km: 0.05,
        };
        let assessment = assess_safety(&metrics, &config);

        assert!(assessment.distance_3d_pass, "3D distance should pass");
        assert!(!assessment.ei_separation_pass, "e/i should fail (zero ROE)");
        assert!(!assessment.overall_pass, "overall should fail");
    }

    /// PASS/FAIL: 3D distance fails, e/i passes → overall FAIL.
    #[test]
    fn assess_3d_fail_overall_fail() {
        let chief = iss_like_elements();
        // Parallel e/i vectors (both along +y) so e/i separation passes
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: 0.001,
            dix: 0.0,
            diy: 0.001,
        };
        // Very close 3D position
        let ric_pos = Vector3::new(0.01, 0.01, 0.01);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);
        let config = SafetyConfig {
            min_ei_separation_km: 0.1,
            min_distance_3d_km: 0.1,
        };
        let assessment = assess_safety(&metrics, &config);

        assert!(!assessment.distance_3d_pass, "3D distance should fail");
        assert!(assessment.ei_separation_pass, "e/i should pass");
        assert!(!assessment.overall_pass, "overall should fail");
    }

    /// PASS/FAIL: both pass → overall PASS.
    #[test]
    fn assess_both_pass() {
        let chief = iss_like_elements();
        // Parallel e/i vectors (both along +y) so e/i separation passes
        let roe = QuasiNonsingularROE {
            da: 0.0,
            dlambda: 0.0,
            dex: 0.0,
            dey: 0.001,
            dix: 0.0,
            diy: 0.001,
        };
        let ric_pos = Vector3::new(1.0, 2.0, 1.0);
        let metrics = analyze_safety(&roe, &chief, &ric_pos);
        let config = SafetyConfig {
            min_ei_separation_km: 0.1,
            min_distance_3d_km: 0.05,
        };
        let assessment = assess_safety(&metrics, &config);

        assert!(assessment.distance_3d_pass, "3D distance should pass");
        assert!(assessment.ei_separation_pass, "e/i should pass");
        assert!(assessment.overall_pass, "overall should pass");
    }
}
