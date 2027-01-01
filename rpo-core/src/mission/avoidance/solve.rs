//! Inverse GVE solutions and main COLA orchestrator.
//!
//! Contains the analytical maneuver solvers (inverse B matrix) and the
//! top-level [`compute_avoidance`] function that classifies, solves,
//! verifies, and iterates to convergence. Equation references are
//! inline at each function and computation step.

use std::f64::consts::PI;

use hifitime::{Duration, Epoch};
use nalgebra::Vector3;

use crate::constants::TWO_PI;
use crate::mission::closest_approach::ClosestApproach;
use crate::mission::coast::{distance_3d_km, Path};
use crate::propagation::propagator::{PropagationError, PropagationModel};
use crate::types::{DepartureState, MeanElements, QuasiNonsingularROE};

use super::classify::classify_correction;
use super::types::{
    AvoidanceError, AvoidanceManeuver, ColaConfig, CorrectionType, COLA_AIM_FACTOR,
    COLA_LOCATION_TOL_RAD, COLA_MAX_ITERATIONS, COLA_MIN_COAST_S, COLA_MIN_ROE_MAGNITUDE,
};
use super::verify::state_after_burn;

// ---------------------------------------------------------------------------
// Private solver helpers
// ---------------------------------------------------------------------------

/// Solve for single-impulse in-plane eccentricity correction (D'Amico Eq. 2.41).
///
/// Inverts the B matrix (Eq. 2.38) rows 2–3 to find the optimal burn
/// location `u_m = atan2(-δex, δey)` and a pure radial impulse whose
/// magnitude is `n·a·|δe|`.
///
/// Returns `(dv_ric, u_m)` where `dv_ric` is the delta-v in RIC frame and
/// `u_m` is the mean argument of latitude at burn, wrapped to `[0, 2π)`.
///
/// # Arguments
///
/// * `delta_dex` — Required change in dimensionless dex.
/// * `delta_dey` — Required change in dimensionless dey.
/// * `n` — Chief mean motion (rad/s).
/// * `a` — Chief semi-major axis (km).
///
/// # Invariants
///
/// - `n > 0`, `a > 0` (caller must derive from valid chief elements)
/// - Near-circular assumption: the B matrix inversion is exact for `e = 0`;
///   accuracy degrades for `e > ~0.1`.
///
/// # Errors
///
/// Returns [`AvoidanceError::DegenerateGeometry`] if `|δe| < COLA_MIN_ROE_MAGNITUDE`.
#[allow(clippy::similar_names)]
pub(super) fn solve_inplane_eccentricity_only(
    delta_dex: f64,
    delta_dey: f64,
    n: f64,
    a: f64,
) -> Result<(Vector3<f64>, f64), AvoidanceError> {
    let de_mag = (delta_dex * delta_dex + delta_dey * delta_dey).sqrt();
    if de_mag < COLA_MIN_ROE_MAGNITUDE {
        return Err(AvoidanceError::DegenerateGeometry {
            de_mag,
            di_mag: 0.0,
        });
    }

    // Eq. 2.41 — optimal burn location from B matrix rows 2–3 inversion:
    //   B[2,0] = sin(u)/(na),  B[3,0] = -cos(u)/(na)
    //   For pure δe rotation, align radial impulse with the δe direction:
    //   u_m = atan2(-δex, δey)
    let u_m = (-delta_dex).atan2(delta_dey);

    // Eq. 2.41 — radial impulse magnitude:
    //   |δv_R| = n·a·|δe|,  signed: δv_R = -n·a·|δe|
    //   (from inverting B rows 2–3 at optimal u_m)
    let dv_r = -n * a * de_mag;

    Ok((Vector3::new(dv_r, 0.0, 0.0), u_m.rem_euclid(TWO_PI)))
}

/// Solve for single-impulse cross-track inclination correction (D'Amico Eq. 2.53).
///
/// Inverts B matrix rows 4–5 to find the optimal burn location
/// `u_m = atan2(δiy, δix)` and a pure normal impulse of magnitude
/// `n·a·|δi|`.
///
/// Returns `(dv_ric, u_m)` where `dv_ric` is the delta-v in RIC frame and
/// `u_m` is the mean argument of latitude at burn, wrapped to `[0, 2π)`.
///
/// # Arguments
///
/// * `delta_dix` — Required change in dimensionless dix.
/// * `delta_diy` — Required change in dimensionless diy.
/// * `n` — Chief mean motion (rad/s).
/// * `a` — Chief semi-major axis (km).
///
/// # Invariants
///
/// - `n > 0`, `a > 0` (caller must derive from valid chief elements)
/// - Near-circular assumption: exact for `e = 0`.
///
/// # Errors
///
/// Returns [`AvoidanceError::DegenerateGeometry`] if `|δi| < COLA_MIN_ROE_MAGNITUDE`.
#[allow(clippy::similar_names)]
fn solve_crosstrack_single(
    delta_dix: f64,
    delta_diy: f64,
    n: f64,
    a: f64,
) -> Result<(Vector3<f64>, f64), AvoidanceError> {
    let di_mag = (delta_dix * delta_dix + delta_diy * delta_diy).sqrt();
    if di_mag < COLA_MIN_ROE_MAGNITUDE {
        return Err(AvoidanceError::DegenerateGeometry {
            de_mag: 0.0,
            di_mag,
        });
    }

    // Eq. 2.53 — optimal burn location from B matrix rows 4–5 inversion:
    //   B[4,2] = cos(u)/(na),  B[5,2] = sin(u)/(na)
    //   Align normal impulse with the δi direction:
    //   u_m = atan2(δiy, δix)
    let u_m = delta_diy.atan2(delta_dix);

    // Eq. 2.53 — normal impulse magnitude:
    //   δv_N = n·a·|δi|
    let dv_n = n * a * di_mag;

    Ok((Vector3::new(0.0, 0.0, dv_n), u_m.rem_euclid(TWO_PI)))
}

/// A candidate avoidance burn.
#[derive(Clone, Copy)]
struct Burn {
    /// Time from leg departure (s).
    elapsed_s: f64,
    /// Mean argument of latitude (rad).
    location_rad: f64,
    /// Delta-v in RIC frame (km/s).
    dv_ric: Vector3<f64>,
}

/// Time of the first pass on the planned leg that is closer than the target (s).
///
/// The pass being mitigated is the nearest one, which on a multi-orbit leg
/// need not be the first one that is too close. The start of the leg does not
/// count, because no burn on the leg can change it.
fn first_violating_pass_s(
    leg: &Path<'_>,
    poca: &ClosestApproach,
    config: &ColaConfig,
) -> Result<f64, AvoidanceError> {
    Ok(leg
        .distance_minima()?
        .iter()
        .filter(|m| m.at.elapsed_s > 0.0 && config.is_too_close(m.distance_km))
        .map(|m| m.at.elapsed_s)
        .fold(poca.elapsed_s, f64::min))
}

/// Burns that make the wanted ROE change before `deadline_s`, earliest first.
///
/// `sin u` and `cos u` both change sign half an orbit on, and so do the B
/// matrix terms used here (Eqs. 2.38, 2.44). The opposite impulse there makes
/// the same e/i vector change, which gives two opportunities per orbit. Later
/// orbits only repeat them closer to the pass.
fn burn_opportunities(
    dv_ric: Vector3<f64>,
    u_m: f64,
    u_0: f64,
    n: f64,
    deadline_s: f64,
) -> Vec<Burn> {
    let mut burns: Vec<Burn> = [(u_m, dv_ric), (u_m + PI, -dv_ric)]
        .into_iter()
        .map(|(u, dv_ric)| {
            let ahead_rad = (u - u_0).rem_euclid(TWO_PI);
            // Rounding can turn "right at departure" into a full orbit later.
            let ahead_rad = if TWO_PI - ahead_rad < COLA_LOCATION_TOL_RAD {
                0.0
            } else {
                ahead_rad
            };
            // Right at departure it would merge with the departure burn.
            let elapsed_s = (ahead_rad / n).max(COLA_MIN_COAST_S);
            Burn { elapsed_s, location_rad: (u_0 + n * elapsed_s).rem_euclid(TWO_PI), dv_ric }
        })
        .filter(|b| b.elapsed_s < deadline_s)
        .collect();
    burns.sort_by(|a, b| a.elapsed_s.total_cmp(&b.elapsed_s));
    burns
}

/// Scale a burn until the re-propagated leg clears the target.
///
/// Distance-ratio scaling is linear, so a single pass is only approximate. The
/// deputy keeps coming back to where it fired, so past some size a larger burn
/// gains nothing and a target beyond that is out of reach.
///
/// Returns the burn with the closest distance after it (km).
fn refine_burn(
    burn: Burn,
    leg: &Path<'_>,
    duration_s: f64,
    config: &ColaConfig,
) -> Result<(Burn, f64), AvoidanceError> {
    let mut burn = burn;
    let mut distance_km = 0.0;
    for _ in 0..=COLA_MAX_ITERATIONS {
        let required_km_s = burn.dv_ric.norm();
        // Scaling from a distance of zero gives infinity or NaN.
        if !required_km_s.is_finite() || required_km_s > config.max_dv_km_s {
            return Err(AvoidanceError::ExceedsBudget {
                required_km_s,
                budget_km_s: config.max_dv_km_s,
            });
        }
        let after = state_after_burn(leg, &burn.dv_ric, burn.elapsed_s)?;
        distance_km =
            Path::coast(after, duration_s - burn.elapsed_s, leg.propagator()).min_distance_km()?;
        if !config.is_too_close(distance_km) {
            return Ok((burn, distance_km));
        }
        burn.dv_ric *= COLA_AIM_FACTOR * config.target_distance_km / distance_km;
    }
    Err(AvoidanceError::NoConvergence {
        iterations: COLA_MAX_ITERATIONS,
        residual_km: config.target_distance_km - distance_km,
    })
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Compute a collision avoidance maneuver for a predicted close approach.
///
/// Given a POCA that violates the safety threshold, designs the minimum-fuel
/// impulsive maneuver to achieve the target separation distance. The deputy does
/// not return to its planned path after it. [`apply_cola`](super::apply_cola)
/// adds the burn that does.
///
/// # Algorithm
///
/// 1. Guard: skip if POCA already satisfies threshold.
/// 2. Classify correction type from POCA geometry and ROE magnitudes.
/// 3. Compute required ROE change via distance-ratio scaling.
/// 4. Apply analytical inverse GVE solution.
/// 5. Find the burn locations that come up before the first pass that is too
///    close, while the deputy is still outside the target distance. A later burn
///    cannot prevent it. The end of the leg counts as a pass.
/// 6. Refine each by re-propagation and return the cheapest one that clears
///    the rest of the leg, its end included.
///
/// # Arguments
///
/// * `poca` - Predicted closest approach to mitigate
/// * `roe` - ROE state at leg departure (post-departure-burn)
/// * `chief_mean` - Chief mean elements at leg departure
/// * `departure_epoch` - Epoch of leg departure
/// * `tof_s` - Time of flight for the leg (seconds)
/// * `model` - Propagation model
/// * `config` - COLA configuration (target distance, budget)
///
/// # Errors
///
/// Returns [`AvoidanceError`] if:
/// - POCA already satisfies threshold (`NoPocaViolation`)
/// - The closest approach is the start of the leg (`StartsTooClose`)
/// - Required delta-v exceeds budget (`ExceedsBudget`)
/// - ROE geometry is degenerate (`DegenerateGeometry`)
/// - No burn location comes up before the first violating pass
///   (`NoBurnOpportunity`)
/// - Refinement does not converge (`NoConvergence`)
/// - Propagation fails
pub fn compute_avoidance(
    poca: &ClosestApproach,
    roe: &QuasiNonsingularROE,
    chief_mean: &MeanElements,
    departure_epoch: Epoch,
    tof_s: f64,
    model: &PropagationModel,
    config: &ColaConfig,
) -> Result<AvoidanceManeuver, AvoidanceError> {
    let departure = DepartureState { roe: *roe, chief: *chief_mean, epoch: departure_epoch };
    let BurnOptions { first, second } =
        avoidance_options(poca, &departure, tof_s, model, config)?;
    // The two burns shift the deputy in-track in opposite directions, so they
    // can need different amounts of delta-v. Report the earliest one's failure.
    match (first, second) {
        (Ok(a), Some(Ok(b))) if b.fuel_cost_km_s < a.fuel_cost_km_s => Ok(b),
        (Err(_), Some(Ok(b))) => Ok(b),
        (first, _) => first,
    }
}

/// The burns that can prevent a pass, earliest first. There is one or two.
pub(super) struct BurnOptions {
    pub(super) first: Result<AvoidanceManeuver, AvoidanceError>,
    pub(super) second: Option<Result<AvoidanceManeuver, AvoidanceError>>,
}

/// Every burn of [`compute_avoidance`], before the cheapest one is picked.
#[allow(clippy::similar_names)]
pub(super) fn avoidance_options(
    poca: &ClosestApproach,
    departure: &DepartureState,
    tof_s: f64,
    model: &PropagationModel,
    config: &ColaConfig,
) -> Result<BurnOptions, AvoidanceError> {
    let DepartureState { roe, chief: chief_mean, epoch: departure_epoch } = departure;
    if !config.is_too_close(poca.distance_km) {
        return Err(AvoidanceError::NoPocaViolation {
            poca_km: poca.distance_km,
            threshold_km: config.target_distance_km,
        });
    }

    if poca.is_at_leg_start() {
        return Err(AvoidanceError::StartsTooClose { distance_km: poca.distance_km });
    }

    let de_mag = roe.de_magnitude();
    let di_mag = roe.di_magnitude();
    let n = chief_mean.mean_motion().map_err(|e| {
        AvoidanceError::PropagationFailure(PropagationError::KeplerFailure(e))
    })?;
    let a = chief_mean.a_km;

    if de_mag < COLA_MIN_ROE_MAGNITUDE && di_mag < COLA_MIN_ROE_MAGNITUDE {
        return Err(AvoidanceError::DegenerateGeometry { de_mag, di_mag });
    }

    let correction_type = classify_correction(poca, roe);

    // Distance-ratio scaling: POCA distance scales linearly with ROE magnitude
    // (via Eq. 2.17 T-matrix mapping), so the required ROE change is:
    //   Δ(δe) = δe · (d_target/d_poca − 1)
    //   Δ(δi) = δi · (d_target/d_poca − 1)
    let scale = config.target_distance_km / poca.distance_km;

    let (dv_ric, u_m) = match correction_type {
        // Eq. 2.41: single radial impulse for eccentricity correction
        CorrectionType::InPlane => {
            let delta_dex = roe.dex * (scale - 1.0);
            let delta_dey = roe.dey * (scale - 1.0);
            solve_inplane_eccentricity_only(delta_dex, delta_dey, n, a)?
        }
        // Eq. 2.53: single normal impulse for inclination correction
        CorrectionType::CrossTrack => {
            let delta_dix = roe.dix * (scale - 1.0);
            let delta_diy = roe.diy * (scale - 1.0);
            solve_crosstrack_single(delta_dix, delta_diy, n, a)?
        }
        // Eq. 2.56: combined e + i correction — superpose Eq. 2.41 and Eq. 2.53
        // at the in-plane burn location (radial + normal impulse)
        CorrectionType::Combined => {
            let delta_dex = roe.dex * (scale - 1.0);
            let delta_dey = roe.dey * (scale - 1.0);
            let delta_dix = roe.dix * (scale - 1.0);
            let delta_diy = roe.diy * (scale - 1.0);

            // In-plane component (Eq. 2.41)
            let (dv_ip, u_m_ip) = solve_inplane_eccentricity_only(delta_dex, delta_dey, n, a)?;

            // Cross-track component (Eq. 2.53)
            let (dv_ct, _u_m_ct) = solve_crosstrack_single(delta_dix, delta_diy, n, a)?;

            // Combine at in-plane burn location
            let dv_combined = Vector3::new(dv_ip.x, dv_ip.y, dv_ct.z);
            (dv_combined, u_m_ip)
        }
    };

    let fuel_cost = dv_ric.norm();
    // Scaling from a distance of zero gives infinity or NaN.
    if !fuel_cost.is_finite() || fuel_cost > config.max_dv_km_s {
        return Err(AvoidanceError::ExceedsBudget {
            required_km_s: fuel_cost,
            budget_km_s: config.max_dv_km_s,
        });
    }

    let leg = Path::coast(*departure, tof_s, model);
    let first_pass_s = first_violating_pass_s(&leg, poca, config)?;
    let opportunities = burn_opportunities(
        dv_ric,
        u_m,
        chief_mean.mean_arg_of_lat(),
        n,
        first_pass_s.min(tof_s),
    );

    // A burn fired inside the target distance comes too late as well.
    let mut in_time = Vec::with_capacity(opportunities.len());
    for burn in opportunities {
        if !config.is_too_close(distance_3d_km(&leg.state_at(burn.elapsed_s)?)) {
            in_time.push(burn);
        }
    }

    let mut options = in_time.into_iter().map(|burn| {
        refine_burn(burn, &leg, tof_s, config).map(|(burn, post_avoidance_poca_km)| {
            AvoidanceManeuver {
                epoch: *departure_epoch + Duration::from_seconds(burn.elapsed_s),
                dv_ric_km_s: burn.dv_ric,
                maneuver_location_rad: burn.location_rad,
                post_avoidance_poca_km,
                fuel_cost_km_s: burn.dv_ric.norm(),
                correction_type,
                leg_index: poca.leg_index,
            }
        })
    });
    let first =
        options.next().ok_or(AvoidanceError::NoBurnOpportunity { first_pass_s })?;
    Ok(BurnOptions { first, second: options.next() })
}

// ===========================================================================
// Tests
// ===========================================================================

#[cfg(test)]
mod tests {
    // Tests intentionally mirror D'Amico paper symbols (δe/δi components,
    // burn magnitudes, derived deltas) for equation traceability; renaming
    // to satisfy `similar_names` would break the paper-to-code mapping
    // required by Codebase Published-method fidelity and Traceability rules.
    #![allow(clippy::similar_names)]

    use super::*;
    use crate::elements::gve::apply_maneuver;
    use crate::mission::closest_approach::{find_closest_approaches, ClosestApproach};
    use crate::test_helpers::{
        damico_table21_case1_roe, damico_table21_chief, propagate_test_trajectory_at, test_epoch,
    };
    use crate::mission::avoidance::types::COLA_DISTANCE_TOL_KM;

    /// Analytical formula tolerance: exact analytical inversion of B matrix.
    /// Operations are O(1e-16) precision; 1e-10 provides wide margin.
    const ANALYTICAL_TOL: f64 = 1e-10;

    /// D'Amico Table 2.2 cost validation tolerance (km/s).
    /// Accounts for linearization assumption mismatch.
    const TABLE_22_TOL_KM_S: f64 = 1e-4;

    // -----------------------------------------------------------------------
    // Test 1: pure eccentricity rotation (Eq. 2.41)
    // -----------------------------------------------------------------------

    #[test]
    fn pure_eccentricity_rotation_eq241() {
        let chief = damico_table21_chief();
        let n = chief.mean_motion().unwrap();
        let a = chief.a_km;

        // Desired eccentricity change: 100m/a in dey direction
        let delta_dey = 0.100 / a;
        let delta_dex = 0.0;
        let de_mag = (delta_dex * delta_dex + delta_dey * delta_dey).sqrt();

        let (dv, _u_m) = solve_inplane_eccentricity_only(delta_dex, delta_dey, n, a).unwrap();

        // |dv_r| should equal n * a * delta_de (Eq. 2.41)
        let expected_dv = n * a * de_mag;
        assert!(
            (dv.x.abs() - expected_dv).abs() < ANALYTICAL_TOL,
            "|dv_r| = {}, expected n*a*de = {expected_dv}",
            dv.x.abs()
        );
    }

    // -----------------------------------------------------------------------
    // Test 2: double-impulse cost (Eq. 2.52)
    // -----------------------------------------------------------------------

    /// D'Amico Eqs. 2.50-2.52: two along-track impulses at ξ and ξ+π.
    /// Total cost = n·a·δe/2, which is half the single-impulse cost.
    #[test]
    fn double_impulse_cost_eq252() {
        let chief = damico_table21_chief();
        let n = chief.mean_motion().unwrap();
        let a = chief.a_km;

        let delta_dey = 0.100 / a;
        let delta_dex = 0.0;
        let de_mag = (delta_dex * delta_dex + delta_dey * delta_dey).sqrt();

        // Per D'Amico Eqs. 2.50-2.51, the two along-track burns fire at
        // argument-of-latitude u = ξ and u = ξ + π, where ξ = atan2(δey, δex).
        // Only the burn magnitudes are needed here because this test validates
        // the Eq. 2.52 cost formula, not a solver's output timing.
        let dv_mag = n * a * de_mag / 4.0;
        let dv1 = Vector3::new(0.0, dv_mag, 0.0);
        let dv2 = Vector3::new(0.0, -dv_mag, 0.0);

        // Total cost = |dv1| + |dv2| = n*a*de/4 + n*a*de/4 = n*a*de/2 (Eq. 2.52)
        let total_cost = dv1.norm() + dv2.norm();
        let expected_cost = n * a * de_mag / 2.0;

        assert!(
            (total_cost - expected_cost).abs() < ANALYTICAL_TOL,
            "double-impulse cost = {total_cost}, expected n*a*de/2 = {expected_cost}"
        );

        // Should be half the single-impulse cost
        let single_cost = n * a * de_mag;
        assert!(
            (total_cost - single_cost / 2.0).abs() < ANALYTICAL_TOL,
            "double cost should be half of single: {total_cost} vs {}", single_cost / 2.0
        );
    }

    // -----------------------------------------------------------------------
    // Test 3: cross-track single impulse (Eq. 2.53)
    // -----------------------------------------------------------------------

    #[test]
    fn crosstrack_single_eq253() {
        let chief = damico_table21_chief();
        let n = chief.mean_motion().unwrap();
        let a = chief.a_km;

        let delta_diy = 0.100 / a;
        let delta_dix = 0.0;
        let di_mag = (delta_dix * delta_dix + delta_diy * delta_diy).sqrt();

        let (dv, u_m) = solve_crosstrack_single(delta_dix, delta_diy, n, a).unwrap();

        // |dv_n| should equal n * a * delta_di (Eq. 2.53)
        let expected_dv = n * a * di_mag;
        assert!(
            (dv.z.abs() - expected_dv).abs() < ANALYTICAL_TOL,
            "|dv_n| = {}, expected n*a*di = {expected_dv}",
            dv.z.abs()
        );

        // u_m should be atan2(delta_diy, delta_dix)
        let expected_u_m = delta_diy.atan2(delta_dix).rem_euclid(TWO_PI);
        assert!(
            (u_m - expected_u_m).abs() < ANALYTICAL_TOL,
            "u_m = {u_m}, expected atan2 = {expected_u_m}"
        );
    }

    // -----------------------------------------------------------------------
    // Test 4: post-avoidance POCA exceeds threshold
    // -----------------------------------------------------------------------

    #[test]
    fn post_avoidance_poca_exceeds_threshold() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe();
        let epoch = test_epoch();
        let model = PropagationModel::J2Stm;
        let tof_s = chief.period().unwrap();

        // First compute the actual POCA
        let departure = DepartureState { roe, chief, epoch };
        let pocas = find_closest_approaches(&departure, tof_s, &model, 0).unwrap();

        let min_poca = ClosestApproach::nearest(&pocas).unwrap();

        // Set target well above actual POCA
        let target = min_poca.distance_km * 2.0;
        let config = ColaConfig {
            target_distance_km: target,
            max_dv_km_s: 1.0,
        };

        let result = compute_avoidance(min_poca, &roe, &chief, epoch, tof_s, &model, &config);

        match result {
            Ok(maneuver) => {
                assert!(
                    maneuver.post_avoidance_poca_km >= target - COLA_DISTANCE_TOL_KM,
                    "post-avoidance POCA = {} km should be >= target {} km (within COLA tol = {} km)",
                    maneuver.post_avoidance_poca_km,
                    target,
                    COLA_DISTANCE_TOL_KM,
                );
            }
            Err(AvoidanceError::NoPocaViolation { .. }) => {
                // This can happen if the actual POCA is already above threshold
                // after re-computation; acceptable
            }
            Err(e) => panic!("unexpected error: {e}"),
        }
    }

    // -----------------------------------------------------------------------
    // Test 5: budget exceeded returns error
    // -----------------------------------------------------------------------

    #[test]
    fn budget_exceeded_returns_error() {
        let chief = damico_table21_chief();
        let roe = damico_table21_case1_roe();
        let epoch = test_epoch();
        let model = PropagationModel::J2Stm;
        let tof_s = chief.period().unwrap();

        let departure = DepartureState { roe, chief, epoch };
        let pocas = find_closest_approaches(&departure, tof_s, &model, 0).unwrap();

        let min_poca = ClosestApproach::nearest(&pocas).unwrap();

        // Tiny budget that cannot accommodate any correction
        let config = ColaConfig {
            target_distance_km: min_poca.distance_km * 10.0,
            max_dv_km_s: 1e-10,
        };

        let result = compute_avoidance(min_poca, &roe, &chief, epoch, tof_s, &model, &config);
        assert!(
            matches!(result, Err(AvoidanceError::ExceedsBudget { .. })),
            "tiny budget should return ExceedsBudget, got {result:?}"
        );
    }

    // -----------------------------------------------------------------------
    // Burn timing: a returned burn must clear the whole leg, not only the
    // part after it
    // -----------------------------------------------------------------------

    /// Distance at every point of a dense sampling of a coast, independent of the
    /// search under test.
    fn sampled_distances(
        roe: &QuasiNonsingularROE,
        chief: &MeanElements,
        epoch: Epoch,
        duration_s: f64,
    ) -> Vec<f64> {
        propagate_test_trajectory_at(roe, chief, epoch, duration_s, 1000)
            .iter()
            .map(distance_3d_km)
            .collect()
    }

    #[test]
    fn burn_at_departure_survives_angle_rounding() {
        let u_0 = 1.0;
        let burns = burn_opportunities(Vector3::x(), u_0 - 1e-15, u_0, 1e-3, 1000.0);
        assert_eq!(burns.len(), 1, "the other location is half an orbit away");
        assert!(burns[0].elapsed_s <= COLA_MIN_COAST_S, "burn at {} s", burns[0].elapsed_s);
    }

    #[test]
    fn avoidance_burn_precedes_every_violating_pass() {
        let model = PropagationModel::J2Stm;
        let epoch = test_epoch();
        let config = ColaConfig {
            target_distance_km: 0.3,
            max_dv_km_s: 0.01,
        };
        let base = damico_table21_chief();
        let a = base.a_km;
        let mut solved = 0;
        let mut no_time = 0;

        for phase_step in 0..12 {
            for periods in [0.4, 0.8, 1.5, 3.0] {
                for dlambda_km in [0.0, 0.4] {
                    let mut chief = base;
                    chief.mean_anomaly_rad =
                        (base.mean_anomaly_rad + f64::from(phase_step) * TWO_PI / 12.0)
                            .rem_euclid(TWO_PI);
                    let roe = QuasiNonsingularROE {
                        da: 0.0,
                        dlambda: dlambda_km / a,
                        dex: 0.08 / a,
                        dey: 0.12 / a,
                        dix: 0.03 / a,
                        diy: 0.05 / a,
                    };
                    let tof_s = periods * chief.period().unwrap();
                    let label = format!("phase {phase_step}, {periods} periods, {dlambda_km} km");

                    let departure = DepartureState { roe, chief, epoch };
                    let pocas = find_closest_approaches(&departure, tof_s, &model, 0).unwrap();
                    // A leg that starts too close cannot be cleared from its start.
                    if pocas.iter().any(|p| {
                        p.is_at_leg_start() && p.distance_km < config.target_distance_km
                    }) {
                        continue;
                    }
                    let Some(nearest) = ClosestApproach::nearest(&pocas)
                        .filter(|p| p.distance_km < config.target_distance_km)
                    else {
                        continue;
                    };

                    let m = match compute_avoidance(
                        nearest, &roe, &chief, epoch, tof_s, &model, &config,
                    ) {
                        Ok(m) => m,
                        Err(AvoidanceError::NoBurnOpportunity { .. }) => {
                            no_time += 1;
                            continue;
                        }
                        Err(_) => continue,
                    };
                    solved += 1;

                    let burn_s = (m.epoch - epoch).to_seconds();
                    assert!(burn_s >= 0.0 && burn_s < tof_s, "{label}: burn at {burn_s} s");

                    // The impulse only does its job at the location it was solved for.
                    let n = chief.mean_motion().unwrap();
                    let u_at_burn = chief.mean_arg_of_lat() + n * burn_s;
                    let off_location = (u_at_burn - m.maneuver_location_rad).sin().abs()
                        + (1.0 - (u_at_burn - m.maneuver_location_rad).cos());
                    assert!(off_location < 1e-6, "{label}: burn is away from its location");

                    for d in sampled_distances(&roe, &chief, epoch, burn_s) {
                        assert!(
                            d >= config.target_distance_km,
                            "{label}: passes at {d} km before the burn at {burn_s} s"
                        );
                    }

                    let at_burn = model.propagate(&roe, &chief, epoch, burn_s).unwrap();
                    let chief_at_burn = at_burn.chief_mean;
                    let post_burn =
                        apply_maneuver(&at_burn.roe, &m.dv_ric_km_s, &chief_at_burn).unwrap();
                    for d in sampled_distances(&post_burn, &chief_at_burn, m.epoch, tof_s - burn_s) {
                        assert!(
                            d >= config.target_distance_km - COLA_DISTANCE_TOL_KM,
                            "{label}: passes at {d} km after the burn"
                        );
                    }
                }
            }
        }
        assert!(solved > 0 && no_time > 0, "solved {solved}, no time {no_time}");
    }

    // -----------------------------------------------------------------------
    // Test 6: D'Amico Table 2.2 analytical cost validation
    // -----------------------------------------------------------------------

    #[test]
    fn damico_table22_validation() {
        let chief = damico_table21_chief();
        let n = chief.mean_motion().unwrap();
        let a = chief.a_km;

        // For da=0, Eq. 2.44: single-impulse cost = n*a*de (with da=0 → no drift correction)
        // Using the Table 2.1 Case 1 ROE: dex=0, dey=400m/a
        let dey = 0.400 / a;
        let dex = 0.0_f64;
        let de = (dex * dex + dey * dey).sqrt();

        // Expected cost = n * a * sqrt(de^2 - (3/4)*da^2), with da=0 → n*a*de
        let expected_cost = n * a * de;

        // Verify via solve function
        let (dv, _u_m) = solve_inplane_eccentricity_only(dex, dey, n, a).unwrap();
        let actual_cost = dv.norm();

        assert!(
            (actual_cost - expected_cost).abs() < TABLE_22_TOL_KM_S,
            "single-impulse cost = {actual_cost} km/s, expected n*a*de = {expected_cost} km/s"
        );
    }
}
