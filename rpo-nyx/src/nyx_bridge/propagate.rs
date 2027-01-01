//! Nyx-space propagation wrappers, impulse application, and safety state construction.

use std::panic::resume_unwind;
use std::sync::Arc;

use anise::constants::frames::{SUN_J2000, EARTH_J2000 as ANISE_EARTH_J2000};
use anise::prelude::{Almanac, Frame, Orbit};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use nyx_space::md::prelude::{Propagator, SpacecraftDynamics};

use serde::Serialize;

use rpo_core::elements::mean_osculating::state_to_mean;
use rpo_core::elements::eci_ric_dcm::{eci_to_ric_relative, ric_to_eci_dv, DcmError};
use rpo_core::elements::roe::compute_roe;
use rpo_core::propagation::propagator::PropagatedState;
use rpo_core::types::{SpacecraftConfig, StateVector};

use super::errors::NyxBridgeError;
use super::conversions::{config_to_spacecraft, spacecraft_to_state};

/// An ECI state vector at a specific elapsed time from propagation start.
///
/// Replaces bare `(f64, StateVector)` tuples to satisfy the naming
/// rule: public/crate-visible quantities with physical units must carry unit
/// suffixes in their field names.
#[derive(Debug, Clone)]
pub struct TimedState {
    /// Elapsed time since propagation start (seconds).
    pub elapsed_s: f64,
    /// ECI state at this time.
    pub state: StateVector,
}

/// A chief/deputy ECI state pair at a specific elapsed time.
///
/// Used to pass time-tagged chief-deputy snapshots to safety analysis
/// routines where both states share the same elapsed-time reference.
#[derive(Debug, Clone, Serialize)]
pub struct ChiefDeputySnapshot {
    /// Elapsed time since mission/leg start (seconds).
    pub elapsed_s: f64,
    /// Chief ECI state at this time.
    pub chief: StateVector,
    /// Deputy ECI state at this time.
    pub deputy: StateVector,
}

/// Query ANISE for the solar eclipse percentage and Sun position at a given epoch.
///
/// Uses `almanac.solar_eclipsing()` with Earth as the eclipsing body for eclipse
/// percentage, and `almanac.translate(SUN_J2000, ...)` for the Sun position vector.
///
/// # Arguments
///
/// * `spacecraft_orbit` — Spacecraft as an ANISE `Orbit` in J2000
/// * `earth_frame` — Earth frame with radius info (from `almanac.frame_info(...)`)
/// * `almanac` — Full-physics ANISE almanac (from `load_full_almanac`)
///
/// # Returns
///
/// `(eclipse_percentage, sun_position_eci_km)` where `eclipse_percentage` is 0–100
/// and `sun_position_eci_km` is the Sun's geocentric ECI J2000 position in km.
///
/// # Errors
///
/// Returns [`NyxBridgeError`] if the eclipse or ephemeris query fails.
pub fn query_anise_eclipse(
    spacecraft_orbit: Orbit,
    earth_frame: Frame,
    almanac: &Arc<Almanac>,
) -> Result<(f64, Vector3<f64>), NyxBridgeError> {
    // Eclipse percentage via ANISE conical shadow model
    let occultation = almanac
        .solar_eclipsing(earth_frame, spacecraft_orbit, None)
        .map_err(|e| NyxBridgeError::AlmanacLoad {
            source: Box::new(e),
        })?;

    Ok((occultation.percentage, query_anise_sun(spacecraft_orbit.epoch, almanac)?))
}

/// Query ANISE for the Sun's geocentric ECI J2000 position (km), from the
/// DE440s ephemeris.
///
/// # Errors
///
/// Returns [`NyxBridgeError::EphemerisQuery`] if the almanac has no Sun position
/// at `epoch`.
pub(crate) fn query_anise_sun(
    epoch: Epoch,
    almanac: &Arc<Almanac>,
) -> Result<Vector3<f64>, NyxBridgeError> {
    let sun = almanac
        .translate(SUN_J2000, ANISE_EARTH_J2000, epoch, None)
        .map_err(|e| NyxBridgeError::EphemerisQuery {
            source: Box::new(e),
        })?;
    Ok(Vector3::new(sun.radius_km.x, sun.radius_km.y, sun.radius_km.z))
}

/// Propagate a spacecraft through nyx for a given duration, returning
/// the final state. Optionally returns intermediate states at evenly-spaced
/// sample times.
///
/// When `n_samples` is 0, returns only the final state.
/// When `n_samples` > 0, returns `n_samples + 1` points (initial + samples).
///
/// # Invariants
/// - `sv` must represent a bound orbit (`e < 1`, `a > 0`)
/// - `duration_s` must be finite and positive
///
/// # Errors
/// Returns [`NyxBridgeError::Propagation`] if nyx propagation fails.
pub fn nyx_propagate_segment(
    sv: &StateVector,
    duration_s: f64,
    n_samples: u32,
    config: &SpacecraftConfig,
    dynamics: SpacecraftDynamics,
    almanac: &Arc<Almanac>,
) -> Result<Vec<TimedState>, NyxBridgeError> {
    propagate_segment_stepwise(sv, duration_s, n_samples, config, dynamics, almanac, &|_| Ok(()))
}

/// Called after each propagated step with its duration in seconds. An error
/// stops the propagation.
pub(crate) type StepHook<'a> = &'a (dyn Fn(f64) -> Result<(), NyxBridgeError> + Sync);

/// [`nyx_propagate_segment`] that calls `on_step` after each sample, or once at
/// the end when `n_samples` is 0.
///
/// # Errors
/// Returns [`NyxBridgeError::Propagation`] if nyx propagation fails, or the
/// error of `on_step`.
pub(crate) fn propagate_segment_stepwise(
    sv: &StateVector,
    duration_s: f64,
    n_samples: u32,
    config: &SpacecraftConfig,
    dynamics: SpacecraftDynamics,
    almanac: &Arc<Almanac>,
    on_step: StepHook<'_>,
) -> Result<Vec<TimedState>, NyxBridgeError> {
    let times_s: Vec<f64> = if n_samples == 0 {
        vec![0.0, duration_s]
    } else {
        (0..=n_samples).map(|i| duration_s * f64::from(i) / f64::from(n_samples)).collect()
    };
    let mut results = propagate_through(sv, &times_s, config, dynamics, almanac, on_step)?;
    if n_samples == 0 {
        results.remove(0);
    }
    Ok(results)
}

/// Propagate a spacecraft through given times and return its state at each.
/// Calls `on_step` after each step with its duration.
///
/// # Invariants
/// - `sv` must represent a bound orbit (`e < 1`, `a > 0`)
/// - `times_s` counts from `sv`, starts at 0 and increases
///
/// # Errors
/// Returns [`NyxBridgeError::Propagation`] if nyx propagation fails, or the
/// error of `on_step`.
pub(crate) fn propagate_through(
    sv: &StateVector,
    times_s: &[f64],
    config: &SpacecraftConfig,
    dynamics: SpacecraftDynamics,
    almanac: &Arc<Almanac>,
    on_step: StepHook<'_>,
) -> Result<Vec<TimedState>, NyxBridgeError> {
    let propagator = Propagator::default(dynamics);
    let mut results = Vec::with_capacity(times_s.len());
    results.push(TimedState { elapsed_s: 0.0, state: *sv });
    let mut current = *sv;
    for pair in times_s.windows(2) {
        let step_s = pair[1] - pair[0];
        let end = propagator
            .with(config_to_spacecraft(&current, config), almanac.clone())
            .for_duration(Duration::from_seconds(step_s))?;
        current = spacecraft_to_state(&end);
        results.push(TimedState { elapsed_s: pair[1], state: current });
        on_step(step_s)?;
    }
    Ok(results)
}

/// Longest arc flown by [`propagate_final_state`] between two calls of its
/// step hook (s).
const FINAL_STATE_STEP_S: f64 = 120.0;

/// Propagate a spacecraft and return only its final state, calling `on_step`
/// at least every [`FINAL_STATE_STEP_S`] of flight.
///
/// # Invariants
/// - `initial` must represent a bound orbit (`e < 1`, `a > 0`)
/// - `duration_s` must be finite and positive
///
/// # Errors
/// Returns [`NyxBridgeError::Propagation`] if nyx propagation fails, or the
/// error of `on_step`.
pub(crate) fn propagate_final_state(
    initial: &StateVector,
    duration_s: f64,
    config: &SpacecraftConfig,
    dynamics: &SpacecraftDynamics,
    almanac: &Arc<Almanac>,
    on_step: StepHook<'_>,
) -> Result<StateVector, NyxBridgeError> {
    let mut current = *initial;
    let mut elapsed_s = 0.0_f64;

    while elapsed_s < duration_s {
        let step_s = (duration_s - elapsed_s).min(FINAL_STATE_STEP_S);
        current = propagate_segment_stepwise(
            &current,
            step_s,
            0,
            config,
            dynamics.clone(),
            almanac,
            on_step,
        )?
        .last()
        .ok_or(NyxBridgeError::EmptyResult)?
        .state;
        elapsed_s += step_s;
    }

    Ok(current)
}

/// Apply an impulsive Δv (in RIC frame) to the deputy spacecraft.
///
/// Converts the Δv from the chief-centered RIC frame to ECI via [`ric_to_eci_dv`]
/// and adds it to the deputy's velocity. Position and epoch are unchanged.
///
/// # Invariants
/// - `chief.position_eci_km` must be non-zero (for RIC frame definition)
/// - `chief` angular momentum must be non-zero
///
/// # Errors
/// Returns [`DcmError`] if the RIC frame cannot be constructed.
pub fn apply_impulse(
    deputy: &StateVector,
    chief: &StateVector,
    dv_ric_km_s: &Vector3<f64>,
) -> Result<StateVector, DcmError> {
    let dv_eci = ric_to_eci_dv(dv_ric_km_s, chief)?;
    Ok(StateVector {
        epoch: deputy.epoch,
        position_eci_km: deputy.position_eci_km,
        velocity_eci_km_s: deputy.velocity_eci_km_s + dv_eci,
    })
}

/// Fly chief and deputy at the same time, each on its own thread.
///
/// Uses plain threads because a flight takes long enough to fill a shared
/// thread pool: another run would then wait in its queue, where it cannot see
/// that it was cancelled.
///
/// # Panics
/// Passes on a panic of `fly_deputy`.
pub(crate) fn fly_both<C, D: Send>(
    fly_chief: impl FnOnce() -> C,
    fly_deputy: impl FnOnce() -> D + Send,
) -> (C, D) {
    std::thread::scope(|scope| {
        let deputy = scope.spawn(fly_deputy);
        let chief = fly_chief();
        (chief, deputy.join().unwrap_or_else(|panic| resume_unwind(panic)))
    })
}

/// Build [`PropagatedState`] entries from chief/deputy ECI pairs for safety analysis.
///
/// For each pair, converts ECI states to mean elements, computes QNS ROE,
/// and computes the RIC relative state. The ROE are those of the mean elements, so
/// that the e/i separation is free of short-period J2 oscillation and comparable
/// with the planned one.
///
/// # Invariants
/// - Each `StateVector` in the input must represent a valid ECI state with
///   non-zero position (required for the element conversion and RIC
///   frame construction)
/// - Each pair must represent a bound orbit (`e < 1`, `a > 0`)
///
/// # Errors
/// Returns [`NyxBridgeError::Conversion`] if the mean elements cannot be computed.
pub fn build_nyx_safety_states(
    chief_deputy_pairs: &[ChiefDeputySnapshot],
) -> Result<Vec<PropagatedState>, NyxBridgeError> {
    chief_deputy_pairs
        .iter()
        .map(|snapshot| {
            let chief_mean = state_to_mean(&snapshot.chief)?;
            let deputy_mean = state_to_mean(&snapshot.deputy)?;
            let roe = compute_roe(&chief_mean, &deputy_mean)?;
            let ric = eci_to_ric_relative(&snapshot.chief, &snapshot.deputy)?;
            Ok(PropagatedState {
                epoch: snapshot.chief.epoch,
                roe,
                chief_mean,
                ric,
                elapsed_s: snapshot.elapsed_s,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rpo_core::elements::eci_ric_dcm::ric_to_eci_dv;
    use rpo_core::elements::mean_osculating::mean_to_state;
    use rpo_core::test_helpers::{iss_like_elements, test_epoch};

    /// Position must be unchanged after impulse (exact identity operation).
    /// 1e-15 is at machine epsilon level for km-scale positions.
    const IMPULSE_POSITION_TOL: f64 = 1e-15;

    /// Velocity error from RIC→ECI DCM transformation and addition.
    /// Machine-precision for km/s-scale velocities.
    const IMPULSE_VELOCITY_TOL: f64 = 1e-15;

    /// DCM orthogonality preserves Δv magnitude. 1e-14 accounts for
    /// two matrix-vector multiplications at machine precision.
    const DV_MAGNITUDE_PRESERVATION_TOL: f64 = 1e-14;

    /// Verify that `apply_impulse` correctly transforms RIC Δv to ECI and applies it.
    ///
    /// Checks: position unchanged, epoch unchanged, velocity changed by
    /// ECI-transformed Δv, Δv magnitude preserved (DCM orthogonality),
    /// zero Δv returns identical state.
    #[test]
    fn apply_impulse_preserves_position_and_epoch() {
        let epoch = test_epoch();
        let chief_ke = iss_like_elements();
        let chief_sv = mean_to_state(&chief_ke, epoch).unwrap();
        let deputy_sv = chief_sv;

        // Apply known RIC Δv
        let dv_ric = Vector3::new(0.001, -0.002, 0.0005);
        let result = apply_impulse(&deputy_sv, &chief_sv, &dv_ric).unwrap();

        // Position unchanged
        let pos_err = (result.position_eci_km - deputy_sv.position_eci_km).norm();
        assert!(pos_err < IMPULSE_POSITION_TOL, "position should be unchanged, error = {pos_err}");

        // Epoch unchanged
        assert_eq!(result.epoch, deputy_sv.epoch, "epoch should be unchanged");

        // Velocity changed by ECI-transformed Δv
        let dv_eci = ric_to_eci_dv(&dv_ric, &chief_sv).unwrap();
        let expected_vel = deputy_sv.velocity_eci_km_s + dv_eci;
        let vel_err = (result.velocity_eci_km_s - expected_vel).norm();
        assert!(vel_err < IMPULSE_VELOCITY_TOL, "velocity error = {vel_err}");

        // Δv magnitude preserved (DCM is orthogonal)
        let applied_dv_mag = (result.velocity_eci_km_s - deputy_sv.velocity_eci_km_s).norm();
        assert!(
            (applied_dv_mag - dv_ric.norm()).abs() < DV_MAGNITUDE_PRESERVATION_TOL,
            "Δv magnitude not preserved: {applied_dv_mag} vs {}",
            dv_ric.norm()
        );
    }

    /// Zero Δv should return an identical state (identity operation).
    #[test]
    fn apply_impulse_zero_dv_identity() {
        let epoch = test_epoch();
        let chief_ke = iss_like_elements();
        let chief_sv = mean_to_state(&chief_ke, epoch).unwrap();
        let deputy_sv = chief_sv;

        let result = apply_impulse(&deputy_sv, &chief_sv, &Vector3::zeros()).unwrap();
        let vel_err = (result.velocity_eci_km_s - deputy_sv.velocity_eci_km_s).norm();
        assert!(vel_err < IMPULSE_VELOCITY_TOL, "zero Δv should not change velocity");
    }
}
