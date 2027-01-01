//! WASM exports for orbital element conversions and orbit sampling.
//!
//! Thin glue over `rpo-core`. Exposes converting between state vectors and
//! osculating or mean elements, and sampling a closed orbit polyline directly from
//! those elements (for 3D rendering).

use wasm_bindgen::prelude::*;

use rpo_core::elements::{
    mean_to_state as core_mean_to_state, state_to_keplerian as core_state_to_keplerian,
    state_to_mean as core_state_to_mean,
};
use rpo_core::propagation::sample_orbit_eci as core_sample_orbit_eci;
use rpo_core::types::{KeplerianElements, MeanElements, StateVector};

use crate::error::{parse_epoch, WasmError};
use crate::frames::Vec3;

/// Convert an ECI state vector (km, km/s, epoch) to osculating Keplerian elements.
///
/// Wraps [`rpo_core::elements::state_to_keplerian`] (Vallado Algorithm 9). Edge
/// cases for near-circular and near-equatorial orbits are documented in the core
/// function; the WASM caller sees the same singular-axis fallbacks.
///
/// # Inputs
/// - `state` — ECI state (position km, velocity km/s, epoch UTC).
///
/// # Returns
/// - [`KeplerianElements`] — `a_km`, `e`, `i_rad`, `raan_rad`, `aop_rad`,
///   `mean_anomaly_rad`. Frontend callers reading `a_km` get the chief
///   semi-major axis directly without having to mirror `MU_EARTH` client-side.
///
/// # Errors
/// Returns [`WasmError`] with code `Frame` if the position vector is zero or
/// the orbit is unbound (specific energy ≥ 0).
#[wasm_bindgen]
pub fn state_to_keplerian(state: StateVector) -> Result<KeplerianElements, WasmError> {
    core_state_to_keplerian(&state).map_err(WasmError::from)
}

/// Mean orbital elements of a spacecraft from its ECI state.
///
/// Wraps [`rpo_core::elements::state_to_mean`], which removes the short-period
/// J2 oscillation. These are the elements that every `chief_mean`,
/// `chief_at_arrival` and ROE in this API refers to. For the orbit at one
/// instant, as drawn by `sample_orbit_eci`, use `state_to_keplerian`.
///
/// # Inputs
/// - `state` - ECI state (position km, velocity km/s, epoch UTC).
///
/// # Returns
/// - [`MeanElements`]
///
/// # Errors
/// Returns [`WasmError`] with code `Frame` if the position vector is zero, the
/// orbit is unbound, or it passes too deep inside Earth to have mean elements.
#[wasm_bindgen]
pub fn state_to_mean(state: StateVector) -> Result<MeanElements, WasmError> {
    core_state_to_mean(&state).map_err(WasmError::from)
}

/// ECI state of a spacecraft from its mean orbital elements at an epoch.
///
/// Wraps [`rpo_core::elements::mean_to_state`]. Turns the `chief_mean` of a
/// trajectory point into the chief position the mission eclipse uses.
///
/// # Inputs
/// - `mean` - mean elements (see `state_to_mean`).
/// - `epoch` - epoch of the elements, e.g. `"2024-01-01T00:00:00 UTC"`.
///
/// # Returns
/// - [`StateVector`] - ECI position (km), velocity (km/s) and epoch.
///
/// # Errors
/// Returns [`WasmError`] if the epoch cannot be parsed, or with code `Frame` if
/// the elements are invalid (non-positive semi-major axis or eccentricity
/// outside `[0, 1)`).
#[wasm_bindgen]
pub fn mean_to_state(mean: MeanElements, epoch: &str) -> Result<StateVector, WasmError> {
    let epoch = parse_epoch(epoch)?;
    core_mean_to_state(&mean, epoch).map_err(WasmError::from)
}

/// Sample one revolution of a Keplerian orbit as ECI positions.
///
/// Wraps [`rpo_core::propagation::sample_orbit_eci`]. Samples are uniform in
/// mean anomaly starting at the supplied `mean_anomaly_rad`, advancing by
/// `2π / n_points` per step. The polyline closes when consumers connect the
/// last point back to the first (the wrap maps to identical mean anomaly).
///
/// # Inputs
/// - `elements` — classical Keplerian elements (see `state_to_keplerian`).
/// - `n_points` — number of samples. Caller should use a smooth-curvature
///   value (e.g. 128); low counts produce visibly polygonal ellipses.
///
/// # Returns
/// - `[x, y, z]` positions in ECI (km), length `n_points`.
///
/// # Errors
/// Returns [`WasmError`] with code `Frame` if the elements are invalid
/// (non-positive semi-major axis or eccentricity outside `[0, 1)`).
#[wasm_bindgen]
pub fn sample_orbit_eci(
    elements: KeplerianElements,
    n_points: u32,
) -> Result<Vec<Vec3>, WasmError> {
    core_sample_orbit_eci(&elements, n_points)
        .map(|pts| pts.into_iter().map(Vec3::from).collect())
        .map_err(WasmError::from)
}
