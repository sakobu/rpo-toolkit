//! nyx-space adapter: almanac management, force model dynamics, coordinate conversions,
//! and full-physics propagation wrappers.

use rpo_core::constants::MU_EARTH;

/// Earth J2000 frame for anise orbit construction.
///
/// Scoped to `nyx_bridge` because this constant depends on the `anise` crate,
/// which is only needed by the numerical (nyx) engine — not the analytical
/// STM-based engine.
pub(crate) const EARTH_J2000: anise::prelude::Frame = anise::prelude::Frame {
    ephemeris_id: 399,
    orientation_id: 1,
    mu_km3_s2: Some(MU_EARTH),
    shape: None,
    force_inertial: false,
    frozen_epoch: None,
};

mod almanac;
mod closest_distance;
mod conversions;
mod dynamics;
mod errors;
mod flown_path;
mod flown_safety;
mod propagate;

// External surface — consumed by rpo-cli, rpo-api, rpo-wasm, or integration tests.
pub use almanac::{load_default_almanac, load_full_almanac};
#[cfg(feature = "test-support")]
pub use almanac::shared_almanac_for_tests;
pub use dynamics::{build_full_physics_dynamics, extract_drag_rates, j2_gravity};
pub use errors::NyxBridgeError;
pub use propagate::nyx_propagate_segment;

// Internal surface — only used inside rpo-nyx.
pub(crate) use closest_distance::{min_distance_3d_km, sample_plan, SamplePlan};
pub(crate) use conversions::state_to_orbit;
pub(crate) use flown_path::state_on_path;
pub(crate) use flown_safety::{FlownSafetySamples, pair_samples};
pub(crate) use propagate::{
    ChiefDeputySnapshot, TimedState, apply_impulse, fly_both, propagate_final_state,
    propagate_segment_stepwise, query_anise_eclipse, query_anise_sun};
