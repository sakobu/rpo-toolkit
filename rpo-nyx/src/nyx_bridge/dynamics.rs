//! Force model construction and measurement of differential drag.

use std::sync::Arc;
use std::sync::atomic::AtomicBool;

use anise::constants::celestial_objects::{MOON, SUN};
use anise::constants::frames::IAU_EARTH_FRAME;
use anise::prelude::{Almanac, Frame};
use nyx_space::dynamics::{Drag, GravityField, PointMasses, SolarPressure};
use nyx_space::io::gravity::GravityFieldData;
use nyx_space::md::prelude::{OrbitalDynamics, SpacecraftDynamics};

use rpo_core::elements::mean_osculating::state_to_mean;
use rpo_core::elements::roe::compute_roe;
use rpo_core::propagation::{drag_sampling, fit_drag_rates, DragConfig};
use rpo_core::types::{SpacecraftConfig, StateVector};

use super::errors::NyxBridgeError;
use super::propagate::{fly_both, propagate_segment_stepwise};
use crate::run_control::check_cancel;

/// Fully normalized degree 2 zonal coefficient of the JGM-3 gravity field,
/// `C20 = -J2 / sqrt(5)`.
const JGM3_C20_NORMALIZED: f64 = -4.841_653_748_864_70e-4;

/// Measure the differential drag between two spacecraft in full physics.
///
/// Flies the chief, and a second spacecraft that starts from the same state with
/// the properties of the deputy, for the arc of [`drag_sampling`]. Gravity moves
/// both alike, so the separation that appears between them is the work of drag
/// alone, and [`fit_drag_rates`] turns it into rates. Two identical spacecraft
/// never separate and give exactly zero.
///
/// The position of the deputy is not needed. Density at a deputy a few kilometers
/// away differs by a few percent, and where it flies changes from leg to leg.
///
/// Differential solar radiation pressure acts on the surfaces too and ends up in
/// the same rates. It is a few percent of drag at 400 km and overtakes it at
/// roughly 600 to 800 km, depending on the spacecraft.
///
/// # Invariants
/// - `chief_initial` must be a bound orbit (`e < 1`, `a > 0`)
/// - `chief_config` and `deputy_config` must have a positive mass
/// - `almanac` must hold the kernels of `load_full_almanac`
///
/// # Errors
/// - [`NyxBridgeError::Cancelled`] once `cancel` is set, checked at every sample
/// - Otherwise [`NyxBridgeError`] if the dynamics setup, a propagation, an
///   element conversion or the fit fails
pub fn extract_drag_rates(
    chief_initial: &StateVector,
    chief_config: &SpacecraftConfig,
    deputy_config: &SpacecraftConfig,
    almanac: &Arc<Almanac>,
    cancel: &AtomicBool,
) -> Result<DragConfig, NyxBridgeError> {
    let chief_mean = state_to_mean(chief_initial)?;
    let sampling = drag_sampling(&chief_mean)?;
    let dynamics = build_full_physics_dynamics(almanac)?;
    let fly = |config: &SpacecraftConfig| {
        propagate_segment_stepwise(
            chief_initial,
            sampling.duration_s,
            sampling.steps,
            config,
            dynamics.clone(),
            almanac,
            &|_| check_cancel(cancel),
        )
    };
    let (chief, deputy) = fly_both(|| fly(chief_config), || fly(deputy_config));

    let separations = chief?
        .iter()
        .zip(&deputy?)
        .map(|(c, d)| Ok(compute_roe(&state_to_mean(&c.state)?, &state_to_mean(&d.state)?)?))
        .collect::<Result<Vec<_>, NyxBridgeError>>()?;
    Ok(fit_drag_rates(&chief_mean, &separations)?)
}

/// J2 of the JGM-3 gravity field, symmetric about the `+Z` axis of `earth`.
///
/// # Invariants
/// - `earth` must carry Earth's gravitational parameter and shape, as frames from
///   `Almanac::frame_info` do
#[must_use]
pub fn j2_gravity(earth: Frame) -> Arc<GravityField> {
    GravityField::new(GravityFieldData::from_j2(JGM3_C20_NORMALIZED, earth))
}

/// Build full-physics spacecraft dynamics for nyx propagation.
///
/// Force model stack:
/// 1. J2 gravity (Harmonics with JGM3 J2 coefficient, body-fixed frame)
/// 2. US Standard Atmosphere 1976 drag model
/// 3. Solar radiation pressure with eclipse detection
/// 4. Sun + Moon third-body gravitational perturbations
///
/// Spacecraft-specific properties (Cd, drag area, Cr, SRP area) are set on
/// the `Spacecraft` object via `config_to_spacecraft`, not here.
///
/// # Invariants
/// - `almanac` must contain Earth frame data (`IAU_EARTH`) for the
///   body-fixed gravity and drag models
///
/// # Errors
/// Returns [`NyxBridgeError::FrameLookup`] if `IAU_EARTH` frame data is unavailable,
/// or [`NyxBridgeError::DynamicsSetup`] if drag/SRP initialization fails.
pub fn build_full_physics_dynamics(
    almanac: &Arc<Almanac>,
) -> Result<SpacecraftDynamics, NyxBridgeError> {
    let iau_earth = almanac
        .frame_info(IAU_EARTH_FRAME)
        .map_err(|e| NyxBridgeError::FrameLookup { source: e })?;

    // J2 harmonics (body-fixed frame)
    let j2_harmonics = j2_gravity(iau_earth);
    // Third-body perturbations
    let third_body = PointMasses::new(vec![MOON, SUN]);
    let orbital_dyn = OrbitalDynamics::new(vec![j2_harmonics, Arc::new(third_body)]);

    // Spacecraft force models
    let drag = Drag::std_atm1976(almanac)
        .map_err(|e| NyxBridgeError::DynamicsSetup { source: e })?;
    let srp = SolarPressure::default_flux(iau_earth, almanac)
        .map_err(|e| NyxBridgeError::DynamicsSetup { source: e })?;

    Ok(SpacecraftDynamics::from_models(orbital_dyn, vec![drag, srp]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nyx_bridge::conversions::config_to_spacecraft;
    use crate::nyx_bridge::shared_almanac_for_tests;
    use crate::run_control::with_busy_global_pool;
    use hifitime::Duration;
    use nalgebra::Vector3;
    use nyx_space::dynamics::ForceModel;
    use rpo_core::constants::EARTH_ROTATION_RATE_RAD_S;
    use rpo_core::elements::mean_to_state;
    use rpo_core::test_helpers::{iss_like_elements, test_epoch};

    /// Angle between the drag force and the air velocity (rad). The pole of the
    /// Earth-fixed frame is 2e-3 rad off the J2000 axis, which moves the air
    /// velocity of at most 0.5 km/s by 1e-3 km/s out of 7.
    const DRAG_DIRECTION_TOL_RAD: f64 = 1e-3;
    /// Relative spread of the drag force over a day at a fixed point of the
    /// orbit. Density depends on altitude only, so the same cause as above is left.
    const DRAG_MAGNITUDE_SPREAD_TOL: f64 = 1e-3;

    /// A drag estimate can be cancelled while an ensemble keeps the global pool
    /// busy, so it must not wait for that pool.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn extraction_is_cancelled_while_the_global_pool_is_busy() {
        // Load it first: the time limit is for the extraction alone.
        let almanac = shared_almanac_for_tests();
        let chief = mean_to_state(&iss_like_elements(), test_epoch()).unwrap();
        let result = with_busy_global_pool(|| {
            extract_drag_rates(
                &chief,
                &SpacecraftConfig::SERVICER_500KG,
                &SpacecraftConfig::CUBESAT_6U,
                &almanac,
                &AtomicBool::new(true),
            )
        })
        .expect("the extraction waited for the global pool");
        assert!(matches!(result, Err(NyxBridgeError::Cancelled)), "{result:?}");
    }

    /// Drag points against the motion through air that turns with Earth, and at
    /// the same place on the orbit it is the same at any time of the day.
    ///
    /// nyx 2.3.1 to 2.4.2 subtract an Earth-fixed velocity from an inertial one
    /// without rotating it first. Their drag changes from 1 percent to 380 percent
    /// of the right value within a day, and every result built on it is wrong.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn drag_opposes_the_motion_through_the_air() {
        let almanac = shared_almanac_for_tests();
        let drag = Drag::std_atm1976(&almanac).unwrap();
        let force_at = |hour: u32| {
            let epoch = test_epoch() + Duration::from_hours(f64::from(hour));
            let state = mean_to_state(&iss_like_elements(), epoch).unwrap();
            let spacecraft = config_to_spacecraft(&state, &SpacecraftConfig::SERVICER_500KG);
            let air = Vector3::z() * EARTH_ROTATION_RATE_RAD_S;
            let through_air = state.velocity_eci_km_s - air.cross(&state.position_eci_km);
            (drag.eom(&spacecraft, &almanac).unwrap(), through_air)
        };
        let reference = force_at(0).0.norm();
        for hour in (0..24).step_by(3) {
            let (force, through_air) = force_at(hour);
            let angle_rad = force.angle(&-through_air);
            assert!(angle_rad < DRAG_DIRECTION_TOL_RAD, "{hour} h: {angle_rad} rad off");
            let spread = (force.norm() / reference - 1.0).abs();
            assert!(spread < DRAG_MAGNITUDE_SPREAD_TOL, "{hour} h: {spread}");
        }
    }
}
