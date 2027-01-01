//! Full-physics check of the far-field transfer that delivers the deputy to the
//! perch.

use std::sync::Arc;

use anise::prelude::Almanac;
use nyx_space::md::prelude::SpacecraftDynamics;
use serde::{Deserialize, Serialize};

use rpo_core::constants::R_EARTH;
use rpo_core::elements::eci_ric_dcm::eci_to_ric_relative;
use rpo_core::mission::types::TransferValidation;
use rpo_core::propagation::lambert::LambertTransfer;
use rpo_core::types::{SpacecraftConfig, StateVector};

use super::errors::ValidationError;
use crate::nyx_bridge::{fly_both, propagate_final_state};
use crate::run_control::FlightMeter;

/// Lowest planned altitude that is flown (km).
///
/// Below about 100 km a spacecraft reenters within the same orbit, so the
/// arrival error would say nothing about the transfer.
const MIN_FLOWN_ALTITUDE_KM: f64 = 100.0;

/// Samples used to find the lowest point of the planned arc. At one per 1.8 deg
/// of a single revolution, the lowest point is missed by well under 1 km.
const ALTITUDE_SAMPLES: u32 = 200;

/// A far-field transfer to fly, with the chief state it starts from.
///
/// # Invariants
/// - `chief_departure.epoch == transfer.departure_state.epoch`
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TransferLeg {
    /// Chief ECI state when the transfer starts.
    pub chief_departure: StateVector,
    /// Planned transfer of the deputy.
    pub transfer: LambertTransfer,
}

/// Physical models shared by both spacecraft during the check.
pub(super) struct TransferFlightCtx<'a> {
    pub(super) chief_config: &'a SpacecraftConfig,
    pub(super) deputy_config: &'a SpacecraftConfig,
    pub(super) almanac: &'a Arc<Almanac>,
    pub(super) dynamics: &'a SpacecraftDynamics,
    pub(super) meter: &'a FlightMeter<'a>,
}

/// Fly the chief and deputy through the transfer under full physics and compare
/// where the deputy arrives, relative to the chief, with the plan.
///
/// Both planned burns are applied exactly, so the error is due to the forces the
/// planner leaves out.
///
/// # Arguments
/// * `leg` - Transfer and chief state at departure
/// * `chief_arrival` - Planned chief ECI state at arrival
/// * `ctx` - Spacecraft properties and force models
///
/// # Errors
/// Returns [`ValidationError`] if the planned arc cannot be sampled, nyx
/// propagation fails, or a relative state cannot be computed.
pub(super) fn validate_transfer(
    leg: &TransferLeg,
    chief_arrival: &StateVector,
    ctx: &TransferFlightCtx<'_>,
) -> Result<TransferValidation, ValidationError> {
    let transfer = &leg.transfer;
    let min_altitude_km = lowest_altitude_km(transfer)?;
    if min_altitude_km < MIN_FLOWN_ALTITUDE_KM {
        return Ok(TransferValidation::NotFlown { min_altitude_km });
    }

    let fly = |state: &StateVector, config: &SpacecraftConfig| {
        propagate_final_state(state, transfer.tof_s, config, ctx.dynamics, ctx.almanac, &|step_s| {
            ctx.meter.advance(step_s)
        })
    };
    let (chief, deputy) = fly_both(
        || fly(&leg.chief_departure, ctx.chief_config),
        || fly(&transfer.departure_state, ctx.deputy_config),
    );

    let flown = eci_to_ric_relative(&chief?, &after_arrival_burn(&deputy?, transfer))?;
    let planned = eci_to_ric_relative(
        chief_arrival,
        &after_arrival_burn(&transfer.arrival_state, transfer),
    )?;

    Ok(TransferValidation::Flown {
        planned_position_ric_km: planned.position_ric_km,
        flown_position_ric_km: flown.position_ric_km,
        position_error_km: (flown.position_ric_km - planned.position_ric_km).norm(),
        velocity_error_km_s: (flown.velocity_ric_km_s - planned.velocity_ric_km_s).norm(),
    })
}

fn after_arrival_burn(arrival: &StateVector, transfer: &LambertTransfer) -> StateVector {
    StateVector {
        velocity_eci_km_s: arrival.velocity_eci_km_s + transfer.arrival_dv_eci_km_s,
        ..*arrival
    }
}

/// Lowest altitude above the equatorial radius along the planned arc (km).
fn lowest_altitude_km(transfer: &LambertTransfer) -> Result<f64, ValidationError> {
    Ok(transfer
        .densify_arc(ALTITUDE_SAMPLES)?
        .iter()
        .map(|s| s.position_eci_km.norm() - R_EARTH)
        .fold(f64::INFINITY, f64::min))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rpo_core::mission::config::ProximityConfig;
    use rpo_core::pipeline::{
        compute_transfer, default_perch, TransferComputationInput, TransferResult,
    };
    use rpo_core::propagation::lambert::{
        solve_lambert, LambertConfig, TransferDirection, TransferDynamics,
    };
    use rpo_core::test_helpers::{far_field_chief, far_field_deputy};

    use crate::nyx_bridge::{build_full_physics_dynamics, shared_almanac_for_tests};

    /// Largest accepted arrival error for a J2-corrected one-hour transfer (km).
    /// Observed: about 0.1 km, mostly from the pole of date. Drag, solar
    /// pressure and third bodies add meters.
    const CORRECTED_MISS_TOL_KM: f64 = 0.5;
    /// Aimed at the same perch with two-body gravity only, the deputy misses by
    /// about 40 km.
    const TWO_BODY_MISS_MIN_KM: f64 = 5.0;

    fn sample_transfer(tof_s: f64, direction: TransferDirection, revolutions: u8) -> TransferResult {
        compute_transfer(&TransferComputationInput {
            chief: far_field_chief(),
            deputy: far_field_deputy(),
            perch: default_perch(),
            proximity: ProximityConfig::default(),
            lambert_tof_s: tof_s,
            lambert_config: LambertConfig { direction, revolutions },
        })
        .unwrap()
    }

    fn validate(transfer: LambertTransfer, chief_arrival: &StateVector) -> TransferValidation {
        let almanac = shared_almanac_for_tests();
        let dynamics = build_full_physics_dynamics(&almanac).unwrap();
        let leg = TransferLeg { chief_departure: far_field_chief(), transfer };
        let ctx = TransferFlightCtx {
            chief_config: &SpacecraftConfig::SERVICER_500KG,
            deputy_config: &SpacecraftConfig::CUBESAT_6U,
            almanac: &almanac,
            dynamics: &dynamics,
            meter: &crate::run_control::UNTRACKED,
        };
        validate_transfer(&leg, chief_arrival, &ctx).unwrap()
    }

    fn position_error_km(result: &TransferValidation) -> f64 {
        match result {
            TransferValidation::Flown { position_error_km, .. } => *position_error_km,
            TransferValidation::NotFlown { .. } => panic!("transfer was not flown"),
        }
    }

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn corrected_transfer_arrives_near_the_perch_in_full_physics() {
        let plan = sample_transfer(3600.0, TransferDirection::Auto, 0);
        let result = validate(plan.plan.transfer.clone().unwrap(), &plan.perch_chief);
        eprintln!("{result:?}");
        assert!(position_error_km(&result) < CORRECTED_MISS_TOL_KM);
    }

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn two_body_transfer_shows_its_miss() {
        let plan = sample_transfer(3600.0, TransferDirection::Auto, 0);
        let two_body = solve_lambert(&far_field_deputy(), &plan.perch_deputy).unwrap();
        assert_eq!(two_body.dynamics, TransferDynamics::TwoBody);
        let result = validate(two_body, &plan.perch_chief);
        eprintln!("{result:?}");
        assert!(position_error_km(&result) > TWO_BODY_MISS_MIN_KM);
    }

    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn transfer_through_the_atmosphere_is_not_flown() {
        // Both one-revolution solutions the long way around pass through Earth, so
        // the plan does so whichever of the two the solver returns.
        let plan = sample_transfer(7000.0, TransferDirection::LongWay, 1);
        let result = validate(plan.plan.transfer.clone().unwrap(), &plan.perch_chief);
        assert!(
            matches!(result, TransferValidation::NotFlown { min_altitude_km } if min_altitude_km < 0.0),
            "{result:?}"
        );
    }

    /// Flying the transfer in short steps, so that it can be cancelled, arrives
    /// where one uninterrupted propagation does.
    #[test]
    #[ignore = "requires MetaAlmanac (network on first run)"]
    fn stepwise_flight_matches_one_propagation() {
        use crate::nyx_bridge::nyx_propagate_segment;
        // 1 mm, a hundred thousandth of the arrival error this measures.
        const POSITION_TOL_KM: f64 = 1e-6;

        let almanac = shared_almanac_for_tests();
        let dynamics = build_full_physics_dynamics(&almanac).unwrap();
        let config = SpacecraftConfig::CUBESAT_6U;
        let plan = sample_transfer(3600.0, TransferDirection::Auto, 0);
        let transfer = plan.plan.transfer.unwrap();
        let start = &transfer.departure_state;

        let whole =
            nyx_propagate_segment(start, transfer.tof_s, 0, &config, dynamics.clone(), &almanac)
                .unwrap()[0]
                .state;
        let stepwise =
            propagate_final_state(start, transfer.tof_s, &config, &dynamics, &almanac, &|_| Ok(()))
                .unwrap();
        let miss_km = (whole.position_eci_km - stepwise.position_eci_km).norm();
        eprintln!("stepwise vs whole: {miss_km:.3e} km");
        assert!(miss_km < POSITION_TOL_KM, "{miss_km:e} km");
    }
}
