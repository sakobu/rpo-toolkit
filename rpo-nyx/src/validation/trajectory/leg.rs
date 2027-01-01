//! Per-leg nyx propagation: flies the coasts of a leg one after the other and
//! compares them with the plan.

use std::sync::Arc;

use anise::prelude::Almanac;
use nyx_space::md::prelude::SpacecraftDynamics;

use rpo_core::elements::eci_ric_dcm::eci_to_ric_relative;
use rpo_core::mission::types::{ColaEffectivenessEntry, LegSegment, ManeuverLeg, ValidationPoint};
use rpo_core::propagation::propagator::PropagationModel;
use rpo_core::types::{SpacecraftConfig, StateVector};

use super::super::eclipse::EclipseSample;
use super::super::errors::ValidationError;
use crate::nyx_bridge::{
    apply_impulse, fly_both, min_distance_3d_km, pair_samples, propagate_through,
    query_anise_eclipse, state_to_orbit, ChiefDeputySnapshot, LegSampling, SamplePlan, TimedState,
};
use crate::run_control::FlightMeter;

/// Shared context for per-leg nyx propagation.
pub(in crate::validation) struct LegPropagationCtx<'a> {
    /// Number of intermediate comparison samples per leg.
    pub(in crate::validation) samples_per_leg: u32,
    /// Chief spacecraft properties.
    pub(in crate::validation) chief_config: &'a SpacecraftConfig,
    /// Deputy spacecraft properties.
    pub(in crate::validation) deputy_config: &'a SpacecraftConfig,
    /// ANISE almanac with ephemeris and frame data.
    pub(in crate::validation) almanac: &'a Arc<Almanac>,
    /// Pre-built full-physics dynamics (hoisted out of per-leg construction).
    pub(in crate::validation) dynamics: &'a SpacecraftDynamics,
    /// Progress and cancellation of the run.
    pub(in crate::validation) meter: &'a FlightMeter<'a>,
}

/// One burn and the coast after it, as flown by both spacecraft.
pub(super) struct FlownSegment {
    /// What was planned.
    planned: LegSegment,
    /// Chief states, timed from the burn.
    chief: Vec<TimedState>,
    /// Deputy states at the same times.
    deputy: Vec<TimedState>,
    /// Whether each sample is one of the requested `samples_per_leg`. The
    /// others are the burns and the samples that serve to find the closest
    /// distance between those.
    reported: Vec<bool>,
}

/// One leg as flown by both spacecraft, before its arrival burn.
pub(super) struct FlownLeg {
    /// The coasts of the leg in order, at least one.
    segments: Vec<FlownSegment>,
}

impl FlownLeg {
    /// All samples as chief/deputy pairs, timed from mission start.
    pub(super) fn snapshots(&self, leg_start_s: f64) -> Vec<ChiefDeputySnapshot> {
        self.segments.iter().flat_map(|segment| segment.snapshots(leg_start_s)).collect()
    }

    /// Whether each of [`Self::snapshots`] is a requested one.
    pub(super) fn reported(&self) -> Vec<bool> {
        self.segments.iter().flat_map(|segment| segment.reported.iter().copied()).collect()
    }

    /// All chief samples, timed from mission start.
    pub(super) fn chief_path(&self, leg_start_s: f64) -> impl Iterator<Item = TimedState> + '_ {
        self.segments.iter().flat_map(move |segment| {
            segment.chief.iter().map(move |sample| TimedState {
                elapsed_s: leg_start_s + segment.planned.start_s + sample.elapsed_s,
                state: sample.state,
            })
        })
    }

    /// Chief and deputy after the arrival burn of the leg.
    pub(super) fn arrive(
        &self,
        leg: &ManeuverLeg,
    ) -> Result<(StateVector, StateVector), ValidationError> {
        let (chief, deputy) =
            self.segments.last().ok_or(ValidationError::EmptyTrajectory)?.end()?;
        let deputy = apply_impulse(&deputy, &chief, &leg.arrival_maneuver.dv_ric_km_s)?;
        Ok((chief, deputy))
    }

    /// The closest distance from the COLA burn to the waypoint against the plan,
    /// for a leg that has a COLA.
    pub(super) fn cola_effectiveness(
        &self,
        leg: &ManeuverLeg,
        leg_index: usize,
    ) -> Option<ColaEffectivenessEntry> {
        let cola = leg.cola?;
        let after_burn: Vec<_> =
            self.segments.iter().skip(1).flat_map(|segment| segment.snapshots(0.0)).collect();
        Some(ColaEffectivenessEntry {
            leg_index,
            planned_poca_km: cola.poca_km,
            flown_poca_km: min_distance_3d_km(&after_burn)?,
            target_distance_km: cola.config.target_distance_km,
        })
    }
}

impl FlownSegment {
    fn snapshots(&self, leg_start_s: f64) -> Vec<ChiefDeputySnapshot> {
        pair_samples(&self.chief, &self.deputy, leg_start_s + self.planned.start_s)
    }

    /// Chief and deputy at the end of the coast.
    fn end(&self) -> Result<(StateVector, StateVector), ValidationError> {
        let (Some(chief), Some(deputy)) = (self.chief.last(), self.deputy.last()) else {
            return Err(ValidationError::EmptyTrajectory);
        };
        Ok((chief.state, deputy.state))
    }
}

/// Fly a leg from just before its departure burn to just before its arrival burn.
///
/// Applies each burn of the leg to the deputy and flies both spacecraft to the
/// next one. The requested samples are spread evenly over the leg, whatever burns
/// it has.
///
/// # Invariants
/// - `chief_state` and `deputy_state` must represent valid orbits.
/// - `ctx.almanac` must contain required frames and force models.
///
/// # Errors
/// - [`ValidationError`] if impulse application or propagation fails.
pub(super) fn propagate_leg(
    chief_state: &StateVector,
    deputy_state: &StateVector,
    leg: &ManeuverLeg,
    ctx: &LegPropagationCtx<'_>,
) -> Result<FlownLeg, ValidationError> {
    let sampling = LegSampling::new(chief_state, leg.tof_s, ctx.samples_per_leg);
    let (mut chief, mut deputy) = (*chief_state, *deputy_state);
    let mut segments = Vec::new();
    for planned in leg.segments() {
        deputy = apply_impulse(&deputy, &chief, &planned.burn.dv_ric_km_s)?;
        let plan = sampling.coast(planned.start_s, planned.duration_s);
        let segment = fly_segment(planned, &chief, &deputy, plan, ctx)?;
        (chief, deputy) = segment.end()?;
        segments.push(segment);
    }
    Ok(FlownLeg { segments })
}

/// Fly one coast with both spacecraft at the same time.
fn fly_segment(
    planned: LegSegment,
    chief: &StateVector,
    deputy: &StateVector,
    plan: SamplePlan,
    ctx: &LegPropagationCtx<'_>,
) -> Result<FlownSegment, ValidationError> {
    let SamplePlan { times_s, reported } = plan;
    let on_step = |step_s| ctx.meter.advance(step_s);
    let fly = |from: &StateVector, config: &SpacecraftConfig| {
        propagate_through(from, &times_s, config, ctx.dynamics.clone(), ctx.almanac, &on_step)
    };
    let (chief, deputy) =
        fly_both(|| fly(chief, ctx.chief_config), || fly(deputy, ctx.deputy_config));
    Ok(FlownSegment { planned, chief: chief?, deputy: deputy?, reported })
}

/// Output from comparing nyx-propagated states against analytical trajectory for one leg.
pub(super) struct LegComparisonOutput {
    /// Per-sample validation comparison points.
    pub(super) points: Vec<ValidationPoint>,
    /// Eclipse samples for validation (empty if eclipse validation disabled).
    pub(super) eclipse_samples: Vec<EclipseSample>,
}

/// Inputs for [`build_leg_comparison_points`] that place the leg in the plan.
pub(super) struct PlannedLegCtx<'a> {
    /// Index of the leg in the mission.
    pub(super) leg_index: usize,
    /// Propagation model the leg was planned with.
    pub(super) propagator: &'a PropagationModel,
    /// Time from mission start to the start of the leg (seconds).
    pub(super) start_s: f64,
}

/// Build comparison points for a single leg of the mission.
///
/// Compares each requested nyx state, and those on both sides of a burn inside
/// the leg, with the plan at the same time, evaluated with the planner's
/// closed-form model. Looking up the nearest stored plan sample instead would add
/// the plan's own motion between samples to the error.
pub(super) fn build_leg_comparison_points(
    flown: &FlownLeg,
    planned: &PlannedLegCtx<'_>,
    earth_frame: Option<anise::prelude::Frame>,
    almanac: &Arc<Almanac>,
) -> Result<LegComparisonOutput, ValidationError> {
    let mut points = Vec::new();
    let mut eclipse_samples = Vec::new();

    let last_segment = flown.segments.len().saturating_sub(1);
    for (segment_index, segment) in flown.segments.iter().enumerate() {
        let coast = &segment.planned.coast;
        let last_sample = segment.chief.len().saturating_sub(1);
        for (i, (chief, deputy)) in segment.chief.iter().zip(&segment.deputy).enumerate() {
            let after_burn = segment_index > 0 && i == 0;
            let before_burn = segment_index < last_segment && i == last_sample;
            if !(segment.reported[i] || after_burn || before_burn) {
                continue;
            }
            let numerical_ric = eci_to_ric_relative(&chief.state, &deputy.state)?;
            let elapsed_s = planned.start_s + segment.planned.start_s + chief.elapsed_s;
            let analytical_ric = planned
                .propagator
                .propagate(&coast.roe, &coast.chief, coast.epoch, chief.elapsed_s)
                .map_err(|source| ValidationError::PlannedState {
                    leg_index: planned.leg_index,
                    source,
                })?
                .ric;

            points.push(ValidationPoint {
                elapsed_s,
                position_error_km: (numerical_ric.position_ric_km
                    - analytical_ric.position_ric_km)
                    .norm(),
                velocity_error_km_s: (numerical_ric.velocity_ric_km_s
                    - analytical_ric.velocity_ric_km_s)
                    .norm(),
                analytical_ric,
                numerical_ric,
            });

            // Collect eclipse samples for validation
            if let Some(ef) = earth_frame {
                let chief_orbit = state_to_orbit(&chief.state);
                if let Ok((eclipse_pct, sun_eci)) = query_anise_eclipse(chief_orbit, ef, almanac) {
                    eclipse_samples.push(EclipseSample {
                        elapsed_s,
                        epoch: chief.state.epoch,
                        numerical_pct: eclipse_pct,
                        anise_sun_eci_km: sun_eci,
                        chief_eci_km: chief.state.position_eci_km,
                    });
                }
            }
        }
    }
    Ok(LegComparisonOutput { points, eclipse_samples })
}
