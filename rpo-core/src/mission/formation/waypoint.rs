//! Passively safe arrivals at a RIC position.
//!
//! A position leaves three of the six ROE free. They are used for a relative
//! orbit that does not drift away and keeps a required radial/cross-track
//! separation over a coast without burns.
//!
//! # What a position allows
//!
//! The relative ellipse runs through the position, so the separation can never
//! exceed the radial/cross-track distance `hypot(R, C)` of the position itself.
//! A position straight ahead of or behind the chief has no safe arrival: every
//! orbit through it crosses the flight path of the chief there.
//!
//! # References
//! - D'Amico Eqs. 2.17, 2.21 to 2.23

use nalgebra::Vector3;

use crate::elements::roe_to_ric::{ric_position_to_roe, ric_to_roe, roe_to_ric};
use crate::mission::safety::compute_ei_separation;
use crate::propagation::propagator::PropagationModel;
use crate::types::{MeanElements, QuasiNonsingularROE, RICState};

use super::passive_coast::{perturbation_norm, Candidate, PassiveCoast, SizedFormation};
use super::relative_ellipse::{roe_at_position, smallest_through};
use super::{
    AppliedEiAlignment, EiAlignment, PassivelySafeArrival, ArrivalConstraint, FormationDesignError,
    SafetyRequirements,
};

/// Distance from the requested position at which a safe arrival has reached
/// it (km). One micrometer: far below any real requirement, and two orders above
/// the rounding of ECI positions.
const POSITION_TOL_KM: f64 = 1e-9;

/// Iteration limit for reaching the requested position. Each pass shrinks the
/// miss by the relative error of D'Amico Eq. 2.17, which is about the chief
/// eccentricity, and by the angle that J2 turns the formation in half the coast.
const POSITION_MAX_ITER: usize = 50;

/// Passively safe arrival at a waypoint.
///
/// With a velocity, the planned arrival is fully determined. It is returned
/// unchanged if it already keeps the separation over the whole coast, and the
/// safe arrival at the same position replaces it otherwise. Without one, the
/// nominal arrival is the smallest ROE at the position.
///
/// The safe arrival has no semi-major axis offset at mid-coast, so it stays near
/// the chief, and is the smallest relative ellipse that keeps the separation.
///
/// # Arguments
/// * `position_ric_km` - Waypoint position
/// * `velocity_ric_km_s` - Planned arrival velocity, if there is one
/// * `chief_mean` - Chief mean elements at the waypoint
/// * `requirements` - Separation, coast to hold it over, and alignment
/// * `propagator` - Dynamics of the coast. Without drag in it, the separation
///   holds only for spacecraft with the same ballistic coefficient.
///
/// # Invariants
/// - `chief_mean.a_km > 0`, `chief_mean.e < 1`
/// - `requirements.min_separation_km > 0`
///
/// # Errors
/// - [`FormationDesignError::PositionTooClose`] if the position itself is nearer
///   to the flight path of the chief than the required separation
/// - [`FormationDesignError::SeparationNotHeld`] if the drift over the coast
///   takes more than the position leaves
/// - [`FormationDesignError::SeparationUnachievable`] outside the linear regime
/// - [`FormationDesignError::PositionNotReached`] if the safe geometry cannot be
///   placed at the position, for chiefs far outside the near-circular regime
/// - [`FormationDesignError::InvalidCoastDuration`] for a negative coast
/// - Propagation and conversion errors for invalid chief elements
///
/// # Validity regime
/// Near-circular chief (e < ~0.1), where D'Amico Eq. 2.21 describes the
/// separation. The position itself is met to `POSITION_TOL_KM`.
///
/// # References
/// - D'Amico Eq. 2.17 (position), Eqs. 2.21 to 2.23 (separation)
#[must_use = "arrival design should be inspected"]
pub fn design_passively_safe_arrival(
    position_ric_km: &Vector3<f64>,
    velocity_ric_km_s: Option<&Vector3<f64>>,
    chief_mean: &MeanElements,
    requirements: &SafetyRequirements,
    propagator: &PropagationModel,
) -> Result<PassivelySafeArrival, FormationDesignError> {
    let coast = PassiveCoast::new(chief_mean, propagator, requirements.coast_s)?;
    let (nominal, constraint) = match velocity_ric_km_s {
        None => (ric_position_to_roe(position_ric_km, chief_mean)?, ArrivalConstraint::PositionOnly),
        Some(velocity) => {
            let arrival = RICState {
                position_ric_km: *position_ric_km,
                velocity_ric_km_s: *velocity,
            };
            (ric_to_roe(&arrival, chief_mean)?, ArrivalConstraint::VelocityConstrained)
        }
    };
    let nominal_held_km = coast.min_separation_km(&nominal)?;
    let keeps_plan = constraint == ArrivalConstraint::VelocityConstrained
        && nominal_held_km >= requirements.min_separation_km;
    let (safe, alignment) = if keeps_plan {
        let unchanged = SizedFormation { roe: nominal, min_separation_km: nominal_held_km };
        (unchanged, nearest_alignment(&nominal))
    } else {
        safe_orbit_at_position(&nominal, position_ric_km, chief_mean, requirements, &coast)?
    };
    Ok(PassivelySafeArrival {
        roe: safe.roe,
        nominal_roe: nominal,
        position_ric_km: *position_ric_km,
        safe_ei: compute_ei_separation(&safe.roe, chief_mean),
        nominal_ei: compute_ei_separation(&nominal, chief_mean),
        safe_coast_min_separation_km: safe.min_separation_km,
        nominal_coast_min_separation_km: nominal_held_km,
        perturbation_norm: perturbation_norm(&nominal, &safe.roe),
        constraint,
        resolved_alignment: alignment,
    })
}

/// Alignment that the e/i vectors are closer to. Parallel if one of them is zero.
pub(super) fn nearest_alignment(roe: &QuasiNonsingularROE) -> AppliedEiAlignment {
    if roe.dex * roe.dix + roe.dey * roe.diy < 0.0 {
        AppliedEiAlignment::AntiParallel
    } else {
        AppliedEiAlignment::Parallel
    }
}

/// Smallest safe relative orbit through a RIC position.
///
/// `nominal` decides between the alignments for [`EiAlignment::Auto`]: the one
/// with the smaller change is taken.
///
/// # Errors
/// As for [`design_passively_safe_arrival`].
pub(super) fn safe_orbit_at_position(
    nominal: &QuasiNonsingularROE,
    position_ric_km: &Vector3<f64>,
    chief_mean: &MeanElements,
    requirements: &SafetyRequirements,
    coast: &PassiveCoast<'_>,
) -> Result<(SizedFormation, AppliedEiAlignment), FormationDesignError> {
    let offset_km = position_ric_km.x.hypot(position_ric_km.z);
    if offset_km < requirements.min_separation_km {
        return Err(FormationDesignError::PositionTooClose {
            requested_km: requirements.min_separation_km,
            offset_km,
        });
    }
    let design = |alignment| {
        coast
            .size_for(nominal, requirements.min_separation_km, |size_km| {
                orbit_through(position_ric_km, size_km, alignment, chief_mean, coast)
            })
            .map(|formation| (formation, alignment))
    };
    match requirements.alignment {
        EiAlignment::Parallel => design(AppliedEiAlignment::Parallel),
        EiAlignment::AntiParallel => design(AppliedEiAlignment::AntiParallel),
        EiAlignment::Auto => {
            let change = |formation: &SizedFormation| perturbation_norm(nominal, &formation.roe);
            match (design(AppliedEiAlignment::Parallel), design(AppliedEiAlignment::AntiParallel)) {
                (Ok(parallel), Ok(anti)) => {
                    Ok(if change(&anti.0) < change(&parallel.0) { anti } else { parallel })
                }
                (Ok(only), Err(_)) | (Err(_), Ok(only)) => Ok(only),
                (Err(error), Err(_)) => Err(error),
            }
        }
    }
}

/// Orbit that starts the coast at a RIC position and is the smallest ellipse of
/// the given minimum semi-axis at mid-coast.
///
/// The ellipse is laid out with D'Amico Eq. 2.17, which misses the position by
/// meters, and then drifts on its way back from mid-coast. The point that it is
/// laid out through is shifted until the exact map puts the start of the coast
/// on the position.
fn orbit_through(
    position_ric_km: &Vector3<f64>,
    min_semi_axis_km: f64,
    alignment: AppliedEiAlignment,
    chief_mean: &MeanElements,
    coast: &PassiveCoast<'_>,
) -> Result<Candidate, FormationDesignError> {
    let a_km = chief_mean.a_km;
    let u_rad = chief_mean.mean_arg_of_lat();
    let mut through_km = *position_ric_km;
    let mut miss_km = f64::INFINITY;
    for _ in 0..POSITION_MAX_ITER {
        let through = through_km / a_km;
        let axes = smallest_through(through.x, through.z, min_semi_axis_km / a_km);
        let mid = roe_at_position(&through, axes, alignment, u_rad);
        let roe = coast.start_for_mid_coast(&mid)?;
        let miss = position_ric_km - roe_to_ric(&roe, chief_mean)?.position_ric_km;
        miss_km = miss.norm();
        if miss_km <= POSITION_TOL_KM {
            let at_limit = min_semi_axis_km >= through_km.x.hypot(through_km.z);
            return Ok(Candidate { roe, at_limit });
        }
        through_km += miss;
    }
    Err(FormationDesignError::PositionNotReached { position_error_km: miss_km })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::formation::DEFAULT_COAST_S;
    use crate::test_helpers::{eccentric_elements, iss_like_elements, test_drag_config};

    /// Distance from the asked position (km), the convergence tolerance plus the
    /// rounding of ECI positions.
    const POSITION_CHECK_KM: f64 = 2e-9;
    /// Separation asked for in these tests (km).
    const REQUIRED_KM: f64 = 0.2;

    fn requirements(alignment: EiAlignment) -> SafetyRequirements {
        SafetyRequirements { min_separation_km: REQUIRED_KM, coast_s: DEFAULT_COAST_S, alignment }
    }

    fn models() -> [PropagationModel; 2] {
        [PropagationModel::J2Stm, PropagationModel::J2DragStm { drag: test_drag_config() }]
    }

    fn chief_at(mean_anomaly_rad: f64) -> MeanElements {
        MeanElements { mean_anomaly_rad, ..iss_like_elements() }
    }

    fn position_miss_km(roe: &QuasiNonsingularROE, chief: &MeanElements, at: &Vector3<f64>) -> f64 {
        (roe_to_ric(roe, chief).unwrap().position_ric_km - at).norm()
    }

    #[test]
    fn safe_arrival_holds_for_a_day_at_the_same_position() {
        for position in [
            Vector3::new(0.3, 5.0, 0.0),
            Vector3::new(0.0, -5.0, 0.4),
            Vector3::new(-1.0, 1.0, -0.5),
            Vector3::new(0.2, 0.0, 0.3),
        ] {
            for anomaly in [0.0, 1.0, 2.5, 4.0] {
                let chief = chief_at(anomaly);
                for alignment in
                    [EiAlignment::Parallel, EiAlignment::AntiParallel, EiAlignment::Auto]
                {
                    for model in models() {
                        let safe = design_passively_safe_arrival(
                            &position,
                            None,
                            &chief,
                            &requirements(alignment),
                            &model,
                        )
                        .unwrap();
                        let miss_km = position_miss_km(&safe.roe, &chief, &position);
                        assert!(miss_km < POSITION_CHECK_KM, "{position:?}: off by {miss_km} km");
                        assert!(safe.safe_coast_min_separation_km >= REQUIRED_KM);
                        // It has to stay near the chief: no more height than half the
                        // decay of a day, 30 m here.
                        let offset_km = (safe.roe.da * chief.a_km).abs();
                        assert!(offset_km < 0.035, "{position:?}: {offset_km} km offset");
                    }
                }
            }
        }
    }

    /// No orbit through a point of the flight path of the chief is passively
    /// safe, whatever the velocity.
    #[test]
    fn position_on_the_flight_path_has_no_safe_arrival() {
        let chief = iss_like_elements();
        for position in [Vector3::new(0.0, 5.0, 0.0), Vector3::new(0.1, -3.0, 0.1)] {
            for velocity in [None, Some(Vector3::zeros())] {
                let result = design_passively_safe_arrival(
                    &position,
                    velocity.as_ref(),
                    &chief,
                    &requirements(EiAlignment::Auto),
                    &PropagationModel::J2Stm,
                );
                assert!(
                    matches!(result, Err(FormationDesignError::PositionTooClose { .. })),
                    "{position:?}: {result:?}"
                );
            }
        }
    }

    /// A position just outside the limit leaves no room for the decay of a day.
    #[test]
    fn drag_can_take_more_than_the_position_leaves() {
        let chief = iss_like_elements();
        let position = Vector3::new(0.0, 5.0, REQUIRED_KM + 0.01);
        let [j2, drag] = models().map(|model| {
            design_passively_safe_arrival(&position, None, &chief, &requirements(EiAlignment::Parallel), &model)
        });
        assert!(j2.is_ok(), "{j2:?}");
        match drag {
            Err(FormationDesignError::SeparationNotHeld { held_km, .. }) => {
                assert!((0.15..REQUIRED_KM).contains(&held_km), "{held_km}");
            }
            other => panic!("expected SeparationNotHeld, got {other:?}"),
        }
    }

    /// A planned arrival that is safe already stays as it is, and one that only
    /// starts out safe is replaced.
    #[test]
    fn keeps_a_planned_arrival_only_if_it_stays_safe() {
        let chief = iss_like_elements();
        let [j2, drag] = models();
        let size = 0.21 / chief.a_km;
        let planned = QuasiNonsingularROE { dey: size, diy: size, ..Default::default() };
        let arrival = roe_to_ric(&planned, &chief).unwrap();
        let design = |model| {
            design_passively_safe_arrival(
                &arrival.position_ric_km,
                Some(&arrival.velocity_ric_km_s),
                &chief,
                &requirements(EiAlignment::Parallel),
                model,
            )
        };
        let kept = design(&j2).unwrap();
        assert!(kept.perturbation_norm < f64::EPSILON, "{}", kept.perturbation_norm);
        assert!(kept.nominal_coast_min_separation_km >= REQUIRED_KM);
        let replaced = design(&drag).unwrap();
        assert!(replaced.nominal_ei.min_separation_km >= REQUIRED_KM);
        assert!(replaced.nominal_coast_min_separation_km < REQUIRED_KM);
        assert!(replaced.safe_coast_min_separation_km >= REQUIRED_KM);
    }

    #[test]
    fn auto_takes_the_smaller_change() {
        let chief = chief_at(0.7);
        let position = Vector3::new(0.3, 2.0, 0.4);
        let [auto, parallel, anti] =
            [EiAlignment::Auto, EiAlignment::Parallel, EiAlignment::AntiParallel].map(|alignment| {
                let model = PropagationModel::J2Stm;
                design_passively_safe_arrival(&position, None, &chief, &requirements(alignment), &model)
                    .unwrap()
                    .perturbation_norm
            });
        assert!((auto - parallel.min(anti)).abs() < f64::EPSILON, "{auto}, {parallel}, {anti}");
    }

    /// The exact map still puts the design on the position at `e = 0.1`, the edge
    /// of the near-circular regime.
    #[test]
    fn position_is_met_for_an_eccentric_chief() {
        let chief = MeanElements { e: 0.1, ..eccentric_elements() };
        let position = Vector3::new(0.5, 3.0, 0.5);
        let safe = design_passively_safe_arrival(
            &position,
            None,
            &chief,
            &requirements(EiAlignment::Parallel),
            &PropagationModel::J2Stm,
        )
        .unwrap();
        assert!(position_miss_km(&safe.roe, &chief, &position) < POSITION_CHECK_KM);
    }
}
