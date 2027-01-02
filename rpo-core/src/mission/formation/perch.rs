//! Passively safe perches.
//!
//! V-bar and R-bar perches have no e/i vectors: the deputy sits on the flight
//! path of the chief or in its orbit plane. This module gives them parallel e/i
//! vectors sized to hold a separation over a coast. Custom perches keep their
//! position and only change if they do not hold the separation already.
//!
//! # References
//!
//! - D'Amico Eq. 2.23: `d_min = a * min(|de|, |di|)` for parallel e/i
//! - D'Amico Eq. 2.32: safe formation configuration

use crate::elements::roe_to_ric::roe_to_ric;
use crate::mission::errors::MissionError;
use crate::mission::planning::perch_to_roe;
use crate::mission::types::PerchGeometry;
use crate::propagation::propagator::PropagationModel;
use crate::types::{MeanElements, QuasiNonsingularROE};

use super::passive_coast::{Candidate, PassiveCoast, SizedFormation};
use super::waypoint::{nearest_alignment, safe_orbit_at_position};
use super::{
    AppliedEiAlignment, EiAlignment, FormationDesignError, PassivelySafePerch, SafetyRequirements,
};

/// Perch that holds a radial/cross-track separation over a coast without burns.
///
/// A perch that already holds it is returned unchanged.
///
/// # Algorithm
///
/// - **V-bar / R-bar**: the safe configuration of D'Amico Eq. 2.32 at
///   mid-coast, with the semi-major axis offset of the perch. Its phase keeps the
///   secular J2 motion of the i-vector at zero. The along-track offset at the
///   start stays that of the perch.
/// - **Custom**: the smallest safe orbit through the position of the perch, see
///   [`design_passively_safe_arrival`](super::waypoint::design_passively_safe_arrival).
///
/// # Invariants
///
/// - `chief_mean.a_km > 0`, `chief_mean.e < 1`
/// - `requirements.min_separation_km > 0`
///
/// # Errors
///
/// - [`FormationDesignError::SingularGeometry`]: V-bar/R-bar perch with zero offset
/// - [`FormationDesignError::SeparationUnachievable`]: the change of the ROE
///   exceeds [`LINEARIZATION_PERTURBATION_BOUND`](super::LINEARIZATION_PERTURBATION_BOUND)
/// - [`FormationDesignError::SeparationNotHeld`]: the drift over the coast
///   cannot be made up for by size
/// - [`FormationDesignError::PositionTooClose`]: custom perch closer to the
///   flight path of the chief than the required separation
/// - Conversion and propagation errors for invalid chief elements
///
/// # Validity regime
///
/// Near-circular chief (e < ~0.1) and ROE within the linearization bound
/// (D'Amico Sec. 2.3.4).
///
/// # References
///
/// - D'Amico Eqs. 2.21 to 2.23 (separation), Eq. 2.32 (safe configuration)
#[must_use = "perch design should be inspected"]
pub fn design_passively_safe_perch(
    perch: &PerchGeometry,
    chief_mean: &MeanElements,
    requirements: &SafetyRequirements,
    propagator: &PropagationModel,
) -> Result<PassivelySafePerch, FormationDesignError> {
    let coast = PassiveCoast::new(chief_mean, propagator, requirements.coast_s)?;
    let nominal = perch_to_roe(perch, chief_mean).map_err(|e| map_mission_error(e, chief_mean))?;
    let nominal_held_km = coast.min_separation_km(&nominal)?;
    let (safe, alignment) = if nominal_held_km >= requirements.min_separation_km {
        let unchanged = SizedFormation { roe: nominal, min_separation_km: nominal_held_km };
        (unchanged, nearest_alignment(&nominal))
    } else {
        match perch {
            PerchGeometry::VBar { .. } | PerchGeometry::RBar { .. } => {
                safe_configuration(&nominal, chief_mean, requirements, &coast)?
            }
            PerchGeometry::Custom(_) => {
                let position_ric_km = roe_to_ric(&nominal, chief_mean)?.position_ric_km;
                safe_orbit_at_position(
                    &nominal,
                    &position_ric_km,
                    chief_mean,
                    requirements,
                    &coast,
                )?
            }
        }
    };
    Ok(PassivelySafePerch {
        nominal_roe: nominal,
        roe: safe.roe,
        de_magnitude_km: chief_mean.a_km * safe.roe.de_magnitude(),
        di_magnitude_km: chief_mean.a_km * safe.roe.di_magnitude(),
        min_rc_separation_km: safe.min_separation_km,
        alignment,
    })
}

/// D'Amico Eq. 2.32 at mid-coast, around the offsets of a V-bar or R-bar perch.
///
/// `Auto` gives parallel vectors: the perch has none to compare with.
fn safe_configuration(
    nominal: &QuasiNonsingularROE,
    chief_mean: &MeanElements,
    requirements: &SafetyRequirements,
    coast: &PassiveCoast<'_>,
) -> Result<(SizedFormation, AppliedEiAlignment), FormationDesignError> {
    let (alignment, sign) = match requirements.alignment {
        EiAlignment::Auto | EiAlignment::Parallel => (AppliedEiAlignment::Parallel, 1.0),
        EiAlignment::AntiParallel => (AppliedEiAlignment::AntiParallel, -1.0),
    };
    let formation = coast.size_for(nominal, requirements.min_separation_km, |size_km| {
        let size = size_km / chief_mean.a_km;
        let mid = QuasiNonsingularROE { dey: size, diy: sign * size, ..*nominal };
        let start = coast.start_for_mid_coast(&mid)?;
        // The motion of the other elements does not depend on the longitude.
        let roe = QuasiNonsingularROE { dlambda: nominal.dlambda, ..start };
        Ok(Candidate { roe, at_limit: false })
    })?;
    Ok((formation, alignment))
}

/// Map `MissionError` from `perch_to_roe()` to `FormationDesignError`.
///
/// V-bar/R-bar zero-offset errors map to `SingularGeometry` — a degenerate
/// perch with zero offset has undefined formation geometry. Conversion errors
/// are forwarded directly.
fn map_mission_error(
    err: MissionError,
    chief_mean: &MeanElements,
) -> FormationDesignError {
    match err {
        MissionError::Conversion(ce) => FormationDesignError::InvalidChiefElements(ce),
        // perch_to_roe() returns InvalidVBarOffset, InvalidRBarOffset, or
        // Conversion. The first two indicate degenerate perch geometry.
        _ => FormationDesignError::SingularGeometry {
            mean_arg_lat_rad: chief_mean.mean_arg_of_lat(),
        },
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::formation::{
        DEFAULT_COAST_S, LINEARIZATION_PERTURBATION_BOUND, VBAR_RBAR_PERTURBATION_RATIO,
    };
    use crate::mission::safety::compute_ei_separation;
    use crate::test_helpers::{damico_table21_chief, iss_like_elements, test_drag_config};

    /// Rounding of `offset / a` and of a day of secular motion, in ROE.
    const ROE_TOL: f64 = 1e-13;
    /// The sizing ends within its margin of 1 mm above the requirement.
    const SIZING_TOL_KM: f64 = 2e-6;

    fn requirements(min_separation_km: f64, alignment: EiAlignment) -> SafetyRequirements {
        SafetyRequirements { min_separation_km, coast_s: DEFAULT_COAST_S, alignment }
    }

    fn drag_model() -> PropagationModel {
        PropagationModel::J2DragStm { drag: test_drag_config() }
    }

    /// The reported separation is the smallest over a fine scan of the coast.
    fn assert_holds(perch: &PassivelySafePerch, chief: &MeanElements, model: &PropagationModel, km: f64) {
        const SCAN_STEPS: u32 = 5_000;
        let scanned = (0..=SCAN_STEPS)
            .map(|k| {
                let t = DEFAULT_COAST_S * f64::from(k) / f64::from(SCAN_STEPS);
                let (roe, at) = model.propagate_elements(&perch.roe, chief, t).unwrap();
                compute_ei_separation(&roe, &at).min_separation_km
            })
            .fold(f64::INFINITY, f64::min);
        assert!(scanned >= km, "{model:?}: falls to {scanned} km, required {km} km");
        assert!((scanned - perch.min_rc_separation_km).abs() < SIZING_TOL_KM, "{scanned}");
    }

    #[test]
    fn vbar_perch_holds_the_separation_for_a_day() {
        for chief in [iss_like_elements(), damico_table21_chief()] {
            for alignment in [EiAlignment::Parallel, EiAlignment::AntiParallel] {
                for model in [PropagationModel::J2Stm, drag_model()] {
                    let perch = PerchGeometry::VBar { along_track_km: 5.0 };
                    let safe =
                        design_passively_safe_perch(&perch, &chief, &requirements(0.2, alignment), &model)
                            .unwrap();
                    assert_holds(&safe, &chief, &model, 0.2);
                    // Just large enough, not more.
                    assert!(safe.min_rc_separation_km < 0.2 + SIZING_TOL_KM);
                    assert_eq!(EiAlignment::from(safe.alignment), alignment);
                    let offset = safe.roe.dlambda - safe.nominal_roe.dlambda;
                    assert!(offset.abs() < ROE_TOL, "along-track offset moved by {offset}");
                }
            }
        }
    }

    /// With drag the deputy starts above the height of the perch by half of what it
    /// loses, and the ellipse is larger by about as much. J2 and drag take their
    /// share at different phases, so together they need less than their sum.
    #[test]
    fn drag_offsets_and_enlarges_the_perch() {
        let chief = iss_like_elements();
        let perch = PerchGeometry::VBar { along_track_km: 5.0 };
        let requirements = requirements(0.2, EiAlignment::Parallel);
        let j2 = design_passively_safe_perch(&perch, &chief, &requirements, &PropagationModel::J2Stm).unwrap();
        let drag = design_passively_safe_perch(&perch, &chief, &requirements, &drag_model()).unwrap();
        let half_loss_km =
            -0.5 * test_drag_config().mean.da_dot * DEFAULT_COAST_S * chief.a_km;
        // The harmonics add a few percent, which repeat every revolution.
        let tolerance_km = 0.05 * half_loss_km;
        let offset_km = drag.roe.da * chief.a_km;
        assert!((offset_km - half_loss_km).abs() < tolerance_km, "{offset_km} vs {half_loss_km}");
        let growth_km = drag.di_magnitude_km - j2.di_magnitude_km;
        let j2_share_km = j2.di_magnitude_km - 0.2;
        assert!(
            (half_loss_km - j2_share_km..half_loss_km + tolerance_km).contains(&growth_km),
            "{growth_km} vs {half_loss_km}"
        );
    }

    /// An R-bar perch drifts past at its own height. Far enough above or below it
    /// needs no e/i vectors, and closer ones go around the chief.
    #[test]
    fn rbar_perch_keeps_its_height() {
        let chief = damico_table21_chief();
        let requirements = requirements(0.15, EiAlignment::Parallel);
        for (radial_km, changes) in [(0.5, false), (-0.5, false), (0.05, true), (-0.1, true)] {
            let perch = PerchGeometry::RBar { radial_km };
            let model = PropagationModel::J2Stm;
            let safe = design_passively_safe_perch(&perch, &chief, &requirements, &model).unwrap();
            assert_holds(&safe, &chief, &model, 0.15);
            assert!((safe.roe.da - safe.nominal_roe.da).abs() < ROE_TOL);
            assert_eq!(safe.de_magnitude_km > 0.0, changes, "{radial_km} km");
        }
    }

    /// Custom ROE with `a|de| = 209 m` and `a|di| = 313 m`, parallel: already safe
    /// at 100 m, so nothing may change.
    #[test]
    fn safe_custom_perch_is_unchanged() {
        let chief = damico_table21_chief();
        let custom = QuasiNonsingularROE {
            dlambda: 4.42e-4,
            dey: 2.95e-5,
            diy: 4.42e-5,
            ..Default::default()
        };
        let safe = design_passively_safe_perch(
            &PerchGeometry::Custom(custom),
            &chief,
            &requirements(0.1, EiAlignment::Auto),
            &PropagationModel::J2Stm,
        )
        .unwrap();
        assert!((safe.roe.to_vector() - custom.to_vector()).norm() < ROE_TOL);
    }

    /// An unsafe custom perch keeps its position. `a|de|` of 300 m puts it far
    /// enough above the flight path, but without an i-vector it crosses it.
    #[test]
    fn unsafe_custom_perch_is_replaced_at_its_position() {
        let chief = damico_table21_chief();
        let (sin_u, cos_u) = chief.mean_arg_of_lat().sin_cos();
        let de = 0.3 / chief.a_km;
        let custom = QuasiNonsingularROE {
            dlambda: 4.42e-4,
            dex: de * cos_u,
            dey: de * sin_u,
            ..Default::default()
        };
        let model = PropagationModel::J2Stm;
        let safe = design_passively_safe_perch(
            &PerchGeometry::Custom(custom),
            &chief,
            &requirements(0.1, EiAlignment::Auto),
            &model,
        )
        .unwrap();
        assert_holds(&safe, &chief, &model, 0.1);
        let position = |roe| roe_to_ric(roe, &chief).unwrap().position_ric_km;
        let moved_km = (position(&safe.roe) - position(&custom)).norm();
        assert!(moved_km < SIZING_TOL_KM, "moved by {moved_km} km");
    }

    /// The cap that the app shows is where the engine starts to reject. Without a
    /// coast there is no drift to add to the size.
    #[test]
    fn rejects_separations_beyond_the_linear_regime() {
        let chief = damico_table21_chief();
        let cap_km = chief.a_km * LINEARIZATION_PERTURBATION_BOUND / VBAR_RBAR_PERTURBATION_RATIO;
        let perch = PerchGeometry::VBar { along_track_km: 1.0 };
        let at = |min_separation_km| {
            let requirements = SafetyRequirements {
                min_separation_km,
                coast_s: 0.0,
                alignment: EiAlignment::Parallel,
            };
            design_passively_safe_perch(&perch, &chief, &requirements, &PropagationModel::J2Stm)
        };
        assert!(at(cap_km - 1e-3).is_ok());
        match at(cap_km + 1e-3) {
            Err(FormationDesignError::SeparationUnachievable { achievable_km, .. }) => {
                assert!((achievable_km - cap_km).abs() < SIZING_TOL_KM, "{achievable_km}");
            }
            other => panic!("expected SeparationUnachievable, got {other:?}"),
        }
    }

    /// J2 turns the e-vector away from the i-vector. After a quarter turn no size
    /// helps, which has to end in an error and not in a huge formation.
    #[test]
    fn reports_a_coast_that_no_size_survives() {
        let chief = iss_like_elements();
        let requirements = SafetyRequirements {
            min_separation_km: 0.2,
            coast_s: 60.0 * DEFAULT_COAST_S,
            alignment: EiAlignment::Parallel,
        };
        let perch = PerchGeometry::VBar { along_track_km: 5.0 };
        let result = design_passively_safe_perch(&perch, &chief, &requirements, &PropagationModel::J2Stm);
        assert!(
            matches!(
                result,
                Err(FormationDesignError::SeparationNotHeld { .. }
                    | FormationDesignError::SeparationUnachievable { .. })
            ),
            "{result:?}"
        );
    }
}
