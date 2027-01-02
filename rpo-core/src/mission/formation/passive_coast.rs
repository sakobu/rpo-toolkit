//! Passive separation over a coast without burns, and formations that hold it.
//!
//! # What drifts
//!
//! - Differential drag changes the relative semi-major axis at a nearly constant
//!   rate. That shifts the relative ellipse radially by `a da` (D'Amico
//!   Eq. 2.37) and takes as much off the separation. It is the main effect: a 6U
//!   cubesat next to a 500 kg servicer loses 5 m per orbit at 400 km and 25 m at
//!   300 km, while the e/i vectors change by a few percent of that.
//! - J2 turns the e-vector (Eq. 2.30) and shears the i-vector, which takes away
//!   the parallel alignment, 3.5 degrees per day for an ISS-like orbit.
//!
//! # Method
//!
//! Both drifts are close to linear in time. A formation that is in its safe
//! shape halfway through the coast strays from it half as far as one that starts
//! in it. So the safe shape is laid out at mid-coast and carried back to the
//! start with the propagation model itself ([`PassiveCoast::start_for_mid_coast`]),
//! which covers every drift that the model knows.
//!
//! What is left of the drift is made up for by size, as D'Amico Sec. 2.2.2
//! recommends. [`PassiveCoast::size_for`] enlarges the safe shape until the
//! smallest separation over the coast is the required one.
//!
//! # References
//! - D'Amico Eqs. 2.21 to 2.23, 2.29, 2.30 and 2.37, Sec. 2.2.2

use crate::mission::safety::compute_ei_separation;
use crate::propagation::propagator::{PropagationError, PropagationModel};
use crate::types::{MeanElements, QuasiNonsingularROE};

use num_traits::ToPrimitive;

use super::{FormationDesignError, LINEARIZATION_PERTURBATION_BOUND};

/// Separation is read this often per revolution. Between two readings the drift
/// is linear to within the harmonics of drag, which repeat every revolution.
const READINGS_PER_ORBIT: f64 = 24.0;

/// Margin that the design aims for on top of the required separation (km). One
/// millimeter: lets the sizing end above the requirement instead of at it.
const SIZING_MARGIN_KM: f64 = 1.0e-6;

/// Iteration limit for the sizing. Each pass leaves only what the added size
/// loses to the drift, a few percent of the last deficit for a day in LEO.
const SIZING_MAX_ITER: usize = 30;

/// A candidate formation at the start of the coast.
pub(super) struct Candidate {
    pub(super) roe: QuasiNonsingularROE,
    /// A larger size gives the same formation.
    pub(super) at_limit: bool,
}

/// Formation that holds the required separation over the whole coast.
pub(super) struct SizedFormation {
    pub(super) roe: QuasiNonsingularROE,
    /// Smallest separation over the coast (km).
    pub(super) min_separation_km: f64,
}

/// A coast without burns from a given chief orbit.
pub(super) struct PassiveCoast<'a> {
    chief: &'a MeanElements,
    propagator: &'a PropagationModel,
    duration_s: f64,
    readings: u32,
}

impl<'a> PassiveCoast<'a> {
    /// # Errors
    /// - [`FormationDesignError::InvalidCoastDuration`] if `duration_s` is
    ///   negative or not finite
    /// - [`FormationDesignError::KeplerFailure`] if the chief elements are invalid
    /// - [`PropagationError::CoastTooLong`] if the coast has too many revolutions
    pub(super) fn new(
        chief: &'a MeanElements,
        propagator: &'a PropagationModel,
        duration_s: f64,
    ) -> Result<Self, FormationDesignError> {
        if !duration_s.is_finite() || duration_s < 0.0 {
            return Err(FormationDesignError::InvalidCoastDuration { coast_s: duration_s });
        }
        let readings = (READINGS_PER_ORBIT * duration_s / chief.period()?)
            .ceil()
            .max(1.0)
            .to_u32()
            .ok_or(PropagationError::CoastTooLong { duration_s })?;
        Ok(Self { chief, propagator, duration_s, readings })
    }

    /// Smallest separation over the coast from `start` (km), both ends included.
    pub(super) fn min_separation_km(
        &self,
        start: &QuasiNonsingularROE,
    ) -> Result<f64, PropagationError> {
        let step_s = self.duration_s / f64::from(self.readings);
        (0..=self.readings).try_fold(f64::INFINITY, |smallest, k| {
            let (roe, chief) =
                self.propagator.propagate_elements(start, self.chief, f64::from(k) * step_s)?;
            Ok(smallest.min(compute_ei_separation(&roe, &chief).min_separation_km))
        })
    }

    /// ROE at the start of a coast that is at `mid` halfway through.
    ///
    /// With drag, the along-track offset is a centimeter off after a day: the model
    /// adds the drag drift to first order in `da`, while the mean motion of the
    /// deputy is exact in it. The separation is read along the coast from the
    /// start, so it is not affected.
    pub(super) fn start_for_mid_coast(
        &self,
        mid: &QuasiNonsingularROE,
    ) -> Result<QuasiNonsingularROE, PropagationError> {
        let half_s = 0.5 * self.duration_s;
        let (_, chief_mid) =
            self.propagator.propagate_elements(&QuasiNonsingularROE::default(), self.chief, half_s)?;
        let (start, _) = self.propagator.propagate_elements(mid, &chief_mid, -half_s)?;
        Ok(start)
    }

    /// Smallest formation that keeps `required_km` over the whole coast.
    ///
    /// # Arguments
    /// * `nominal` - ROE that the formation replaces
    /// * `required_km` - Separation to keep
    /// * `candidate_of_size` - Formation at the start of the coast, for the
    ///   smallest semi-axis of its ellipse at mid-coast (km)
    ///
    /// # Errors
    /// - [`FormationDesignError::SeparationUnachievable`] if the change of the ROE
    ///   exceeds [`LINEARIZATION_PERTURBATION_BOUND`]
    /// - [`FormationDesignError::SeparationNotHeld`] if no size is enough
    /// - Any error of `candidate_of_size`
    pub(super) fn size_for(
        &self,
        nominal: &QuasiNonsingularROE,
        required_km: f64,
        candidate_of_size: impl Fn(f64) -> Result<Candidate, FormationDesignError>,
    ) -> Result<SizedFormation, FormationDesignError> {
        let aim_km = required_km + SIZING_MARGIN_KM;
        let mut size_km = aim_km;
        let mut best_km = 0.0_f64;
        for _ in 0..SIZING_MAX_ITER {
            let Candidate { roe, at_limit } = candidate_of_size(size_km)?;
            let perturbation = perturbation_norm(nominal, &roe);
            if perturbation > LINEARIZATION_PERTURBATION_BOUND {
                return Err(FormationDesignError::SeparationUnachievable {
                    requested_km: required_km,
                    achievable_km: size_km * LINEARIZATION_PERTURBATION_BOUND / perturbation,
                });
            }
            let held_km = self.min_separation_km(&roe)?;
            if held_km >= required_km {
                return Ok(SizedFormation { roe, min_separation_km: held_km });
            }
            best_km = best_km.max(held_km);
            if at_limit {
                break;
            }
            size_km += aim_km - held_km;
        }
        Err(FormationDesignError::SeparationNotHeld {
            requested_km: required_km,
            held_km: best_km,
            coast_s: self.duration_s,
        })
    }
}

/// Size of the change between two ROE states (dimensionless).
pub(super) fn perturbation_norm(from: &QuasiNonsingularROE, to: &QuasiNonsingularROE) -> f64 {
    (to.to_vector() - from.to_vector()).norm()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constants::SECONDS_PER_DAY;
    use crate::propagation::{DragConfig, RoeRates};
    use crate::test_helpers::{iss_like_elements, test_drag_config};

    /// Rounding of a day of propagation there and back, in ROE. The mean
    /// longitude grows by 100 rad in that time, at 1e-16 relative.
    const ROUNDTRIP_TOL: f64 = 1.0e-13;
    /// With drag, `da` of 4e-6 after half a day, squared, times the 15/8 of the
    /// second-order term of the mean motion and a mean longitude of 49 rad: 2e-9.
    const DRAG_ROUNDTRIP_TOL: f64 = 3.0e-9;

    fn circle(size_km: f64, chief: &MeanElements) -> QuasiNonsingularROE {
        let size = size_km / chief.a_km;
        QuasiNonsingularROE { dey: size, diy: size, ..Default::default() }
    }

    #[test]
    fn mid_coast_state_is_reached_halfway() {
        let chief = iss_like_elements();
        let drag = PropagationModel::J2DragStm { drag: test_drag_config() };
        for (model, tolerance) in
            [(PropagationModel::J2Stm, ROUNDTRIP_TOL), (drag, DRAG_ROUNDTRIP_TOL)]
        {
            let coast = PassiveCoast::new(&chief, &model, SECONDS_PER_DAY).unwrap();
            let mid = circle(0.3, &chief);
            let start = coast.start_for_mid_coast(&mid).unwrap();
            let (reached, _) =
                model.propagate_elements(&start, &chief, 0.5 * SECONDS_PER_DAY).unwrap();
            let miss = (reached.to_vector() - mid.to_vector()).norm();
            assert!(miss < tolerance, "{model:?}: {miss}");
        }
    }

    /// A constant decay rate shifts the ellipse linearly, so centering the drift
    /// on mid-coast halves the separation lost to it.
    #[test]
    fn centering_halves_the_loss_to_drag() {
        let chief = iss_like_elements();
        // 5 m per orbit, as measured for a 6U cubesat at 400 km. Near-polar, where
        // J2 leaves the i-vector of this formation alone.
        let da_dot = -0.005 / chief.a_km / chief.period().unwrap();
        let drag = DragConfig { mean: RoeRates { da_dot, ..Default::default() }, harmonics: vec![] };
        let model = PropagationModel::J2DragStm { drag };
        let duration_s = 10.0 * chief.period().unwrap();
        let coast = PassiveCoast::new(&chief, &model, duration_s).unwrap();
        let safe_shape = circle(0.2, &chief);
        let started_in_shape = coast.min_separation_km(&safe_shape).unwrap();
        let centered =
            coast.min_separation_km(&coast.start_for_mid_coast(&safe_shape).unwrap()).unwrap();
        // 50 m of drift. J2 turns the e-vector by 2 degrees in this time, which
        // costs up to 4 m more.
        assert!((0.146..=0.151).contains(&started_in_shape), "{started_in_shape}");
        assert!((0.172..=0.176).contains(&centered), "{centered}");
    }

    #[test]
    fn rejects_an_invalid_duration() {
        let chief = iss_like_elements();
        for duration_s in [-1.0, f64::NAN, f64::INFINITY] {
            let result = PassiveCoast::new(&chief, &PropagationModel::J2Stm, duration_s);
            assert!(matches!(result, Err(FormationDesignError::InvalidCoastDuration { .. })));
        }
    }
}
