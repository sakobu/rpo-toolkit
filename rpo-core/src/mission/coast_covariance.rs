//! Position uncertainty along a coast as a continuous path.
//!
//! The smallest Mahalanobis distance, the largest 3-sigma bound and the largest
//! chance of being inside the keep-out sphere of a leg are searched on the
//! propagation model, not read at the reported samples, for the reason given in
//! [`super::coast`]: samples only bound them from one side.
//!
//! # Method
//!
//! All are scanned, and every local extreme of the scan is refined by
//! golden-section search ([`crate::bracket_search`]).
//!
//! The scan step follows the covariance. The Mahalanobis distance can dip for a
//! moment much shorter than the scale of the orbit, because the uncertainty
//! ellipsoid is thin for as short a time: with a position known to 1 mm and a
//! velocity known to 1 cm/s, it collapses along cross-track for about 0.1 s every
//! half orbit, when the displacement by a velocity error is zero again. For any fixed direction the
//! standard deviation `s` of the position obeys
//!
//! ```text
//! |ds/dt| <= s_v
//! ```
//!
//! with `s_v` the standard deviation of the velocity in that direction
//! (Cauchy-Schwarz on `d(s^2)/dt = 2 cov(x, v)`). The largest `s_v / s` over all
//! directions is at most `sqrt(trace(P_rr^-1 P_vv))`, so a step of a small
//! fraction of its inverse keeps the ellipsoid nearly constant between two scan
//! points.
//!
//! The chance of being inside the keep-out sphere also changes as the deputy moves
//! through the sphere. A uniform sphere of radius `R` has a variance of `R^2 / 5`
//! on each axis, so the distance moved is measured against `P_rr + R^2 / 5`
//! ([`UncertainState::keep_out_step_s`]).
//!
//! # Validity
//! - Linear covariance: small errors about the planned path.
//! - Where the position covariance is singular to rounding
//!   ([`SINGULAR_PIVOT_TOL`]) the step is limited by the motion of the chief alone.

use nalgebra::{Matrix3, Vector3};

use crate::bracket_search::minimum_along_scan;
use crate::propagation::covariance::propagate::{
    compute_mahalanobis_distance, propagate_covariance, roe_covariance_to_ric,
};
use crate::propagation::covariance::sphere_probability::probability_inside_sphere;
use crate::propagation::covariance::types::CovarianceState;
use crate::propagation::covariance::CovarianceError;
use crate::propagation::propagator::{PropagatedState, PropagationModel};
use crate::types::{DepartureState, Matrix6};

use super::coast::scan_steps;

/// Farthest the chief may travel between two scan points (rad), about 125 points
/// per orbit. Enough for the 3-sigma bounds and the relative position, which
/// vary on the scale of the orbit and its first harmonics.
const MAX_COVARIANCE_SCAN_ARC_RAD: f64 = 0.05;

/// Largest relative change of the position uncertainty, in any direction,
/// between two scan points.
const MAX_SPREAD_CHANGE: f64 = 0.1;

/// Largest motion between two scan points near the keep-out sphere, in standard
/// deviations of the position and the sphere combined. A probability that rises
/// and falls with a unit standard deviation cannot hide between two such points.
const MAX_KEEP_OUT_MOTION: f64 = 0.5;

/// Distance from the chief beyond which the keep-out sphere holds no probability,
/// in the same standard deviations. At most `R + 6.5 s`, which is at most
/// `sqrt(5 + 6.5^2) = 6.9` times `sqrt(R^2 / 5 + s^2)` (Cauchy-Schwarz).
const KEEP_OUT_REACH: f64 = 7.0;

/// Share of a position variance not explained by the other axes below which the
/// covariance counts as singular. It is the squared Cholesky pivot over the
/// variance. Rounding leaves about 1e-15, so 1e-12 keeps three digits.
const SINGULAR_PIVOT_TOL: f64 = 1.0e-12;

/// A coast and the uncertainty it starts with.
pub(crate) struct CoastCovariance<'a> {
    /// Planned state at the start, after any burn there.
    pub(crate) departure: DepartureState,
    /// Length of the coast (s), not negative.
    pub(crate) duration_s: f64,
    /// Model that defines the path.
    pub(crate) propagator: &'a PropagationModel,
    /// ROE covariance at the start of the coast, after any burn there.
    pub(crate) departure_covariance_roe: Matrix6,
    /// Radius of the keep-out sphere around the chief (km), if there is one.
    pub(crate) keep_out_radius_km: Option<f64>,
}

/// Planned state and its uncertainty at one instant.
pub(crate) struct UncertainState {
    /// Planned state.
    pub(crate) nominal: PropagatedState,
    /// Covariance of the ROE.
    pub(crate) covariance_roe: Matrix6,
    /// Covariance of the RIC position and velocity (km, km/s).
    covariance_ric: Matrix6,
}

/// Worst values over a coast, both ends included.
pub(crate) struct CovarianceExtremes {
    /// Largest 3-sigma position bound on any RIC axis (km).
    pub(crate) max_sigma3_position_km: f64,
    /// Smallest Mahalanobis distance to the chief.
    pub(crate) min_mahalanobis_distance: f64,
    /// Largest probability, at any one moment, of being inside the keep-out
    /// sphere. `None` without a sphere.
    pub(crate) max_keep_out_probability: Option<f64>,
}

impl UncertainState {
    fn covariance_position_km2(&self) -> Matrix3<f64> {
        self.covariance_ric.fixed_view::<3, 3>(0, 0).into_owned()
    }

    fn sigma3_position_km(&self) -> Vector3<f64> {
        // Rounding can leave a zero variance slightly negative.
        self.covariance_position_km2().diagonal().map(|variance| 3.0 * variance.max(0.0).sqrt())
    }

    fn mahalanobis_distance(&self) -> f64 {
        compute_mahalanobis_distance(
            &self.nominal.ric.position_ric_km,
            &self.covariance_position_km2(),
        )
    }

    /// Upper bound on the relative rate of change of the position uncertainty in
    /// any direction (1/s), or `None` where the covariance is singular.
    fn spread_rate_per_s(&self) -> Option<f64> {
        let position = self.covariance_position_km2();
        let velocity = self.covariance_ric.fixed_view::<3, 3>(3, 3).into_owned();
        let cholesky = position.cholesky()?;
        let pivots = cholesky.l_dirty().diagonal();
        let resolved = pivots
            .iter()
            .zip(position.diagonal().iter())
            .all(|(pivot, variance)| pivot * pivot > SINGULAR_PIVOT_TOL * variance);
        resolved.then(|| cholesky.solve(&velocity).trace().max(0.0).sqrt())
    }

    fn probability_inside(&self, radius_km: f64) -> f64 {
        probability_inside_sphere(
            &self.nominal.ric.position_ric_km,
            &self.covariance_position_km2(),
            radius_km,
        )
    }

    /// Time the deputy may coast to the next scan point without skipping a rise
    /// and fall of [`Self::probability_inside`] (s), or `None` if that cannot
    /// change. Away from the sphere this is the time to come near it.
    fn keep_out_step_s(&self, radius_km: f64) -> Option<f64> {
        let sphere_variance = Matrix3::from_diagonal_element(radius_km * radius_km / 5.0);
        let root = (self.covariance_position_km2() + sphere_variance).cholesky()?.l();
        let in_sigmas = |v: &Vector3<f64>| root.solve_lower_triangular(v).map(|w| w.norm());
        let distance = in_sigmas(&self.nominal.ric.position_ric_km)?;
        let rate_per_s = in_sigmas(&self.nominal.ric.velocity_ric_km_s)?;
        let motion = MAX_KEEP_OUT_MOTION * (distance - KEEP_OUT_REACH).max(1.0);
        (rate_per_s > 0.0).then(|| motion / rate_per_s)
    }

    /// The values reported for a sample.
    pub(crate) fn report(&self) -> CovarianceState {
        CovarianceState {
            epoch: self.nominal.epoch,
            elapsed_s: self.nominal.elapsed_s,
            covariance_roe: self.covariance_roe,
            covariance_ric_position_km2: self.covariance_position_km2(),
            sigma3_position_ric_km: self.sigma3_position_km(),
            mahalanobis_distance: self.mahalanobis_distance(),
        }
    }
}

impl CoastCovariance<'_> {
    /// State at a time from the start of the coast (s).
    pub(crate) fn state_at(&self, elapsed_s: f64) -> Result<UncertainState, CovarianceError> {
        let DepartureState { roe, chief, epoch } = &self.departure;
        let nominal = self.propagator.propagate(roe, chief, *epoch, elapsed_s)?;
        let covariance_roe = propagate_covariance(
            &self.departure_covariance_roe,
            chief,
            elapsed_s,
        )?;
        let covariance_ric =
            roe_covariance_to_ric(&covariance_roe, &nominal.roe, &nominal.chief_mean)?;
        Ok(UncertainState { nominal, covariance_roe, covariance_ric })
    }

    /// Worst values over the whole coast.
    pub(crate) fn extremes(&self) -> Result<CovarianceExtremes, CovarianceError> {
        let (times_s, states) = self.scan()?;

        let distances: Vec<f64> = states.iter().map(UncertainState::mahalanobis_distance).collect();
        let min_mahalanobis_distance = minimum_along_scan(&times_s, &distances, |t| {
            Ok::<_, CovarianceError>(self.state_at(t)?.mahalanobis_distance())
        })?;

        // Each axis on its own: the largest of the three can peak twice
        // between two scan points.
        let mut max_sigma3_position_km = 0.0_f64;
        for axis in 0..3 {
            let negated: Vec<f64> = states.iter().map(|s| -s.sigma3_position_km()[axis]).collect();
            let lowest = minimum_along_scan(&times_s, &negated, |t| {
                Ok::<_, CovarianceError>(-self.state_at(t)?.sigma3_position_km()[axis])
            })?;
            max_sigma3_position_km = max_sigma3_position_km.max(-lowest);
        }

        let max_keep_out_probability = self
            .keep_out_radius_km
            .map(|radius_km| {
                let negated: Vec<f64> =
                    states.iter().map(|s| -s.probability_inside(radius_km)).collect();
                minimum_along_scan(&times_s, &negated, |t| {
                    Ok::<_, CovarianceError>(-self.state_at(t)?.probability_inside(radius_km))
                })
                .map(|lowest| -lowest)
            })
            .transpose()?;

        Ok(CovarianceExtremes {
            max_sigma3_position_km,
            min_mahalanobis_distance,
            max_keep_out_probability,
        })
    }

    /// States close enough together to search between them, both ends included,
    /// with their times from the start of the coast (s).
    fn scan(&self) -> Result<(Vec<f64>, Vec<UncertainState>), CovarianceError> {
        let duration_s = self.duration_s;
        let fewest_steps =
            scan_steps(&self.departure.chief, duration_s, MAX_COVARIANCE_SCAN_ARC_RAD)?;
        let longest_step_s = duration_s / f64::from(fewest_steps);

        let mut times_s = vec![0.0];
        let mut states = Vec::new();
        let mut state = self.state_at(0.0)?;
        let mut elapsed_s = 0.0;
        while elapsed_s < duration_s {
            let spread_step_s = state.spread_rate_per_s().map(|rate| MAX_SPREAD_CHANGE / rate);
            let keep_out_step_s =
                self.keep_out_radius_km.and_then(|radius_km| state.keep_out_step_s(radius_km));
            let step_s =
                [spread_step_s, keep_out_step_s].into_iter().flatten().fold(longest_step_s, f64::min);
            elapsed_s = (elapsed_s + step_s).min(duration_s);
            let next = self.state_at(elapsed_s)?;
            times_s.push(elapsed_s);
            states.push(std::mem::replace(&mut state, next));
        }
        states.push(state);
        Ok((times_s, states))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bracket_search::{bisect_sign_change, golden_section};
    use crate::elements::roe_to_ric::ric_to_roe;
    use crate::mission::distance_search::MAX_SCAN_ARC_RAD;
    use crate::propagation::covariance::{ric_accuracy_to_roe_covariance, NavigationAccuracy};
    use crate::test_helpers::{iss_like_elements, test_epoch};
    use crate::types::RICState;

    /// Three quarters of an orbit that starts in the orbital plane of the chief,
    /// 5 m ahead, and leaves it at 1 m/s.
    fn plane_crossing(nav: &NavigationAccuracy) -> CoastCovariance<'static> {
        coast_from(Vector3::new(0.0, 0.005, 0.0), Vector3::new(0.0, 0.0, 1.0e-3), nav)
    }

    /// Three quarters of an orbit from a RIC state known to `nav`.
    fn coast_from(
        position_ric_km: Vector3<f64>,
        velocity_ric_km_s: Vector3<f64>,
        nav: &NavigationAccuracy,
    ) -> CoastCovariance<'static> {
        let chief = iss_like_elements();
        let ric = RICState { position_ric_km, velocity_ric_km_s };
        let roe = ric_to_roe(&ric, &chief).unwrap();
        CoastCovariance {
            departure: DepartureState { roe, chief, epoch: test_epoch() },
            duration_s: 0.75 * chief.period().unwrap(),
            propagator: &PropagationModel::J2Stm,
            departure_covariance_roe: ric_accuracy_to_roe_covariance(nav, &roe, &chief).unwrap(),
            keep_out_radius_km: None,
        }
    }

    fn accuracy(position_sigma_km: f64, velocity_sigma_km_s: f64) -> NavigationAccuracy {
        NavigationAccuracy {
            position_sigma_ric_km: Vector3::repeat(position_sigma_km),
            velocity_sigma_ric_km_s: Vector3::repeat(velocity_sigma_km_s),
        }
    }

    /// Cross-track, the deputy is 1 m/s over 1 cm/s = 100 sigma away at all
    /// times but the plane crossing after half an orbit, where both the distance
    /// and its spread vanish, down to the 1 mm of the start. The dip lasts
    /// about 0.1 s and a scan at the steps of the distance search, 8.8 s, misses it.
    #[test]
    fn finds_a_dip_far_shorter_than_the_orbit() {
        let path = plane_crossing(&accuracy(1.0e-6, 1.0e-5));
        let duration_s = path.duration_s;
        let distance = |t: f64| path.state_at(t).unwrap().mahalanobis_distance();

        let steps = scan_steps(&path.departure.chief, duration_s, MAX_SCAN_ARC_RAD).unwrap();
        let scanned = (0..=steps)
            .map(|k| distance(duration_s * f64::from(k) / f64::from(steps)))
            .fold(f64::INFINITY, f64::min);

        let cross_track_km = |t| path.state_at(t).map(|s| s.nominal.ric.position_ric_km.z);
        let crossing_s =
            bisect_sign_change(cross_track_km, 0.3 * duration_s, duration_s, 1.0e-6).unwrap();
        // The distance falls by 1 sigma per mm, so the bottom is within
        // milliseconds of the crossing.
        let (dip, ()) =
            golden_section(|t| Ok::<_, ()>((distance(t), ())), crossing_s - 0.01, crossing_s + 0.01)
                .unwrap();
        assert!(scanned > 10.0 * dip, "scan {scanned}, dip {dip}");

        // Both stop within 20 us of the bottom at worst, a few nanoseconds here,
        // where the distance is flat to well below this.
        let found = path.extremes().unwrap().min_mahalanobis_distance;
        assert!((found - dip).abs() < 1.0e-6 * dip, "{found}, dip {dip}");
    }

    /// A perfectly known start has no spread, so the distance is infinite there
    /// and finite as soon as the velocity error has grown into one.
    #[test]
    fn exactly_known_position_at_the_start() {
        let path = plane_crossing(&accuracy(0.0, 1.0e-5));
        assert!(path.state_at(0.0).unwrap().spread_rate_per_s().is_none());
        let extremes = path.extremes().unwrap();
        assert!(extremes.min_mahalanobis_distance.is_finite());
        assert!(extremes.max_sigma3_position_km.is_finite());
    }

    #[test]
    fn no_uncertainty_at_all() {
        let mut path = plane_crossing(&accuracy(1.0e-6, 1.0e-5));
        path.departure_covariance_roe = Matrix6::zeros();
        let extremes = path.extremes().unwrap();
        assert!(extremes.min_mahalanobis_distance.is_infinite());
        assert!(extremes.max_sigma3_position_km.abs() < f64::EPSILON);
    }

    #[test]
    fn a_coast_of_no_length_has_the_values_of_its_start() {
        let mut path = plane_crossing(&accuracy(1.0e-3, 1.0e-6));
        path.duration_s = 0.0;
        let start = path.state_at(0.0).unwrap();
        let extremes = path.extremes().unwrap();
        assert!((extremes.min_mahalanobis_distance - start.mahalanobis_distance()).abs() < f64::EPSILON);
        assert!((extremes.max_sigma3_position_km - start.sigma3_position_km().max()).abs() < f64::EPSILON);
    }

    /// The deputy flies past at 3 m/s, 5 m from the chief and known to about 2 m.
    /// It is inside a keep-out sphere of 10 m for 6 s, and scan points at the limit
    /// on the motion of the chief are 44 s apart.
    #[test]
    fn finds_a_short_pass_through_a_small_keep_out_sphere() {
        let radius_km = 0.01;
        let path = CoastCovariance {
            keep_out_radius_km: Some(radius_km),
            ..coast_from(
                Vector3::new(0.005, 0.0, -0.9),
                Vector3::new(0.0, 0.0, 3.0e-3),
                &accuracy(1.0e-3, 1.0e-6),
            )
        };
        // The pass is after 0.9 km / 3 m/s = 300 s. 0.02 s apart is 6 cm.
        let sampled = (0..=4000)
            .map(|k| path.state_at(260.0 + 0.02 * f64::from(k)).unwrap().probability_inside(radius_km))
            .fold(0.0, f64::max);
        assert!(sampled > 0.1, "{sampled}");
        let found = path.extremes().unwrap().max_keep_out_probability.unwrap();
        // The probability changes by 1 over no less than 1 sigma, 1 m, so half
        // a sample off its peak costs less than (0.03 / 1)^2 / 2.
        assert!(found > sampled - 1.0e-6 && found < sampled + 5.0e-4, "{found}, sampled {sampled}");
    }
}
