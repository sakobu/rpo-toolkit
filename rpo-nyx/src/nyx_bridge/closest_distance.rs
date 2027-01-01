//! Closest chief-deputy distances along a flown trajectory, between samples as
//! well as at them.
//!
//! Propagation returns states at discrete times. A deputy moving at 1 m/s
//! covers 84 m between two samples of a 4200 s leg flown with 50 samples, so
//! the smallest sampled distance can hide a pass much closer to the chief.
//!
//! # Method
//!
//! Between two samples each ECI position follows the cubic Hermite polynomial
//! that matches the flown position and velocity at both of them, and
//! [`distance_search`](rpo_core::mission::distance_search) finds the smallest
//! distance along it.
//!
//! ECI states are used because their velocity is the exact time derivative of
//! their position. In RIC the frame also turns with the perturbed orbit plane,
//! which the relative velocity does not carry.
//!
//! # Validity
//!
//! The interpolation error of the relative position is at most
//! `(w h)^4 / 384` times its size, for samples `h` seconds apart and motion at
//! the angular rate `w` (de Boor, *A Practical Guide to Splines*, Ch. IV). It is
//! negligible while `w h <= MAX_SPAN_ARC_RAD`. [`LegSampling`]
//! gives the sampling that keeps it there.

use nalgebra::Vector3;

use rpo_core::elements::eci_ric_dcm::{eci_to_ric_relative, DcmError};
use rpo_core::mission::distance_search::{find_minimum_distance, DistanceMinimum};
use rpo_core::mission::types::OperationalSafety;
use rpo_core::types::StateVector;

use super::flown_path::interpolate;
use super::propagate::ChiefDeputySnapshot;

/// Geometry tolerance: farthest the chief may travel between two samples (rad).
/// Bounds the interpolation error to `0.1^4 / 384 = 2.6e-7` of the separation,
/// about 1 mm at 5 km.
const MAX_SPAN_ARC_RAD: f64 = 0.1;

/// Most samples added per requested sample. Only reached by requests that leave
/// the chief circling for more than a hundred orbits between samples.
const MAX_SAMPLE_MULTIPLE: u32 = 10_000;

/// Scan points per span, which puts them [`MAX_SCAN_ARC_RAD`] apart.
///
/// [`MAX_SCAN_ARC_RAD`]: rpo_core::mission::distance_search::MAX_SCAN_ARC_RAD
const SCAN_STEPS_PER_SPAN: u32 = 10;

/// Smallest value of a distance along a trajectory and the states where it
/// happens.
type Minimum = DistanceMinimum<ChiefDeputySnapshot>;

/// Two sample times closer than this are one (s). Far below the 1 s that the
/// planner keeps between burns, far above the rounding of a time in a mission.
const SAME_TIME_TOL_S: f64 = 1e-3;

/// When to sample one leg, evenly over its whole length.
///
/// The times do not depend on burns inside the leg, so legs of the same length
/// flown with different burns can be compared sample by sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LegSampling {
    /// Number of steps to fly over the leg, a multiple of the requested number.
    pub(crate) n_flown: u32,
    /// Steps flown for each requested one.
    multiple: u32,
    /// Whether only the end of the leg was requested.
    end_only: bool,
    /// Length of the leg (s).
    leg_s: f64,
}

/// Sample times of one coast of a leg.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct SamplePlan {
    /// Times from the start of the coast (s), its start and end included.
    pub(crate) times_s: Vec<f64>,
    /// Whether each sample is one of the requested ones of the leg.
    pub(crate) reported: Vec<bool>,
}

impl LegSampling {
    /// Plan the sampling of a leg so that the closest distance between samples
    /// can be found. Flies extra samples between the `n_samples` requested ones
    /// when those are too far apart. With `n_samples = 0` only the end of the leg
    /// is reported.
    ///
    /// # Invariants
    /// - `chief` has a non-zero position
    /// - assumes a near-circular chief orbit, whose angular rate stays close to the
    ///   rate at `chief`
    pub(crate) fn new(chief: &StateVector, leg_s: f64, n_samples: u32) -> Self {
        let r_km = chief.position_eci_km;
        let rate_rad_s = r_km.cross(&chief.velocity_eci_km_s).norm() / r_km.norm_squared();
        let arc_rad = rate_rad_s * leg_s;
        let n_requested = n_samples.max(1);
        let multiple = (1..MAX_SAMPLE_MULTIPLE)
            .find(|&k| f64::from(k) * f64::from(n_requested) * MAX_SPAN_ARC_RAD >= arc_rad)
            .unwrap_or(MAX_SAMPLE_MULTIPLE);
        Self {
            n_flown: n_requested.saturating_mul(multiple),
            multiple,
            end_only: n_samples == 0,
            leg_s,
        }
    }

    /// Sample times of a coast that starts `start_s` into the leg: its start and
    /// end and the samples of the leg between them.
    ///
    /// A sample of the leg at the same time as a burn belongs to the coast that
    /// ends there.
    pub(crate) fn coast(&self, start_s: f64, duration_s: f64) -> SamplePlan {
        let end_s = start_s + duration_s;
        let requested = |k: u32| k.is_multiple_of(self.multiple) && (!self.end_only || k == self.n_flown);
        let mut times_s = vec![0.0];
        let mut reported = vec![start_s < SAME_TIME_TOL_S && requested(0)];
        let mut end_reported = false;
        for k in 1..=self.n_flown {
            let at_leg_s = self.leg_s * f64::from(k) / f64::from(self.n_flown);
            if (at_leg_s - end_s).abs() < SAME_TIME_TOL_S {
                end_reported = requested(k);
            } else if at_leg_s > start_s + SAME_TIME_TOL_S && at_leg_s < end_s {
                times_s.push(at_leg_s - start_s);
                reported.push(requested(k));
            }
        }
        times_s.push(duration_s);
        reported.push(end_reported);
        SamplePlan { times_s, reported }
    }
}

/// Chief and deputy at `fraction` of the way between two samples. Returns the
/// samples themselves at 0 and 1.
fn snapshot_between(
    from: &ChiefDeputySnapshot,
    to: &ChiefDeputySnapshot,
    fraction: f64,
) -> ChiefDeputySnapshot {
    if fraction <= 0.0 {
        return from.clone();
    }
    if fraction >= 1.0 {
        return to.clone();
    }
    let span_s = to.elapsed_s - from.elapsed_s;
    ChiefDeputySnapshot {
        elapsed_s: from.elapsed_s + fraction * span_s,
        chief: interpolate(&from.chief, &to.chief, span_s, fraction),
        deputy: interpolate(&from.deputy, &to.deputy, span_s, fraction),
    }
}

/// Smallest `distance` over one coast, ends included. `None` without samples.
///
/// `samples` must be time-ordered. Two samples at the same time, as on both
/// sides of a burn, are allowed: nothing is interpolated between them.
fn minimize<E>(
    samples: &[ChiefDeputySnapshot],
    distance: impl Fn(&ChiefDeputySnapshot) -> Result<f64, E>,
) -> Result<Option<Minimum>, E> {
    let mut best: Option<Minimum> = None;
    let mut keep = |candidate: Minimum| {
        if best.as_ref().is_none_or(|b| candidate.distance_km < b.distance_km) {
            best = Some(candidate);
        }
    };

    for at in samples {
        keep(Minimum { distance_km: distance(at)?, at: at.clone() });
    }
    for pair in samples.windows(2) {
        let (from, to) = (&pair[0], &pair[1]);
        if to.elapsed_s <= from.elapsed_s {
            continue;
        }
        let state_at = |fraction: f64| snapshot_between(from, to, fraction);
        let scan: Vec<(f64, ChiefDeputySnapshot)> = (0..=SCAN_STEPS_PER_SPAN)
            .map(|i| f64::from(i) / f64::from(SCAN_STEPS_PER_SPAN))
            .map(|fraction| (fraction, state_at(fraction)))
            .collect();
        if let Some(found) = find_minimum_distance(&scan, |f| Ok(state_at(f)), &distance)? {
            keep(found);
        }
    }
    Ok(best)
}

/// Smallest 3D distance over one coast (km). `None` without samples.
///
/// The norm is the same in every frame, so no frame conversion is needed.
pub(crate) fn min_distance_3d_km(samples: &[ChiefDeputySnapshot]) -> Option<f64> {
    minimize(samples, |s| Ok::<_, std::convert::Infallible>(separation_km(s)))
        .unwrap_or_else(|never| match never {})
        .map(|m| m.distance_km)
}

fn separation_km(s: &ChiefDeputySnapshot) -> f64 {
    (s.deputy.position_eci_km - s.chief.position_eci_km).norm()
}

/// RIC position of the deputy (km).
fn position_ric_km(s: &ChiefDeputySnapshot) -> Result<Vector3<f64>, DcmError> {
    Ok(eci_to_ric_relative(&s.chief, &s.deputy)?.position_ric_km)
}

/// Closest distances over a whole mission, one slice of samples per leg.
///
/// The start of the mission counts: the deputy is there, and leaving it out
/// would overstate the distance of a deputy that starts close and moves away.
///
/// Returns `None` when no leg has samples.
///
/// # Invariants
/// - each leg is time-ordered, in seconds from mission start
/// - samples are close enough together, see [`LegSampling`]
///
/// # Errors
/// Returns [`DcmError`] if a chief state cannot define a RIC frame.
pub(crate) fn closest_distances(
    legs: &[Vec<ChiefDeputySnapshot>],
) -> Result<Option<OperationalSafety>, DcmError> {
    let mut closest_3d: Option<(usize, Minimum)> = None;
    let mut closest_rc: Option<(usize, Minimum)> = None;
    let replace_if_closer =
        |best: &mut Option<(usize, Minimum)>, leg_index: usize, found: Option<Minimum>| {
            if let Some(m) = found
                && best.as_ref().is_none_or(|(_, b)| m.distance_km < b.distance_km)
            {
                *best = Some((leg_index, m));
            }
        };

    for (leg_index, samples) in legs.iter().enumerate() {
        let in_3d = minimize(samples, |s| Ok::<_, DcmError>(separation_km(s)))?;
        let in_rc = minimize(samples, |s| {
            let ric = position_ric_km(s)?;
            Ok::<_, DcmError>(ric.x.hypot(ric.z))
        })?;
        replace_if_closer(&mut closest_3d, leg_index, in_3d);
        replace_if_closer(&mut closest_rc, leg_index, in_rc);
    }

    let (Some((leg_3d, m3d)), Some((leg_rc, rc))) = (closest_3d, closest_rc) else {
        return Ok(None);
    };
    Ok(Some(OperationalSafety {
        min_rc_separation_km: rc.distance_km,
        min_distance_3d_km: m3d.distance_km,
        min_rc_leg_index: leg_rc,
        min_rc_elapsed_s: rc.at.elapsed_s,
        min_rc_ric_position_km: position_ric_km(&rc.at)?,
        min_3d_leg_index: leg_3d,
        min_3d_elapsed_s: m3d.at.elapsed_s,
        min_3d_ric_position_km: position_ric_km(&m3d.at)?,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rpo_core::propagation::keplerian::propagate_keplerian;
    use rpo_core::test_helpers::test_epoch;

    /// Agreement with a 1 s brute-force scan of the exact two-body motion.
    /// At the tested spacing the interpolation error is about 1 mm, and the
    /// scan itself is at most 0.1 m off a pass at 0.5 m/s and 100 m.
    const BRUTE_FORCE_TOL_KM: f64 = 2.0e-4;
    /// Same states evaluated twice: f64 noise on 7000 km positions.
    const SAME_STATE_TOL_KM: f64 = 1.0e-9;
    /// Length of the test coast (s), about 0.75 orbits.
    const COAST_S: f64 = 4200.0;

    fn chief() -> StateVector {
        StateVector {
            epoch: test_epoch(),
            position_eci_km: Vector3::new(5876.261, 3392.661, 0.0),
            velocity_eci_km_s: Vector3::new(-2.380_512, 4.123_167, 6.006_917),
        }
    }

    /// Deputy offset from the chief, along its velocity and its orbit normal
    /// (km), moving at the given relative velocity in ECI directions (km/s).
    fn deputy(along_km: f64, normal_km: f64, along_km_s: f64, normal_km_s: f64) -> StateVector {
        let c = chief();
        let along = c.velocity_eci_km_s.normalize();
        let normal = c.position_eci_km.cross(&c.velocity_eci_km_s).normalize();
        StateVector {
            epoch: c.epoch,
            position_eci_km: c.position_eci_km + along * along_km + normal * normal_km,
            velocity_eci_km_s: c.velocity_eci_km_s + along * along_km_s + normal * normal_km_s,
        }
    }

    fn coast(deputy: &StateVector, n_samples: u32) -> Vec<ChiefDeputySnapshot> {
        let chief_states = propagate_keplerian(&chief(), COAST_S, n_samples).unwrap();
        let deputy_states = propagate_keplerian(deputy, COAST_S, n_samples).unwrap();
        chief_states
            .into_iter()
            .zip(deputy_states)
            .zip(0..=n_samples)
            .map(|((chief, deputy), i)| ChiefDeputySnapshot {
                elapsed_s: COAST_S * f64::from(i) / f64::from(n_samples),
                chief,
                deputy,
            })
            .collect()
    }

    fn sampled_minima_km(samples: &[ChiefDeputySnapshot]) -> (f64, f64) {
        samples.iter().fold((f64::INFINITY, f64::INFINITY), |(d3, rc), s| {
            let ric = position_ric_km(s).unwrap();
            (d3.min(separation_km(s)), rc.min(ric.x.hypot(ric.z)))
        })
    }

    /// Passes that fall between samples are found, at the spacing that
    /// `LegSampling` asks for and for both distances.
    #[test]
    fn finds_passes_between_samples() {
        for deputy in [
            deputy(1.0, 0.1, -0.0005, 0.0),
            deputy(5.0, 0.05, -0.001, 0.0001),
            deputy(-2.0, -0.3, 0.0007, 0.0003),
        ] {
            let n_flown = LegSampling::new(&chief(), COAST_S, 2).n_flown;
            let found = closest_distances(&[coast(&deputy, n_flown)]).unwrap().unwrap();
            let (d3, rc) = sampled_minima_km(&coast(&deputy, 4200));
            assert!(
                (found.min_distance_3d_km - d3).abs() < BRUTE_FORCE_TOL_KM,
                "3D: found {}, brute force {d3}", found.min_distance_3d_km,
            );
            assert!(
                (found.min_rc_separation_km - rc).abs() < BRUTE_FORCE_TOL_KM,
                "R/C: found {}, brute force {rc}", found.min_rc_separation_km,
            );
            assert!(
                (found.min_3d_ric_position_km.norm() - found.min_distance_3d_km).abs()
                    < SAME_STATE_TOL_KM,
                "the reported position is where the distance was found",
            );
        }
    }

    /// The result does not depend on how many samples were requested.
    #[test]
    fn independent_of_requested_samples() {
        let deputy = deputy(5.0, 0.05, -0.001, 0.0001);
        let minimum = |n_samples| {
            let plan = LegSampling::new(&chief(), COAST_S, n_samples);
            min_distance_3d_km(&coast(&deputy, plan.n_flown)).unwrap()
        };
        let reference = minimum(500);
        for n_samples in [0, 1, 2, 7, 50] {
            assert!((minimum(n_samples) - reference).abs() < BRUTE_FORCE_TOL_KM);
        }
    }

    #[test]
    fn interpolation_matches_both_samples() {
        let samples = coast(&deputy(1.0, 0.1, -0.0005, 0.0), 50);
        let (from, to) = (&samples[3], &samples[4]);
        let span_s = to.elapsed_s - from.elapsed_s;
        for (fraction, expected) in [(0.0, &from.deputy), (1.0, &to.deputy)] {
            let state = interpolate(&from.deputy, &to.deputy, span_s, fraction);
            assert!((state.position_eci_km - expected.position_eci_km).norm() < SAME_STATE_TOL_KM);
            assert!(
                (state.velocity_eci_km_s - expected.velocity_eci_km_s).norm() < SAME_STATE_TOL_KM
            );
        }
    }

    /// A deputy that starts close and leaves is closest at the start. Only the
    /// first 756 s, because cross-track motion returns after half an orbit.
    #[test]
    fn counts_the_start_of_the_mission() {
        let samples = coast(&deputy(0.0, 0.2, 0.0, 0.001), 50)[..10].to_vec();
        let found = closest_distances(&[samples]).unwrap().unwrap();
        assert!((found.min_distance_3d_km - 0.2).abs() < SAME_STATE_TOL_KM);
        assert!(found.min_3d_elapsed_s.abs() < f64::EPSILON);
    }

    /// Two samples at the same time, as around a burn, are both considered and
    /// nothing is interpolated between them.
    #[test]
    fn handles_a_burn_between_samples() {
        let mut samples = coast(&deputy(1.0, 0.1, -0.0005, 0.0), 50);
        let plain = min_distance_3d_km(&samples).unwrap();
        let repeated = samples[20].clone();
        samples.insert(20, repeated);
        assert!((min_distance_3d_km(&samples).unwrap() - plain).abs() < SAME_STATE_TOL_KM);
    }

    /// Times are from mission start and the leg of each minimum is reported.
    #[test]
    fn reports_the_leg_of_the_minimum() {
        let far = coast(&deputy(5.0, 0.0, 0.0, 0.0), 50);
        let near: Vec<_> = coast(&deputy(1.0, 0.1, -0.0005, 0.0), 50)
            .into_iter()
            .map(|s| ChiefDeputySnapshot { elapsed_s: s.elapsed_s + COAST_S, ..s })
            .collect();
        let found = closest_distances(&[far, near]).unwrap().unwrap();
        assert_eq!(found.min_3d_leg_index, 1);
        assert!(found.min_3d_elapsed_s >= COAST_S);
    }

    #[test]
    fn no_samples_no_distance() {
        assert!(min_distance_3d_km(&[]).is_none());
        assert!(closest_distances(&[vec![]]).unwrap().is_none());
    }

    fn reported_indices(plan: &SamplePlan) -> Vec<usize> {
        (0..plan.reported.len()).filter(|&i| plan.reported[i]).collect()
    }

    #[test]
    fn sampling_reports_the_requested_samples() {
        // 4200 s is 4.75 rad of orbit, so 50 samples are close enough and 2
        // need 24 times as many.
        let dense = LegSampling::new(&chief(), COAST_S, 50).coast(0.0, COAST_S);
        assert_eq!(dense.times_s.len(), 51);
        assert!(dense.reported.iter().all(|r| *r));

        let sparse = LegSampling::new(&chief(), COAST_S, 2).coast(0.0, COAST_S);
        assert_eq!(sparse.times_s.len(), 49);
        assert_eq!(reported_indices(&sparse), [0, 24, 48]);

        let end_only = LegSampling::new(&chief(), COAST_S, 0).coast(0.0, COAST_S);
        assert_eq!(reported_indices(&end_only), [end_only.times_s.len() - 1]);
    }

    /// Burns inside a leg add samples but leave the requested ones where they are,
    /// also when a burn falls on one of them.
    #[test]
    fn burns_do_not_move_the_requested_samples() {
        for n_samples in [0, 1, 7, 50] {
            let sampling = LegSampling::new(&chief(), COAST_S, n_samples);
            let times = |coasts: &[(f64, f64)]| -> Vec<f64> {
                coasts
                    .iter()
                    .flat_map(|&(start_s, duration_s)| {
                        let plan = sampling.coast(start_s, duration_s);
                        assert!(plan.times_s.windows(2).all(|w| w[1] > w[0]));
                        assert!((plan.times_s.last().unwrap() - duration_s).abs() < f64::EPSILON);
                        reported_indices(&plan)
                            .into_iter()
                            .map(move |i| start_s + plan.times_s[i])
                            .collect::<Vec<_>>()
                    })
                    .collect()
            };
            let whole = times(&[(0.0, COAST_S)]);
            // 840 s is a sample of 50 and of 0, 600 s one of 7.
            for (first_s, second_s) in [(709.3, 2001.0), (840.0, 1680.0), (600.0, 1800.0)] {
                let split = times(&[
                    (0.0, first_s),
                    (first_s, second_s - first_s),
                    (second_s, COAST_S - second_s),
                ]);
                assert_eq!(split.len(), whole.len(), "{n_samples} samples, burn at {first_s} s");
                for (a, b) in split.iter().zip(&whole) {
                    assert!((a - b).abs() < SAME_TIME_TOL_S);
                }
            }
        }
    }
}
