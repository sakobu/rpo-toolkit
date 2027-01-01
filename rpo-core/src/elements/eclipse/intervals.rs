//! Shadow intervals along a continuous path.
//!
//! Samples of a trajectory only tell between which two of them the spacecraft
//! enters or leaves the shadow, and a short pass between two samples is missed.
//! This module searches the path itself, so the times do not depend on any
//! sampling.
//!
//! # Method
//!
//! The spacecraft is in shadow while an angle is negative: the one left until
//! the disks of Sun and Earth touch on its sky, or for the umbra, until the
//! Earth covers the whole Sun (Montenbruck & Gill, Sec. 3.4). Both angles are
//! scanned along the path. Every turning point of the scan is refined, so that
//! a pass shorter than a scan step is found, and every change of sign is
//! bisected.

use hifitime::{Duration, Epoch};
use nalgebra::Vector3;

use crate::bracket_search::{bisect_sign_change, golden_section};
use crate::types::{EclipseInterval, EclipseState, EclipseSummary, StateVector, UmbraInterval};

use super::shadow::ApparentDisks;

/// Farthest the spacecraft may travel between two scan points, relative to its
/// distance from Earth's center, which for a circular orbit is an angle (rad).
///
/// The scanned angles turn about twice per orbit. At 0.05 rad, about 125 points
/// per orbit, they turn at most once between two points.
const SCAN_ARC_RAD: f64 = 0.05;

/// Convergence tolerance on shadow entry and exit times (s).
const CROSSING_TOL_S: f64 = 1.0e-6;

/// Find when a spacecraft is in Earth's shadow along a continuous path.
///
/// Intervals that are open at either end of the path are cut off there.
///
/// # Arguments
/// * `start`: epoch at the start of the path
/// * `duration_s`: length of the path (s)
/// * `state_at`: spacecraft ECI state at a time from the start of the path (s)
/// * `sun_at`: Sun position in ECI J2000 (km) at an epoch, usually
///   [`sun_position_eci_km`](super::sun_position_eci_km)
///
/// # Invariants
/// - `duration_s` is finite and not negative
/// - the position returned by `state_at` is continuous over the path and never
///   at Earth's center. Its velocity only sets the scan step, so it may jump at
///   a burn.
///
/// # Validity
/// Entry and exit times are exact to a microsecond for the given path and Sun.
/// The conical shadow model itself ignores Earth's oblateness and atmosphere,
/// see [`compute_eclipse_state`](super::compute_eclipse_state).
///
/// # Errors
/// Passes on the first error of `state_at` or `sun_at`.
pub fn find_eclipse_intervals<E>(
    start: Epoch,
    duration_s: f64,
    state_at: impl Fn(f64) -> Result<StateVector, E>,
    sun_at: impl Fn(Epoch) -> Result<Vector3<f64>, E>,
) -> Result<EclipseSummary, E> {
    let epoch_at = |t: f64| start + Duration::from_seconds(t);
    let disks_of = |position_km: &Vector3<f64>, t: f64| {
        Ok(ApparentDisks::new(position_km, &sun_at(epoch_at(t))?))
    };
    let disks_at = |t: f64| disks_of(&state_at(t)?.position_eci_km, t);

    let mut scan = Vec::new();
    let mut t = 0.0;
    loop {
        let state = state_at(t)?;
        scan.push((t, disks_of(&state.position_eci_km, t)?));
        if t >= duration_s {
            break;
        }
        let step_s =
            SCAN_ARC_RAD * state.position_eci_km.norm() / state.velocity_eci_km_s.norm();
        t = (t + step_s).min(duration_s);
    }
    let scan_of = |clearance: fn(&ApparentDisks) -> f64| -> Vec<(f64, f64)> {
        scan.iter().map(|(t, disks)| (*t, clearance(disks))).collect()
    };

    let shadow = negative_spans(&scan_of(ApparentDisks::penumbra_clearance_rad), |t| {
        Ok(disks_at(t)?.penumbra_clearance_rad())
    })?;
    let umbra = negative_spans(&scan_of(ApparentDisks::umbra_clearance_rad), |t| {
        Ok(disks_at(t)?.umbra_clearance_rad())
    })?;

    let mut intervals = Vec::with_capacity(shadow.len());
    for span in &shadow {
        let umbra: Vec<UmbraInterval> = umbra
            .iter()
            .filter(|u| u.start_s < span.end_s && u.end_s > span.start_s)
            .map(|u| UmbraInterval { start: epoch_at(u.start_s), end: epoch_at(u.end_s) })
            .collect();
        let state = if umbra.is_empty() {
            EclipseState::Penumbra { shadow_fraction: disks_at(span.lowest_s)?.shadow_fraction() }
        } else {
            EclipseState::Umbra
        };
        intervals.push(EclipseInterval {
            start: epoch_at(span.start_s),
            end: epoch_at(span.end_s),
            duration_s: span.end_s - span.start_s,
            state,
            umbra,
        });
    }
    Ok(summarize(intervals, duration_s))
}

/// Total and longest time in shadow of a path that is `duration_s` long.
fn summarize(intervals: Vec<EclipseInterval>, duration_s: f64) -> EclipseSummary {
    let total_shadow_duration_s: f64 = intervals.iter().map(|i| i.duration_s).sum();
    EclipseSummary {
        total_shadow_duration_s,
        time_in_shadow_fraction: if duration_s > 0.0 {
            total_shadow_duration_s / duration_s
        } else {
            0.0
        },
        max_shadow_duration_s: intervals.iter().map(|i| i.duration_s).fold(0.0, f64::max),
        intervals,
    }
}

/// Stretch of a path on which a function is negative.
#[allow(clippy::struct_field_names)] // units are part of the names
struct NegativeSpan {
    /// Start of the stretch (s).
    start_s: f64,
    /// End of the stretch (s).
    end_s: f64,
    /// Time of the lowest value (s).
    lowest_s: f64,
}

/// Find every stretch on which a continuous function of time is negative.
///
/// `scan` holds times in increasing order with the value at each. The function
/// must turn at most once between two of them.
fn negative_spans<E>(
    scan: &[(f64, f64)],
    value_at: impl Fn(f64) -> Result<f64, E>,
) -> Result<Vec<NegativeSpan>, E> {
    let points = with_turning_points(scan, &value_at)?;

    let mut spans = Vec::new();
    let mut open: Option<(f64, (f64, f64))> = None;
    for (i, &(t, value)) in points.iter().enumerate() {
        let previous = i.checked_sub(1).map(|p| points[p]);
        if value < 0.0 {
            let (start_s, lowest) = match (open, previous) {
                (Some((start_s, lowest)), _) => {
                    (start_s, if value < lowest.1 { (t, value) } else { lowest })
                }
                (None, None) => (t, (t, value)),
                (None, Some((before, _))) => {
                    (bisect_sign_change(&value_at, before, t, CROSSING_TOL_S)?, (t, value))
                }
            };
            open = Some((start_s, lowest));
        } else if let (Some((start_s, lowest)), Some((before, _))) = (open.take(), previous) {
            let end_s = bisect_sign_change(&value_at, before, t, CROSSING_TOL_S)?;
            spans.push(NegativeSpan { start_s, end_s, lowest_s: lowest.0 });
        }
    }
    if let (Some((start_s, lowest)), Some(&(end_s, _))) = (open, points.last()) {
        spans.push(NegativeSpan { start_s, end_s, lowest_s: lowest.0 });
    }
    spans.retain(|span| span.end_s > span.start_s);
    Ok(spans)
}

/// The scan with the turning points between its points added, in time order.
///
/// Only those that matter for the sign are added: every minimum, and maxima
/// inside a negative stretch.
fn with_turning_points<E>(
    scan: &[(f64, f64)],
    value_at: &impl Fn(f64) -> Result<f64, E>,
) -> Result<Vec<(f64, f64)>, E> {
    let mut points = scan.to_vec();
    for (i, &(_, value)) in scan.iter().enumerate() {
        let before = scan[i.saturating_sub(1)];
        let after = scan[(i + 1).min(scan.len() - 1)];
        let is_min = value <= before.1 && value <= after.1;
        let is_max = value >= before.1 && value >= after.1;
        // A flat stretch has no turning point.
        if is_min == is_max || (is_max && value >= 0.0) {
            continue;
        }
        let sign = if is_min { 1.0 } else { -1.0 };
        let (lowest, t) =
            golden_section(|t| Ok((sign * value_at(t)?, t)), before.0, after.0)?;
        points.push((t, sign * lowest));
    }
    points.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(points)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constants::{AU_KM, MU_EARTH, R_EARTH, SUN_RADIUS_KM, TWO_PI};
    use crate::elements::eclipse::{compute_eclipse_state, sun_position_eci_km};
    use crate::elements::keplerian_conversions::ConversionError;
    use crate::elements::mean_osculating::mean_to_state;
    use crate::test_helpers::{iss_like_elements, test_epoch};
    use crate::types::MeanElements;
    use std::convert::Infallible;

    /// Time tolerance against the closed-form shadow cone (s). The search stops
    /// at 1 us, and the angle between Sun and Earth, from an arc cosine, is good
    /// to about 1e-15 rad.
    const CLOSED_FORM_TOL_S: f64 = 1.0e-5;

    /// Expected ISS eclipse duration per orbit (~35 min = 2100 s).
    /// Published: ~36 min typical for low beta angle.
    const ISS_ECLIPSE_DURATION_EXPECTED_S: f64 = 2100.0;

    /// Tolerance on ISS eclipse duration (5 min) for the beta angle at the test
    /// epoch.
    const ISS_ECLIPSE_DURATION_TOL_S: f64 = 300.0;

    /// Circular orbit whose plane is tilted by `beta_rad` against a Sun on the
    /// +X axis. It passes closest to the shadow axis at `mid_s`.
    struct CircularOrbit {
        radius_km: f64,
        beta_rad: f64,
        mid_s: f64,
    }

    impl CircularOrbit {
        fn rate_rad_s(&self) -> f64 {
            (MU_EARTH / self.radius_km.powi(3)).sqrt()
        }

        fn period_s(&self) -> f64 {
            TWO_PI / self.rate_rad_s()
        }

        fn state_at(&self, t: f64) -> StateVector {
            let (sin_u, cos_u) = (self.rate_rad_s() * (t - self.mid_s)).sin_cos();
            let (sin_b, cos_b) = self.beta_rad.sin_cos();
            let speed_km_s = self.rate_rad_s() * self.radius_km;
            StateVector {
                epoch: test_epoch() + Duration::from_seconds(t),
                position_eci_km: self.radius_km * Vector3::new(-cos_u * cos_b, sin_u, cos_u * sin_b),
                velocity_eci_km_s: speed_km_s * Vector3::new(sin_u * cos_b, cos_u, -sin_u * sin_b),
            }
        }

        fn eclipses(&self, duration_s: f64) -> EclipseSummary {
            find_eclipse_intervals(
                test_epoch(),
                duration_s,
                |t| Ok::<_, Infallible>(self.state_at(t)),
                |_| Ok(Vector3::new(AU_KM, 0.0, 0.0)),
            )
            .unwrap()
        }

        /// Half the time spent within `angle_rad` of the shadow axis.
        fn half_time_s(&self, angle_rad: f64) -> f64 {
            (angle_rad.cos() / self.beta_rad.cos()).acos() / self.rate_rad_s()
        }
    }

    /// Angle from the shadow axis at which an orbit crosses the penumbra cone.
    /// The cone touches Sun and Earth, with its tip between them, so its half
    /// angle `a` has `sin a = (R_sun + R_earth) / D`. A point at distance `r` on
    /// it is `asin(R_earth / r) + a` off the axis.
    fn penumbra_edge_rad(radius_km: f64) -> f64 {
        (R_EARTH / radius_km).asin() + ((SUN_RADIUS_KM + R_EARTH) / AU_KM).asin()
    }

    /// The same for the umbra cone, whose tip is behind the Earth.
    fn umbra_edge_rad(radius_km: f64) -> f64 {
        (R_EARTH / radius_km).asin() - ((SUN_RADIUS_KM - R_EARTH) / AU_KM).asin()
    }

    fn seconds(epoch: Epoch) -> f64 {
        (epoch - test_epoch()).to_seconds()
    }

    fn assert_close(actual_s: f64, expected_s: f64, what: &str) {
        assert!(
            (actual_s - expected_s).abs() < CLOSED_FORM_TOL_S,
            "{what}: {actual_s} s, expected {expected_s} s"
        );
    }

    /// Entry and exit of penumbra and umbra against the closed-form cones.
    #[test]
    fn crossings_match_the_shadow_cones() {
        for radius_km in [6778.0, 7178.0, 26_560.0, 42_164.0] {
            for beta_rad in [0.0, 0.1] {
                let period_s = CircularOrbit { radius_km, beta_rad, mid_s: 0.0 }.period_s();
                for mid in [0.4, 0.537] {
                    let orbit = CircularOrbit { radius_km, beta_rad, mid_s: mid * period_s };
                    let summary = orbit.eclipses(2.0 * period_s);
                    assert_eq!(summary.intervals.len(), 2);
                    for (k, interval) in (0..).zip(&summary.intervals) {
                        let mid_s = orbit.mid_s + f64::from(k) * period_s;
                        let half_s = orbit.half_time_s(penumbra_edge_rad(radius_km));
                        assert_close(seconds(interval.start), mid_s - half_s, "entry");
                        assert_close(seconds(interval.end), mid_s + half_s, "exit");
                        assert_close(interval.duration_s, 2.0 * half_s, "duration");
                        assert_eq!(interval.state, EclipseState::Umbra);
                        assert_eq!(interval.umbra.len(), 1);
                        let half_s = orbit.half_time_s(umbra_edge_rad(radius_km));
                        assert_close(seconds(interval.umbra[0].start), mid_s - half_s, "umbra entry");
                        assert_close(seconds(interval.umbra[0].end), mid_s + half_s, "umbra exit");
                    }
                }
            }
        }
    }

    /// Passes shorter than a scan step, wherever they fall between two points.
    #[test]
    fn grazing_passes_are_found() {
        let radius_km = 6778.0;
        let edge_rad = penumbra_edge_rad(radius_km);
        for mid in [0.31, 0.313, 0.317, 0.32] {
            let graze = |depth_rad: f64| {
                let mut orbit =
                    CircularOrbit { radius_km, beta_rad: edge_rad - depth_rad, mid_s: 0.0 };
                orbit.mid_s = mid * orbit.period_s();
                orbit
            };
            let orbit = graze(1.0e-7);
            let summary = orbit.eclipses(orbit.period_s());
            assert_eq!(summary.intervals.len(), 1, "pass at {mid} of the orbit");
            let interval = &summary.intervals[0];
            // about 0.6 s long, far less than a scan step of 44 s
            assert!((interval.duration_s - 2.0 * orbit.half_time_s(edge_rad)).abs() < 1.0e-3);
            assert!(interval.umbra.is_empty());
            let EclipseState::Penumbra { shadow_fraction } = interval.state else {
                panic!("a graze stays in penumbra, got {:?}", interval.state);
            };
            let width_rad = edge_rad - umbra_edge_rad(radius_km);
            assert!((shadow_fraction - 1.0e-7 / width_rad).abs() < 1.0e-9, "{shadow_fraction}");

            let orbit = graze(-1.0e-7);
            assert!(orbit.eclipses(orbit.period_s()).intervals.is_empty());
        }
    }

    /// An orbit that dips into the penumbra without reaching the umbra reports
    /// the deepest shadow it gets to.
    #[test]
    fn penumbra_only_pass_reports_its_deepest_shadow() {
        let radius_km = 42_164.0;
        let (outer, inner) = (penumbra_edge_rad(radius_km), umbra_edge_rad(radius_km));
        let mut orbit =
            CircularOrbit { radius_km, beta_rad: inner + 0.25 * (outer - inner), mid_s: 0.0 };
        orbit.mid_s = 0.4 * orbit.period_s();
        let summary = orbit.eclipses(orbit.period_s());
        assert_eq!(summary.intervals.len(), 1);
        assert!(summary.intervals[0].umbra.is_empty());
        let EclipseState::Penumbra { shadow_fraction } = summary.intervals[0].state else {
            panic!("expected penumbra, got {:?}", summary.intervals[0].state);
        };
        assert!((shadow_fraction - 0.75).abs() < 1.0e-6, "{shadow_fraction}");
    }

    /// A path that starts and ends in shadow is cut off at its ends.
    #[test]
    fn open_intervals_are_cut_at_the_ends() {
        let mut orbit = CircularOrbit { radius_km: 6778.0, beta_rad: 0.0, mid_s: 0.0 };
        let period_s = orbit.period_s();
        let summary = orbit.eclipses(period_s);
        let half_s = orbit.half_time_s(penumbra_edge_rad(orbit.radius_km));
        assert_eq!(summary.intervals.len(), 2);
        assert_close(seconds(summary.intervals[0].start), 0.0, "start");
        assert_close(seconds(summary.intervals[0].end), half_s, "first exit");
        assert_close(seconds(summary.intervals[1].start), period_s - half_s, "second entry");
        assert_close(seconds(summary.intervals[1].end), period_s, "end");
        assert_close(summary.total_shadow_duration_s, 2.0 * half_s, "total");
        assert_close(summary.max_shadow_duration_s, half_s, "longest");
        assert!((summary.time_in_shadow_fraction - 2.0 * half_s / period_s).abs() < 1.0e-9);

        // entirely in shadow
        orbit.mid_s = 300.0;
        let summary = orbit.eclipses(600.0);
        assert_eq!(summary.intervals.len(), 1);
        assert!((summary.time_in_shadow_fraction - 1.0).abs() < 1.0e-9);
    }

    #[test]
    fn empty_path_has_no_intervals() {
        let orbit = CircularOrbit { radius_km: 6778.0, beta_rad: 0.0, mid_s: 0.0 };
        let summary = orbit.eclipses(0.0);
        assert!(summary.intervals.is_empty());
        assert!(summary.time_in_shadow_fraction.abs() < f64::EPSILON);
    }

    #[test]
    fn errors_are_passed_on() {
        let orbit = CircularOrbit { radius_km: 6778.0, beta_rad: 0.0, mid_s: 0.0 };
        let sun = Vector3::new(AU_KM, 0.0, 0.0);
        assert!(find_eclipse_intervals(test_epoch(), 9.0, |_| Err("state"), |_| Ok(sun)).is_err());
        assert!(
            find_eclipse_intervals(test_epoch(), 9.0, |t| Ok(orbit.state_at(t)), |_| Err("sun"))
                .is_err()
        );
    }

    /// State on a chief orbit that advances at its mean motion.
    fn coast(elements: MeanElements, t: f64) -> Result<StateVector, ConversionError> {
        let mean_anomaly_rad =
            (elements.mean_anomaly_rad + elements.mean_motion()? * t).rem_euclid(TWO_PI);
        mean_to_state(
            &MeanElements { mean_anomaly_rad, ..elements },
            test_epoch() + Duration::from_seconds(t),
        )
    }

    fn coast_eclipses(elements: MeanElements, duration_s: f64) -> EclipseSummary {
        find_eclipse_intervals(
            test_epoch(),
            duration_s,
            |t| coast(elements, t),
            |epoch| Ok(sun_position_eci_km(epoch)),
        )
        .unwrap()
    }

    /// Eccentric and circular orbits with the moving Sun: every sample of a
    /// dense scan has the state that the intervals say.
    #[test]
    fn intervals_agree_with_dense_samples() {
        for (a_km, e) in [(6778.0, 0.001), (9000.0, 0.25), (26_560.0, 0.7)] {
            for aop_rad in [0.0, 1.5, 3.0, 4.5] {
                let elements = MeanElements { a_km, e, aop_rad, ..iss_like_elements() };
                let period_s = elements.period().unwrap();
                let summary = coast_eclipses(elements, 1.5 * period_s);
                for k in 0..=6000 {
                    let t = 1.5 * period_s * f64::from(k) / 6000.0;
                    let state = coast(elements, t).unwrap();
                    let sampled = compute_eclipse_state(
                        &state.position_eci_km,
                        &sun_position_eci_km(state.epoch),
                    );
                    let inside =
                        |start: Epoch, end: Epoch| (start..=end).contains(&state.epoch);
                    let interval = summary.intervals.iter().find(|i| inside(i.start, i.end));
                    let in_umbra = interval
                        .is_some_and(|i| i.umbra.iter().any(|u| inside(u.start, u.end)));
                    assert_eq!(
                        (interval.is_some(), in_umbra),
                        (sampled != EclipseState::Sunlit, sampled == EclipseState::Umbra),
                        "a = {a_km} km, e = {e}, aop = {aop_rad}, t = {t} s"
                    );
                }
            }
        }
    }

    /// ISS completes about 15.5 orbits per day, with one eclipse of about
    /// 35 minutes in each.
    #[test]
    fn iss_has_one_eclipse_per_orbit() {
        let elements = iss_like_elements();
        let summary = coast_eclipses(elements, 16.0 * elements.period().unwrap());
        assert!((16..=17).contains(&summary.intervals.len()), "{}", summary.intervals.len());
        for interval in &summary.intervals[1..summary.intervals.len() - 1] {
            assert!(
                (interval.duration_s - ISS_ECLIPSE_DURATION_EXPECTED_S).abs()
                    < ISS_ECLIPSE_DURATION_TOL_S,
                "{} s",
                interval.duration_s
            );
        }
        for pair in summary.intervals.windows(2) {
            assert!(pair[0].end < pair[1].start);
        }
    }

    /// A dawn-dusk orbit at 1400 km stays in sunlight: its plane is at least
    /// 90 deg - 8.5 deg (tilt) - 23.5 deg (season) away from the shadow axis.
    #[test]
    fn dawn_dusk_orbit_has_no_eclipse() {
        let sun = sun_position_eci_km(test_epoch());
        let elements = MeanElements {
            a_km: 7778.0,
            e: 0.001,
            i_rad: 101.4_f64.to_radians(),
            raan_rad: sun.y.atan2(sun.x) + std::f64::consts::FRAC_PI_2,
            aop_rad: 0.0,
            mean_anomaly_rad: 0.0,
        };
        let summary = coast_eclipses(elements, elements.period().unwrap());
        assert!(summary.intervals.is_empty(), "{:?}", summary.intervals);
    }
}
