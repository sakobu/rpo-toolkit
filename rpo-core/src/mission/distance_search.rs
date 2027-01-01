//! Smallest distances along a continuous path.
//!
//! Samples of a trajectory only bound the closest distance from above: a pass
//! between two of them is missed. This module searches the path itself. It is
//! independent of how states are obtained, so the closed-form plan and a flown
//! trajectory interpolated between samples share it.
//!
//! # Method
//!
//! The distance is scanned at points given by the caller, and every local
//! minimum of the scan is refined by golden-section search on the distance.
//! Searching for the distance, not for a zero of the range rate, needs no
//! velocity. A modelled velocity need not be exactly the time derivative of the
//! modelled position.
//!
//! # References
//! - Brent, "Algorithms for Minimization without Derivatives", 1973, Ch. 5
//!   (golden-section search)
//!
//! # Validity
//! - The distance must be continuous between scan points.
//! - Scan points must be close enough that the distance turns at most once
//!   between two of them, see [`MAX_SCAN_ARC_RAD`].

/// Farthest two scan points may be apart, as an angle travelled by the chief
/// (rad). Relative motion varies on the scale of the orbit and its first
/// harmonics, so 0.01 rad, about 600 points per orbit, is far below the scale
/// on which a distance can turn twice.
pub const MAX_SCAN_ARC_RAD: f64 = 0.01;

/// Convergence tolerance on the location of a minimum, as a fraction of the
/// bracket it started in. Brackets span at most two scan steps, about 20 s in
/// low orbit, so this is 20 us. The distance error is of second order in it.
const BRACKET_FRACTION_TOL: f64 = 1.0e-6;

/// Golden-section steps to shrink a bracket below [`BRACKET_FRACTION_TOL`]:
/// `ln(1e6) / ln(1.618) = 28.7`.
const MAX_GOLDEN_STEPS: u32 = 30;

/// Inverse golden ratio, `(sqrt(5) - 1) / 2`.
const INV_GOLDEN_RATIO: f64 = 0.618_033_988_749_894_9;

/// Local minimum of a distance along a path and the state where it happens.
#[derive(Debug, Clone)]
pub struct DistanceMinimum<S> {
    /// Distance at the minimum (km).
    pub distance_km: f64,
    /// State at that point of the path.
    pub at: S,
}

/// Smallest rise of the distance between two minima that keeps them apart (km).
/// Along a path of constant distance, rounding makes a minimum of every other
/// point. 1 mm is far above that noise, about 1e-9 km, and far below any
/// distance that matters for safety.
const MIN_RISE_BETWEEN_MINIMA_KM: f64 = 1.0e-6;

/// Find every local minimum of a distance along a path, in path order.
///
/// An end of the path counts if the distance grows away from it. Minima with
/// a rise of less than 1 mm between them are one, at the lowest of them. At least one minimum is found unless `scan` is empty.
///
/// # Arguments
/// * `scan`: states along the path with the parameter each belongs to, usually
///   a time. Passing them in lets several distances share one scan.
/// * `state_at`: state at any parameter between two scan points
/// * `distance_km`: distance to minimize (km)
///
/// # Invariants
/// - parameters in `scan` increase strictly
/// - `state_at` agrees with `scan` at the scan points
///
/// # Errors
/// Passes on the first error of `state_at` or `distance_km`.
pub fn find_distance_minima<S: Clone, E>(
    scan: &[(f64, S)],
    state_at: impl Fn(f64) -> Result<S, E>,
    distance_km: impl Fn(&S) -> Result<f64, E>,
) -> Result<Vec<DistanceMinimum<S>>, E> {
    let mut values = Vec::with_capacity(scan.len());
    for (_, state) in scan {
        values.push(distance_km(state)?);
    }

    let mut minima: Vec<DistanceMinimum<S>> = Vec::new();
    // Largest scan value since the last minimum.
    let mut crest_km = f64::NEG_INFINITY;
    for (i, &value) in values.iter().enumerate() {
        crest_km = crest_km.max(value);
        let before = i.saturating_sub(1);
        let after = (i + 1).min(scan.len() - 1);
        if value > values[before] || value > values[after] {
            continue;
        }
        let mut found = DistanceMinimum { distance_km: value, at: scan[i].1.clone() };
        // A flat stretch has nothing to refine.
        if value < values[before] || value < values[after] {
            let refined = golden_section(&state_at, &distance_km, scan[before].0, scan[after].0)?;
            if refined.distance_km < found.distance_km {
                found = refined;
            }
        }
        match minima.last_mut() {
            Some(last)
                if crest_km - last.distance_km.max(found.distance_km)
                    < MIN_RISE_BETWEEN_MINIMA_KM =>
            {
                if found.distance_km < last.distance_km {
                    *last = found;
                    crest_km = value;
                }
            }
            _ => {
                minima.push(found);
                crest_km = value;
            }
        }
    }
    Ok(minima)
}

/// Find the smallest distance along a path, ends included.
///
/// The first one if several are equal. Returns `None` if `scan` is empty. See
/// [`find_distance_minima`] for the arguments and invariants.
///
/// # Errors
/// Passes on the first error of `state_at` or `distance_km`.
pub fn find_minimum_distance<S: Clone, E>(
    scan: &[(f64, S)],
    state_at: impl Fn(f64) -> Result<S, E>,
    distance_km: impl Fn(&S) -> Result<f64, E>,
) -> Result<Option<DistanceMinimum<S>>, E> {
    Ok(find_distance_minima(scan, state_at, distance_km)?
        .into_iter()
        .min_by(|a, b| a.distance_km.total_cmp(&b.distance_km)))
}

/// Golden-section search for a minimum inside `[lo, hi]` (Brent 1973, Ch. 5).
fn golden_section<S, E>(
    state_at: &impl Fn(f64) -> Result<S, E>,
    distance_km: &impl Fn(&S) -> Result<f64, E>,
    mut lo: f64,
    mut hi: f64,
) -> Result<DistanceMinimum<S>, E> {
    let evaluate = |x: f64| -> Result<DistanceMinimum<S>, E> {
        let at = state_at(x)?;
        Ok(DistanceMinimum { distance_km: distance_km(&at)?, at })
    };
    let tolerance = BRACKET_FRACTION_TOL * (hi - lo);
    let mut x1 = hi - INV_GOLDEN_RATIO * (hi - lo);
    let mut x2 = lo + INV_GOLDEN_RATIO * (hi - lo);
    let mut m1 = evaluate(x1)?;
    let mut m2 = evaluate(x2)?;
    for _ in 0..MAX_GOLDEN_STEPS {
        if hi - lo < tolerance {
            break;
        }
        if m1.distance_km < m2.distance_km {
            hi = x2;
            x2 = x1;
            m2 = m1;
            x1 = hi - INV_GOLDEN_RATIO * (hi - lo);
            m1 = evaluate(x1)?;
        } else {
            lo = x1;
            x1 = x2;
            m1 = m2;
            x2 = lo + INV_GOLDEN_RATIO * (hi - lo);
            m2 = evaluate(x2)?;
        }
    }
    Ok(if m1.distance_km < m2.distance_km { m1 } else { m2 })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::convert::Infallible;

    /// Location tolerance: [`BRACKET_FRACTION_TOL`] of brackets up to 2 wide,
    /// plus the `sqrt(f64::EPSILON)` limit of comparing values near a minimum.
    const LOCATION_TOL: f64 = 1.0e-5;
    /// Values are of second order in the location error.
    const VALUE_TOL_KM: f64 = 1.0e-9;

    fn minimum(points: &[f64], f: impl Fn(f64) -> f64) -> Option<DistanceMinimum<f64>> {
        let scan: Vec<(f64, f64)> = points.iter().map(|&x| (x, x)).collect();
        find_minimum_distance(&scan, Ok::<_, Infallible>, |&x| Ok(f(x))).unwrap()
    }

    #[test]
    fn finds_a_minimum_between_points() {
        let found = minimum(&[0.0, 1.0, 2.0, 3.0], |x| (x - 1.4).powi(2) + 0.1).unwrap();
        assert!((found.at - 1.4).abs() < LOCATION_TOL);
        assert!((found.distance_km - 0.1).abs() < VALUE_TOL_KM);
    }

    /// The lowest scan point is not next to the lowest point of the path.
    #[test]
    fn refines_every_local_minimum() {
        let f = |x: f64| if x < 3.0 { 0.5 + (x - 1.0).abs() } else { 0.1 + (x - 4.5).abs() };
        let found = minimum(&[0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0], f).unwrap();
        assert!((found.at - 4.5).abs() < LOCATION_TOL);
    }

    #[test]
    fn keeps_a_minimum_at_either_end() {
        let rising = minimum(&[0.0, 1.0, 2.0], |x| x + 1.0).unwrap();
        assert!(rising.at.abs() < f64::EPSILON);
        let falling = minimum(&[0.0, 1.0, 2.0], |x| 3.0 - x).unwrap();
        assert!((falling.at - 2.0).abs() < f64::EPSILON);
    }

    /// Two equal scan points with the minimum between them.
    #[test]
    fn finds_a_minimum_between_equal_points() {
        let found = minimum(&[0.0, 1.0, 2.0, 3.0], |x| (x - 1.5).abs()).unwrap();
        assert!((found.at - 1.5).abs() < LOCATION_TOL);
    }

    #[test]
    fn constant_distance() {
        let found = minimum(&[0.0, 1.0, 2.0, 3.0], |_| 0.3).unwrap();
        assert!((found.distance_km - 0.3).abs() < f64::EPSILON);
    }

    fn minima(points: &[f64], f: impl Fn(f64) -> f64) -> Vec<f64> {
        let scan: Vec<(f64, f64)> = points.iter().map(|&x| (x, x)).collect();
        find_distance_minima(&scan, Ok::<_, Infallible>, |&x| Ok(f(x)))
            .unwrap()
            .iter()
            .map(|m| m.at)
            .collect()
    }

    /// Both ends and the middle of `cos(x)` shifted to be lowest there.
    #[test]
    fn finds_every_minimum_and_both_ends() {
        let points: Vec<f64> = (0..=40).map(|i| f64::from(i) * 0.1 * std::f64::consts::PI).collect();
        let found = minima(&points, |x| 2.0 - x.cos());
        let expected = [0.0, std::f64::consts::TAU, 2.0 * std::f64::consts::TAU];
        assert_eq!(found.len(), expected.len(), "{found:?}");
        for (at, want) in found.iter().zip(expected) {
            assert!((at - want).abs() < LOCATION_TOL, "{at}, expected {want}");
        }
    }

    /// An end where the distance still grows is not a minimum.
    #[test]
    fn end_that_recedes_is_not_a_minimum() {
        assert_eq!(minima(&[0.0, 1.0, 2.0], |x| x).len(), 1);
        assert_eq!(minima(&[0.0, 1.0, 2.0], |x| 2.0 - x).len(), 1);
    }

    /// Ripples below the minimum rise are noise, above it they are passes.
    #[test]
    fn ripples_of_rounding_size_are_one_minimum() {
        let points: Vec<f64> = (0..100).map(f64::from).collect();
        let ripple = |size_km: f64| move |x: f64| 0.5 + size_km * (x * 2.0).sin();
        assert_eq!(minima(&points, ripple(1.0e-9)).len(), 1);
        assert!(minima(&points, ripple(1.0e-3)).len() > 10);
    }

    #[test]
    fn single_point_and_no_points() {
        assert!((minimum(&[2.0], |x| x).unwrap().distance_km - 2.0).abs() < f64::EPSILON);
        assert!(minimum(&[], |x| x).is_none());
    }

    #[test]
    fn passes_errors_on() {
        let scan = [(0.0, 0.0), (1.0, 1.0)];
        assert!(find_minimum_distance(&scan, |_| Err("state"), |&x: &f64| Ok(x)).is_err());
        assert!(find_minimum_distance(&scan, Ok, |_: &f64| Err("distance")).is_err());
    }
}
