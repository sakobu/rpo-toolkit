//! Searches for a point of a continuous function inside a known bracket, and for
//! the minima of one that has been scanned.
//!
//! They only need values, no derivatives, and cannot leave their bracket.
//!
//! # References
//! - Brent, "Algorithms for Minimization without Derivatives", 1973, Ch. 4
//!   (bisection) and Ch. 5 (golden-section search)

/// Convergence tolerance on the location of a minimum, as a fraction of the
/// bracket it started in. For a bracket of 20 s this is 20 us. The error of the
/// minimum value is of second order in it.
const BRACKET_FRACTION_TOL: f64 = 1.0e-6;

/// Golden-section steps to shrink a bracket below [`BRACKET_FRACTION_TOL`]:
/// `ln(1e6) / ln(1.618) = 28.7`.
const MAX_GOLDEN_STEPS: u32 = 30;

/// Inverse golden ratio, `(sqrt(5) - 1) / 2`.
const INV_GOLDEN_RATIO: f64 = 0.618_033_988_749_894_9;

/// Golden-section search for a minimum inside `[lo, hi]` (Brent 1973, Ch. 5).
///
/// `evaluate` returns the value to minimize and anything the caller wants to
/// keep from that point. The result is what it returned at the minimum.
///
/// # Invariants
/// - `lo <= hi`, and the function turns at most once between them
///
/// # Errors
/// Passes on the first error of `evaluate`.
pub(crate) fn golden_section<S, E>(
    evaluate: impl Fn(f64) -> Result<(f64, S), E>,
    mut lo: f64,
    mut hi: f64,
) -> Result<(f64, S), E> {
    let tolerance = BRACKET_FRACTION_TOL * (hi - lo);
    let mut x1 = hi - INV_GOLDEN_RATIO * (hi - lo);
    let mut x2 = lo + INV_GOLDEN_RATIO * (hi - lo);
    let mut m1 = evaluate(x1)?;
    let mut m2 = evaluate(x2)?;
    for _ in 0..MAX_GOLDEN_STEPS {
        if hi - lo < tolerance {
            break;
        }
        if m1.0 < m2.0 {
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
    Ok(if m1.0 < m2.0 { m1 } else { m2 })
}

/// Local minimum of a scanned function.
pub(crate) struct ScanMinimum<S> {
    /// Scan point with the lowest value around the minimum.
    pub(crate) index: usize,
    /// Value and state between the scan points next to it, if lower than there.
    pub(crate) refined: Option<(f64, S)>,
}

/// Find every local minimum of a scanned function, in order, and refine it by
/// golden-section search between the scan points on either side. An end counts if
/// the function grows away from it, and so does every point of a flat stretch.
///
/// # Arguments
/// * `points`: scan points, strictly increasing
/// * `values`: value at each scan point
/// * `evaluate`: value at any point of the scan range, and anything the caller
///   wants to keep from there
///
/// # Invariants
/// - `points` and `values` are of equal length
/// - the function turns at most once between two scan points
///
/// # Errors
/// Passes on the first error of `evaluate`.
pub(crate) fn scan_minima<S, E>(
    points: &[f64],
    values: &[f64],
    evaluate: impl Fn(f64) -> Result<(f64, S), E>,
) -> Result<Vec<ScanMinimum<S>>, E> {
    let mut minima = Vec::new();
    for (index, &value) in values.iter().enumerate() {
        let before = index.saturating_sub(1);
        let after = (index + 1).min(values.len() - 1);
        if value > values[before] || value > values[after] {
            continue;
        }
        // A flat stretch has nothing to refine.
        let refined = if value < values[before] || value < values[after] {
            Some(golden_section(&evaluate, points[before], points[after])?)
                .filter(|(lowest, _)| *lowest < value)
        } else {
            None
        };
        minima.push(ScanMinimum { index, refined });
    }
    Ok(minima)
}

/// Smallest value of a scanned function, infinite for an empty scan. See
/// [`scan_minima`] for the arguments, invariants and errors.
pub(crate) fn minimum_along_scan<E>(
    points: &[f64],
    values: &[f64],
    value_at: impl Fn(f64) -> Result<f64, E>,
) -> Result<f64, E> {
    let minima = scan_minima(points, values, |x| Ok((value_at(x)?, ())))?;
    Ok(minima
        .into_iter()
        .map(|minimum| minimum.refined.map_or(values[minimum.index], |(value, ())| value))
        .fold(f64::INFINITY, f64::min))
}

/// Bisect for the point where a function changes sign inside `[lo, hi]`, to
/// within `tolerance` (Brent 1973, Ch. 4).
///
/// # Invariants
/// - the function is negative at exactly one of `lo` and `hi`
/// - `tolerance` is positive
///
/// # Errors
/// Passes on the first error of `evaluate`.
pub(crate) fn bisect_sign_change<E>(
    evaluate: impl Fn(f64) -> Result<f64, E>,
    mut lo: f64,
    mut hi: f64,
    tolerance: f64,
) -> Result<f64, E> {
    let negative_at_lo = evaluate(lo)? < 0.0;
    while hi - lo > tolerance {
        let mid = lo + 0.5 * (hi - lo);
        // The bracket is down to neighboring floating-point numbers.
        if mid <= lo || mid >= hi {
            break;
        }
        if (evaluate(mid)? < 0.0) == negative_at_lo {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Ok(lo + 0.5 * (hi - lo))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::convert::Infallible;

    #[test]
    fn golden_section_finds_the_bottom() {
        let parabola = |x: f64| Ok::<_, Infallible>(((x - 1.3).powi(2) - 2.0, x));
        let (value, x) = golden_section(parabola, 0.0, 4.0).unwrap();
        // 4 * BRACKET_FRACTION_TOL, and its square for the value
        assert!((x - 1.3).abs() < 4.0e-6, "{x}");
        assert!((value + 2.0).abs() < 1.0e-10, "{value}");
    }

    /// The lower of two minima lies next to the higher scan point.
    #[test]
    fn minimum_along_a_scan_is_refined() {
        let value_at = |x: f64| if x < 3.0 { 0.5 + (x - 1.0).abs() } else { 0.1 + (x - 4.5).abs() };
        let points = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        let values = points.map(value_at);
        let found = minimum_along_scan(&points, &values, |x| Ok::<_, Infallible>(value_at(x)));
        // 2 * BRACKET_FRACTION_TOL, as the function is not flat at its minimum
        assert!((found.unwrap() - 0.1).abs() < 2.0e-6);
    }

    /// An infinite value next to a minimum does not hide it.
    #[test]
    fn minimum_next_to_an_infinite_value() {
        let value_at = |x: f64| if x > 0.0 { 1.0 + x } else { f64::INFINITY };
        let points = [0.0, 1.0, 2.0];
        let values = points.map(value_at);
        let found = minimum_along_scan(&points, &values, |x| Ok::<_, Infallible>(value_at(x))).unwrap();
        // The function falls to 1 towards its infinite end.
        assert!((found - 1.0).abs() < 2.0e-6, "{found}");
        assert!(minimum_along_scan(&[], &[], Ok::<f64, Infallible>).unwrap().is_infinite());
    }

    #[test]
    fn bisection_finds_a_root_in_both_directions() {
        let tolerance = 1.0e-9;
        let rising = bisect_sign_change(|x: f64| Ok::<_, Infallible>(x * x - 2.0), 0.0, 2.0, tolerance);
        let falling = bisect_sign_change(|x: f64| Ok::<_, Infallible>(2.0 - x * x), 0.0, 2.0, tolerance);
        assert!((rising.unwrap() - 2.0_f64.sqrt()).abs() < tolerance);
        assert!((falling.unwrap() - 2.0_f64.sqrt()).abs() < tolerance);
    }

    /// A tolerance below the spacing of floating-point numbers still ends.
    #[test]
    fn bisection_stops_at_machine_precision() {
        let root = bisect_sign_change(|x: f64| Ok::<_, Infallible>(x - 1.0e9), 0.0, 3.0e9, 1.0e-300);
        assert!((root.unwrap() - 1.0e9).abs() < 1.0e-6);
    }

    #[test]
    fn errors_are_passed_on() {
        assert!(golden_section(|_| Err::<(f64, ()), _>("no"), 0.0, 1.0).is_err());
        assert!(bisect_sign_change(|_| Err("no"), 0.0, 1.0, 0.1).is_err());
    }
}
