//! Searches for a point of a continuous function inside a known bracket.
//!
//! Both searches only need values, no derivatives, and cannot leave their
//! bracket.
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
