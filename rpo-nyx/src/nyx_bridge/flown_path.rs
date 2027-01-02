//! Flown states between samples.
//!
//! Full-physics propagation returns states at discrete times. Between two of
//! them the path follows the cubic Hermite polynomial that matches position and
//! velocity at both.
//!
//! # Validity
//!
//! The position error is at most `(w h)^4 / 384` of the orbit radius for
//! samples `h` seconds apart on an orbit with the angular rate `w` (de Boor, *A
//! Practical Guide to Splines*, Ch. IV). With the sampling of
//! [`LegSampling`](super::LegSampling), `w h <= 0.1`, this is under 2 m in low
//! Earth orbit, which the spacecraft covers in 0.3 ms.

use hifitime::Duration;

use rpo_core::types::StateVector;

use super::propagate::TimedState;

/// Position and velocity at `fraction` of the way between two states, from the
/// cubic that matches both.
pub(super) fn interpolate(
    from: &StateVector,
    to: &StateVector,
    span_s: f64,
    fraction: f64,
) -> StateVector {
    let u = fraction;
    let w = 1.0 - fraction;
    let (r0, v0) = (from.position_eci_km, from.velocity_eci_km_s);
    let (r1, v1) = (to.position_eci_km, to.velocity_eci_km_s);
    StateVector {
        epoch: from.epoch + Duration::from_seconds(u * span_s),
        position_eci_km: w * w * (1.0 + 2.0 * u) * r0
            + u * u * (1.0 + 2.0 * w) * r1
            + u * w * span_s * (w * v0 - u * v1),
        velocity_eci_km_s: 6.0 * u * w / span_s * (r1 - r0)
            + w * (1.0 - 3.0 * u) * v0
            + u * (3.0 * u - 2.0) * v1,
    }
}

/// State at a time along one spacecraft's path. `None` without samples.
///
/// `path` must be time-ordered. Two samples at the same time, as on both sides
/// of a burn, are allowed: the later one counts from then on. Times outside the
/// path give its first or last state.
pub(crate) fn state_on_path(path: &[TimedState], elapsed_s: f64) -> Option<StateVector> {
    let after = path.partition_point(|sample| sample.elapsed_s <= elapsed_s);
    let Some(from) = after.checked_sub(1).map(|i| &path[i]) else {
        return path.first().map(|sample| sample.state);
    };
    let Some(to) = path.get(after) else {
        return Some(from.state);
    };
    let span_s = to.elapsed_s - from.elapsed_s;
    let fraction = (elapsed_s - from.elapsed_s) / span_s;
    Some(interpolate(&from.state, &to.state, span_s, fraction))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rpo_core::elements::mean_to_state;
    use rpo_core::propagation::keplerian::propagate_keplerian;
    use rpo_core::test_helpers::{iss_like_elements, test_epoch};

    /// Bound from the module docs for samples 0.1 rad apart at 6800 km (km).
    const INTERPOLATION_TOL_KM: f64 = 2.0e-3;

    fn iss_path(n: u32, spacing_s: f64) -> Vec<TimedState> {
        let start = mean_to_state(&iss_like_elements(), test_epoch()).unwrap();
        propagate_keplerian(&start, f64::from(n) * spacing_s, n)
            .unwrap()
            .into_iter()
            .map(|state| TimedState {
                elapsed_s: (state.epoch - test_epoch()).to_seconds(),
                state,
            })
            .collect()
    }

    #[test]
    fn path_between_samples_follows_the_orbit() {
        let coarse = iss_path(10, 80.0);
        for exact in iss_path(160, 5.0) {
            let found = state_on_path(&coarse, exact.elapsed_s).unwrap();
            let error_km = (found.position_eci_km - exact.state.position_eci_km).norm();
            assert!(error_km < INTERPOLATION_TOL_KM, "{error_km} km at {} s", exact.elapsed_s);
            assert!((found.epoch - exact.state.epoch).to_seconds().abs() < 1.0e-6);
        }
    }

    #[test]
    fn path_has_ends_and_allows_repeated_times() {
        assert!(state_on_path(&[], 0.0).is_none());
        let mut path = iss_path(2, 80.0);
        path.insert(1, path[1].clone());
        let at = |t: f64| state_on_path(&path, t).unwrap().position_eci_km;
        assert_eq!(at(-1.0), path[0].state.position_eci_km);
        assert!((at(80.0) - path[1].state.position_eci_km).norm() < 1.0e-9);
        assert_eq!(at(1000.0), path[3].state.position_eci_km);
    }
}
