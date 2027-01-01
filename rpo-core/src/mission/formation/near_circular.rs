//! Linear ROE to RIC geometry around a circular chief (D'Amico Eq. 2.17).
//!
//! Only formation design uses this. Its simple structure is what gives the
//! position null space, and with it the e/i vectors, in closed form. Positions
//! that the vehicle has to reach come from [`crate::elements::roe_to_ric`].

use nalgebra::Vector3;

use crate::types::{MeanElements, QuasiNonsingularROE};

/// Smallest ROE that maps to a RIC position under D'Amico Eq. 2.17.
///
/// The pseudo-inverse of the three position rows
///
/// ```text
/// r_R / a = δa - δex cos u - δey sin u
/// r_I / a = δλ + 2 δex sin u - 2 δey cos u
/// r_C / a = δix sin u - δiy cos u
/// ```
///
/// which are mutually orthogonal with squared norms 2, 5 and 1, at any `u`.
///
/// # Invariants
/// - `chief.a_km > 0`
#[allow(clippy::similar_names)] // dex/dey are standard QNS ROE component names
pub(super) fn minimum_norm_roe(
    position_ric_km: &Vector3<f64>,
    chief: &MeanElements,
) -> QuasiNonsingularROE {
    let (sin_u, cos_u) = chief.mean_arg_of_lat().sin_cos();
    let scaled = position_ric_km / chief.a_km;
    let radial = scaled.x / 2.0;
    let in_track = scaled.y / 5.0;
    QuasiNonsingularROE {
        da: radial,
        dlambda: in_track,
        dex: -radial * cos_u + 2.0 * in_track * sin_u,
        dey: -radial * sin_u - 2.0 * in_track * cos_u,
        dix: scaled.z * sin_u,
        diy: -scaled.z * cos_u,
    }
}
