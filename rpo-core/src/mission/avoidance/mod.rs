//! Collision avoidance (COLA) maneuver computation via inverse GVE.
//!
//! Implements collision avoidance maneuver design using the inverse of the
//! Gauss Variational Equation (GVE) B matrix (D'Amico Eqs. 2.38-2.56), and flies
//! it as part of a planned leg: [`apply_cola`] adds the burn that returns to the
//! waypoint.

mod classify;
mod rejoin;
pub(crate) mod solve;
pub(crate) mod types;
mod verify;

pub use rejoin::apply_cola;
pub use solve::compute_avoidance;
pub use types::{AvoidanceError, AvoidanceManeuver, ColaConfig, CorrectionType};
