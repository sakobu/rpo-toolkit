//! Formation design: perches and arrivals that are passively safe by e/i separation.
//!
//! Designs relative orbits that keep a radial/cross-track separation from the
//! chief over a coast without burns, with the drift from J2 and differential drag
//! that the propagation model of the plan contains.
//!
//! # Architecture
//!
//! - [`perch`] (enforced): replaces the nominal perch by a passively safe one before
//!   targeting.
//! - [`waypoint`] (advisory): the passively safe arrival at each waypoint position, without
//!   modifying targeting.
//! - [`transit`] (advisory): separation along the planned coast arcs.
//! - `relative_ellipse`: safe shapes in closed form.
//! - `passive_coast`: drift over the coast, and the size that makes up for it.
//!
//! # References
//!
//! - D'Amico Eq. 2.17: ROE to RIC position
//! - D'Amico Eqs. 2.21 to 2.23: radial/cross-track separation
//! - D'Amico Eqs. 2.30 and 2.37: drift under J2 and differential drag

pub mod errors;
mod passive_coast;
pub mod perch;
mod relative_ellipse;
pub mod transit;
pub mod types;
pub mod waypoint;

pub use errors::FormationDesignError;
pub use types::{
    AppliedEiAlignment, EiAlignment, EiSample, PassivelySafeArrival, ArrivalConstraint,
    PerchDesign, FormationDesignReport, PassivelySafePerch, SafetyRequirements,
    TransitSafetyReport, ArrivalDesign, DEFAULT_COAST_S,
};

/// Largest change of the ROE (dimensionless norm) that a formation design may make.
///
/// At 0.01 the change is about 1% of the semi-major axis, 70 km at a 7000 km
/// orbit. Beyond it the neglected second order of D'Amico Eq. 2.17 is no longer
/// small against the separations that are designed here.
///
/// # References
///
/// - D'Amico Sec. 2.3.4 (ROE linearization validity)
pub const LINEARIZATION_PERTURBATION_BOUND: f64 = 0.01;

/// Change of the ROE per separation for a V-bar or R-bar perch:
/// `sqrt(|de|^2 + |di|^2) = sqrt(2) d_min` for the equal and parallel e/i vectors
/// of D'Amico Eq. 2.32.
///
/// With [`LINEARIZATION_PERTURBATION_BOUND`] this caps the separation that can be
/// asked for at `a * LINEARIZATION_PERTURBATION_BOUND / VBAR_RBAR_PERTURBATION_RATIO`.
/// It leaves out what the drift over the coast adds, so the engine can still
/// reject a separation slightly below the cap. The frontend `useAchievableCap`
/// hook reads this constant through `EngineConstants`.
pub const VBAR_RBAR_PERTURBATION_RATIO: f64 = std::f64::consts::SQRT_2;
