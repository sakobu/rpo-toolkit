//! Error types for formation design operations.

use crate::constants::SECONDS_PER_HOUR;
use crate::elements::keplerian_conversions::ConversionError;
use crate::elements::roe_to_ric::RicError;
use crate::mission::safety::SafetyError;
use crate::propagation::propagator::PropagationError;
use crate::types::KeplerError;

/// Errors from formation design operations.
#[derive(Debug, Clone, thiserror::Error)]
pub enum FormationDesignError {
    /// A V-bar or R-bar perch without an offset.
    #[error("perch has no offset from the chief, at mean arg lat = {mean_arg_lat_rad:.6} rad")]
    SingularGeometry {
        /// Chief mean argument of latitude at the perch (rad).
        mean_arg_lat_rad: f64,
    },
    /// The requested separation needs a change of the ROE beyond
    /// [`super::LINEARIZATION_PERTURBATION_BOUND`].
    #[error(
        "requested separation {requested_km:.6} km exceeds achievable {achievable_km:.6} km within linearization bounds"
    )]
    SeparationUnachievable {
        /// Requested separation (km).
        requested_km: f64,
        /// Maximum achievable separation within linearization bound (km).
        achievable_km: f64,
    },
    /// The position is nearer to the flight path of the chief than the separation.
    /// Every relative orbit through it comes at least that near.
    #[error(
        "position is {offset_km:.3} km above, below or beside the chief's path, closer than the required separation of {requested_km:.3} km"
    )]
    PositionTooClose {
        /// Requested separation (km).
        requested_km: f64,
        /// Radial/cross-track distance of the position (km).
        offset_km: f64,
    },
    /// No formation of this kind keeps the separation until the end of the coast.
    #[error(
        "separation falls to {held_km:.3} km within {:.1} h without burns, below the required {requested_km:.3} km",
        coast_s / SECONDS_PER_HOUR
    )]
    SeparationNotHeld {
        /// Requested separation (km).
        requested_km: f64,
        /// Largest separation found that is kept over the whole coast (km).
        held_km: f64,
        /// Length of the coast (s).
        coast_s: f64,
    },
    /// A perch was given to a mission that starts in proximity. Only a transfer
    /// can take the deputy to a perch.
    #[error("the deputy starts in proximity, so there is no transfer to aim at a perch")]
    NoTransferToPerch,
    /// The coast to hold the separation over is negative or not finite.
    #[error("coast duration must be finite and not negative, got {coast_s} s")]
    InvalidCoastDuration {
        /// Requested coast (s).
        coast_s: f64,
    },
    /// The safe geometry could not be moved onto the requested position.
    #[error("safe geometry misses the requested position by {position_error_km:.3e} km")]
    PositionNotReached {
        /// Distance left to the requested RIC position (km).
        position_error_km: f64,
    },
    /// Chief mean elements are invalid (e.g., `a_km` <= 0, e >= 1).
    #[error(transparent)]
    InvalidChiefElements(#[from] ConversionError),
    /// Safety analysis computation failed.
    #[error(transparent)]
    SafetyAnalysis(#[from] SafetyError),
    /// Transit trajectory has insufficient sampling density for reliable e/i monitoring.
    #[error("{total_samples} total samples < {required_per_orbit} required per orbit")]
    InsufficientSampling {
        /// Total samples in the provided trajectory.
        total_samples: u32,
        /// Required minimum samples per orbital period.
        required_per_orbit: u32,
    },
    /// The smallest ROE at a position could not be computed.
    #[error(transparent)]
    Position(#[from] RicError),
    /// Propagation over the coast failed.
    #[error(transparent)]
    Propagation(#[from] PropagationError),
    /// Kepler equation or derived-quantity failure (period, mean motion).
    #[error(transparent)]
    KeplerFailure(#[from] KeplerError),
}
