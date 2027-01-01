//! Mission-level eclipse orchestration error type.

use crate::elements::{ConversionError, DcmError, EclipseGeometryError};
use crate::propagation::propagator::PropagationError;

/// Errors from [`super::compute_mission_eclipse`] — orchestration-level
/// failures that aggregate per-point geometry errors, propagation errors and the
/// case of a mission without legs.
#[derive(Debug, Clone, thiserror::Error)]
pub enum MissionEclipseError {
    /// Per-point eclipse geometry computation failed.
    #[error(transparent)]
    Geometry(#[from] EclipseGeometryError),
    /// The plan could not be evaluated between trajectory points.
    #[error(transparent)]
    Propagation(#[from] PropagationError),
    /// The mission has no legs, so there is no path to search.
    #[error("mission has no legs")]
    NoLegs,
}

// Transitive tunnels through EclipseGeometryError — hand-rolled because
// thiserror's #[from] only synthesizes one-hop conversions.
impl From<ConversionError> for MissionEclipseError {
    fn from(e: ConversionError) -> Self {
        Self::Geometry(EclipseGeometryError::Conversion(e))
    }
}

impl From<DcmError> for MissionEclipseError {
    fn from(e: DcmError) -> Self {
        Self::Geometry(EclipseGeometryError::Dcm(e))
    }
}
