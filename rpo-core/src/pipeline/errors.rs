//! Unified pipeline error type.
//!
//! Wraps all rpo-core error types that can occur during pipeline execution
//! into a single enum with `From` impls for ergonomic `?` propagation.

use crate::elements::eci_ric_dcm::DcmError;
use crate::elements::keplerian_conversions::ConversionError;
use crate::mission::errors::MissionError;
use crate::mission::formation::FormationDesignError;
use crate::mission::free_drift::FreeDriftError;
use crate::pipeline::transfer::ArcDensificationError;
use crate::propagation::covariance::CovarianceError;
use crate::propagation::propagator::PropagationError;

/// A safety check of a planned mission that could not be completed.
///
/// `leg_index` counts from zero, the messages count legs from one.
#[derive(Debug, Clone, thiserror::Error)]
pub enum SafetyAnalysisError {
    /// Safety of the path that is flown if the departure burn is skipped.
    #[error("free-drift analysis of leg {} failed: {source}", leg_index + 1)]
    FreeDrift {
        /// Leg whose departure burn is skipped.
        leg_index: usize,
        /// Why the analysis failed.
        source: FreeDriftError,
    },
    /// Closest approaches of the planned path.
    #[error("closest approach search on leg {} failed: {source}", leg_index + 1)]
    ClosestApproach {
        /// Leg that was searched.
        leg_index: usize,
        /// Why the search failed.
        source: PropagationError,
    },
    /// Closest approaches of the path that is flown if the departure burn is skipped.
    #[error("free-drift closest approach search on leg {} failed: {source}", leg_index + 1)]
    FreeDriftClosestApproach {
        /// Leg whose departure burn is skipped.
        leg_index: usize,
        /// Why the search failed.
        source: PropagationError,
    },
}

/// Unified error type for pipeline operations.
///
/// Lambert solver errors flow through [`MissionError::Lambert`] (auto-`#[from]`)
/// rather than appearing here directly — every pipeline call site routes Lambert
/// failures through the mission planner.
#[derive(Debug, thiserror::Error)]
pub enum PipelineError {
    /// Mission planning error (classification, targeting, waypoints, Lambert).
    #[error(transparent)]
    Mission(#[from] MissionError),
    /// Propagation error (STM, Keplerian).
    #[error(transparent)]
    Propagation(#[from] PropagationError),
    /// Covariance propagation error.
    #[error(transparent)]
    Covariance(#[from] CovarianceError),
    /// Lambert visualization-arc densification error.
    #[error(transparent)]
    ArcDensification(#[from] ArcDensificationError),
    /// Formation-design / perch-enrichment error.
    #[error(transparent)]
    FormationDesign(#[from] FormationDesignError),
    /// The chief state at transfer arrival defines no RIC frame.
    #[error(transparent)]
    Frame(#[from] DcmError),
    /// A required field is missing for the requested operation.
    #[error("{field} required for {context}")]
    MissingField {
        /// Name of the missing field.
        field: &'static str,
        /// Operation that requires this field.
        context: &'static str,
    },
    /// Trajectory data is empty when a non-empty trajectory was expected.
    #[error("empty chief trajectory")]
    EmptyTrajectory,
}

// Transitive tunnel: ConversionError → MissionError::Conversion → PipelineError::Mission.
// Hand-rolled because thiserror's #[from] only synthesizes one-hop conversions.
impl From<ConversionError> for PipelineError {
    fn from(e: ConversionError) -> Self {
        Self::Mission(MissionError::Conversion(e))
    }
}
