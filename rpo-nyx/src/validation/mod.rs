//! Full-physics validation via nyx-space: trajectory comparison, statistics, and eclipse cross-check.

mod eclipse;
mod errors;
mod statistics;
#[cfg(test)]
mod test_scenario;
mod trajectory;
mod transfer;

pub use errors::ValidationError;
pub use trajectory::{
    validate_mission_nyx, ValidationConfig, ValidationPipelineCtx,
};
pub use transfer::TransferLeg;
