//! Full-physics validation orchestrator: per-leg comparison and mission-level
//! pipeline assembly.

mod leg;
mod pipeline;

pub use pipeline::{validate_mission_nyx, ValidationConfig, ValidationPipelineCtx};

