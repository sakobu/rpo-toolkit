//! Server-side pipeline: nyx-dependent mission orchestration.
//!
//! Most of the pipeline (Lambert + classification + perch geometry +
//! perch design + arc densification) is now WASM-eligible and lives in
//! [`rpo_core::pipeline`]. This module keeps only the error type of the parts
//! that require full physics.
//!
//! ## Re-exports for backwards compatibility
//!
//! `compute_transfer`, `execute_mission`, and `plan_mission` are re-exported
//! from `rpo_core::pipeline` so existing callers (`rpo-cli`, `rpo-api`)
//! continue compiling without import retargeting; the actual implementations
//! live in `rpo_core` and run on the in-tree Izzo solver.

pub mod errors;

pub use errors::PipelineError;

pub use rpo_core::pipeline::{compute_transfer, execute_mission, plan_mission};
