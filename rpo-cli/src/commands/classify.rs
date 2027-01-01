//! Plumbing: classify chief/deputy separation (JSON only).

use std::path::Path;

use serde::{Deserialize, Serialize};

use rpo_core::mission::{classify_separation, ProximityConfig};
use rpo_core::types::StateVector;

use crate::error::CliError;
use crate::input::load_json_or_mission;
use crate::output::io::print_json;

#[derive(Deserialize, Serialize)]
struct ClassifyInput {
    chief: StateVector,
    deputy: StateVector,
    #[serde(default)]
    proximity: ProximityConfig,
}

/// Classify separation and print JSON result.
pub fn run(input_path: &Path) -> Result<(), CliError> {
    let input: ClassifyInput = load_json_or_mission(
        input_path,
        Some("classify expects { chief, deputy, proximity? }; see examples/classify.json"),
    )?;
    let phase = classify_separation(&input.chief, &input.deputy, &input.proximity)?;
    print_json(&phase)
}
