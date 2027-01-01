//! Plumbing: compute ROE between chief and deputy states (JSON only).

use std::path::Path;

use serde::{Deserialize, Serialize};

use rpo_core::elements::{compute_roe, state_to_mean};
use rpo_core::types::StateVector;

use crate::error::CliError;
use crate::input::load_json_or_mission;
use crate::output::io::print_json;

#[derive(Deserialize, Serialize)]
struct RoeInput {
    chief: StateVector,
    deputy: StateVector,
}

/// Compute ROE between two states and print JSON.
pub fn run(input_path: &Path) -> Result<(), CliError> {
    let input: RoeInput = load_json_or_mission(
        input_path,
        Some("roe expects { chief, deputy }; see examples/roe.json"),
    )?;
    let chief_mean = state_to_mean(&input.chief)?;
    let deputy_mean = state_to_mean(&input.deputy)?;
    let roe = compute_roe(&chief_mean, &deputy_mean)?;
    print_json(&roe)
}
