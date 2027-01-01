//! Plumbing: propagate ROE state via STM (JSON only).

use std::path::Path;

use serde::{Deserialize, Serialize};

use rpo_core::pipeline::{to_propagation_model, PropagatorChoice};
use rpo_core::types::{DepartureState, MeanElements, QuasiNonsingularROE};

use crate::error::CliError;
use crate::input::load_json;
use crate::output::io::print_json;

/// Epoch string that we parse manually since `epoch_serde` is `pub(crate)`.
#[derive(Deserialize, Serialize)]
struct PropagateInput {
    roe: QuasiNonsingularROE,
    chief_mean: MeanElements,
    epoch: String,
    dt_s: f64,
    #[serde(default)]
    propagator: PropagatorChoice,
}

/// Propagate a ROE state and print JSON result.
pub fn run(input_path: &Path) -> Result<(), CliError> {
    let input: PropagateInput = load_json(
        input_path,
        Some("propagate expects { roe, chief_mean, epoch, dt_s, propagator? }; see examples/propagate.json"),
    )?;
    let epoch = hifitime::Epoch::from_gregorian_str(&input.epoch).map_err(|e| {
        CliError::EpochParse {
            input: input.epoch.clone(),
            detail: e.to_string(),
        }
    })?;
    let model = to_propagation_model(&input.propagator);
    let departure = DepartureState {
        roe: input.roe,
        chief: input.chief_mean,
        epoch,
    };
    let result = model.propagate(&departure.roe, &departure.chief, departure.epoch, input.dt_s)?;
    print_json(&result)
}
