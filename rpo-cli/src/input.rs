//! Input loading helpers.

use std::path::Path;

use rpo_core::pipeline::PipelineInput;
use serde::de::DeserializeOwned;
use serde::Serialize;
use serde_json::Value;

use crate::error::CliError;

/// Load and parse a JSON file into the given type.
///
/// When `hint` is `Some`, prints the hint to stderr on parse failure
/// to guide users toward the expected input schema.
///
/// # Errors
///
/// Returns [`CliError::Io`] if the file cannot be read, [`CliError::Json`] if
/// the JSON is malformed, or [`CliError::UnknownFields`] if it has fields that
/// the type does not.
pub fn load_json<T: DeserializeOwned + Serialize>(
    path: &Path,
    hint: Option<&str>,
) -> Result<T, CliError> {
    let contents = std::fs::read_to_string(path).map_err(|e| CliError::io(path, e))?;
    parse_strict(&contents, path).inspect_err(|_| print_hint(hint))
}

/// Like [`load_json`], for commands that need only part of a mission: a complete
/// mission file is accepted too, and its other fields are left unused.
///
/// # Errors
///
/// As [`load_json`]. The fields of a mission file are checked against
/// [`PipelineInput`].
pub fn load_json_or_mission<T: DeserializeOwned + Serialize>(
    path: &Path,
    hint: Option<&str>,
) -> Result<T, CliError> {
    let contents = std::fs::read_to_string(path).map_err(|e| CliError::io(path, e))?;
    parse_part_of_mission(&contents, path).inspect_err(|_| print_hint(hint))
}

fn print_hint(hint: Option<&str>) {
    if let Some(hint) = hint {
        eprintln!("hint: {hint}");
    }
}

fn parse_part_of_mission<T: DeserializeOwned + Serialize>(
    contents: &str,
    path: &Path,
) -> Result<T, CliError> {
    match parse_strict(contents, path) {
        Err(unknown @ CliError::UnknownFields { .. }) => {
            match parse_strict::<PipelineInput>(contents, path) {
                Ok(_) => serde_json::from_str(contents).map_err(|source| CliError::Json {
                    path: path.to_path_buf(),
                    source,
                }),
                Err(in_mission @ CliError::UnknownFields { .. }) => Err(in_mission),
                Err(_) => Err(unknown),
            }
        }
        result => result,
    }
}

/// Parse JSON and reject fields that the type does not have.
///
/// Serde cannot do this itself: `deny_unknown_fields` does not work with the
/// flattened [`PipelineInput`]. Instead, the parsed value is
/// written back to JSON, and a field that is missing there was not read.
///
/// # Invariants
/// - `T` must write every field it reads, under the same name. An input type
///   that skips or renames a field on output would have it reported as unknown.
fn parse_strict<T: DeserializeOwned + Serialize>(contents: &str, path: &Path) -> Result<T, CliError> {
    let json_error = |source| CliError::Json {
        path: path.to_path_buf(),
        source,
    };
    let parsed: T = serde_json::from_str(contents).map_err(json_error)?;
    let given: Value = serde_json::from_str(contents).map_err(json_error)?;
    let read = serde_json::to_value(&parsed).map_err(CliError::Serialize)?;

    let fields = unknown_fields(&given, &read, "");
    if fields.is_empty() {
        Ok(parsed)
    } else {
        Err(CliError::UnknownFields {
            path: path.to_path_buf(),
            fields,
        })
    }
}

/// Paths of the object fields in `given` that `read` does not have, such as
/// `config.saftey` or `waypoints[1].tof`.
fn unknown_fields(given: &Value, read: &Value, prefix: &str) -> Vec<String> {
    match (given, read) {
        (Value::Object(given), Value::Object(read)) => given
            .iter()
            .flat_map(|(name, value)| {
                let field = if prefix.is_empty() {
                    name.clone()
                } else {
                    format!("{prefix}.{name}")
                };
                match read.get(name) {
                    Some(read) => unknown_fields(value, read, &field),
                    None => vec![field],
                }
            })
            .collect(),
        (Value::Array(given), Value::Array(read)) => given
            .iter()
            .zip(read)
            .enumerate()
            .flat_map(|(i, (given, read))| unknown_fields(given, read, &format!("{prefix}[{i}]")))
            .collect(),
        _ => Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// Every field of the input types must pass the check, or a valid file
    /// would be rejected.
    #[test]
    fn accepts_an_input_with_every_field_set() {
        let sigma = json!({ "gaussian": { "sigma": 0.1 } });
        let half_width = json!({ "uniform": { "half_width": 0.1 } });
        let mut input: Value =
            serde_json::from_str(include_str!("../../examples/mc.json")).unwrap();
        input["config"]["targeting"] = json!({
            "max_iterations": 100, "position_tol_km": 1e-6, "initial_damping": 1.0,
            "dv_cap_km_s": 1.0, "trajectory_steps": 200,
        });
        input["config"]["tof"] = json!({
            "min_periods": 0.5, "max_periods": 3.0, "steps_per_period": 24, "num_candidates": 40, "tol_s": 1.0,
        });
        input["lambert_config"] = json!({ "direction": "auto", "revolutions": 0 });
        let rates = json!({
            "da_dot": 0.0, "dlambda_dot": 0.0, "dex_dot": 0.0,
            "dey_dot": 0.0, "dix_dot": 0.0, "diy_dot": 0.0,
        });
        input["propagator"] = json!({ "j2_drag": { "drag": {
            "mean": rates, "harmonics": [{ "cos": rates, "sin": rates }],
        } } });
        input["perch"] = json!({
            "custom": { "da": 0.0, "dlambda": 1e-3, "dex": 0.0, "dey": 0.0, "dix": 0.0, "diy": 0.0 },
        });
        input["safety_requirements"] = json!({ "min_separation_km": 0.1, "alignment": "auto" });
        input["waypoints"][0]["velocity_ric_km_s"] = Value::Null;
        input["monte_carlo"]["dispersions"] = json!({
            "state": {
                "position_radial_km": sigma, "position_intrack_km": sigma,
                "position_crosstrack_km": sigma, "velocity_radial_km_s": sigma,
                "velocity_intrack_km_s": sigma, "velocity_crosstrack_km_s": half_width,
            },
            "navigation": {
                "position_radial_km": sigma, "position_intrack_km": sigma,
                "position_crosstrack_km": sigma, "velocity_radial_km_s": sigma,
                "velocity_intrack_km_s": sigma, "velocity_crosstrack_km_s": half_width,
            },
            "maneuver": { "magnitude_sigma": 0.01, "pointing_sigma_rad": 0.01 },
            "spacecraft": { "coeff_drag": sigma, "drag_area_m2": sigma, "dry_mass_kg": half_width },
        });

        let result = parse_strict::<PipelineInput>(&input.to_string(), Path::new("full.json"));
        assert!(result.is_ok(), "{:?}", result.err());
    }
}
