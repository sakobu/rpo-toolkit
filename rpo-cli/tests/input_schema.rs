//! Keeps `docs/schema/pipeline-input.schema.json` in step with [`PipelineInput`].
//!
//! Starting from an input with every field set, each test compares what the
//! schema accepts with what the parser accepts.

use std::path::{Path, PathBuf};

use boon::{Compiler, Schemas};
use rpo_core::pipeline::PipelineInput;
use serde_json::{json, Value};

fn repo_root() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap()
}

fn load(path: &str) -> Value {
    let path: PathBuf = repo_root().join(path);
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// Returns a check that says whether the published schema accepts an input.
fn schema_check() -> impl Fn(&Value) -> bool {
    const URL: &str = "https://example.com/pipeline-input.schema.json";
    let mut compiler = Compiler::new();
    compiler
        .add_resource(URL, load("docs/schema/pipeline-input.schema.json"))
        .unwrap();
    let mut schemas = Schemas::new();
    let index = compiler.compile(URL, &mut schemas).unwrap();
    move |input| schemas.validate(input, index).is_ok()
}

fn parser_accepts(input: &Value) -> bool {
    serde_json::from_value::<PipelineInput>(input.clone()).is_ok()
}

/// An input with every field set, so that no field escapes the comparison.
fn full_input() -> Value {
    let sigma = json!({ "gaussian": { "sigma": 0.1 } });
    let half_width = json!({ "uniform": { "half_width": 0.1 } });
    let mut input = load("examples/mc.json");
    input["config"]["targeting"] = json!({
        "max_iterations": 100, "position_tol_km": 1e-6, "initial_damping": 1.0,
        "dv_cap_km_s": 1.0, "trajectory_steps": 200,
    });
    input["config"]["tof"] = json!({
        "min_periods": 0.5, "max_periods": 3.0, "steps_per_period": 24, "num_candidates": 40, "tol_s": 1.0,
    });
    input["waypoints"][0]["cola"] = json!({ "target_distance_km": 0.1, "max_dv_km_s": 0.01 });
    input["lambert_config"] = json!({ "direction": "auto", "revolutions": 0 });
    let rates = json!({
        "da_dot": 0.0, "dlambda_dot": 0.0, "dex_dot": 0.0,
        "dey_dot": 0.0, "dix_dot": 0.0, "diy_dot": 0.0,
    });
    input["propagator"] = json!({ "j2_drag": { "drag": {
        "mean": rates, "harmonics": [{ "cos": rates, "sin": rates }],
    } } });
    input["safety_requirements"] = json!({
        "min_separation_km": 0.1, "coast_s": 86400.0, "alignment": "parallel",
    });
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
    input
}

/// JSON pointers to every object field below `value`.
fn field_pointers(value: &Value, prefix: &str) -> Vec<String> {
    match value {
        Value::Object(map) => map
            .iter()
            .flat_map(|(key, child)| {
                let pointer = format!("{prefix}/{key}");
                let below = field_pointers(child, &pointer);
                std::iter::once(pointer).chain(below)
            })
            .collect(),
        Value::Array(items) => items
            .iter()
            .enumerate()
            .flat_map(|(i, child)| field_pointers(child, &format!("{prefix}/{i}")))
            .collect(),
        _ => Vec::new(),
    }
}

fn without(input: &Value, pointer: &str) -> Value {
    let (parent, key) = pointer.rsplit_once('/').unwrap();
    let mut edited = input.clone();
    edited
        .pointer_mut(parent)
        .and_then(Value::as_object_mut)
        .unwrap()
        .remove(key);
    edited
}

fn with_null(input: &Value, pointer: &str) -> Value {
    let mut edited = input.clone();
    *edited.pointer_mut(pointer).unwrap() = Value::Null;
    edited
}

#[test]
fn examples_match_the_schema() {
    let schema_accepts = schema_check();
    let demos = ["rendezvous", "keep-out", "drag", "reconfiguration"]
        .map(|name| format!("rpo-app/public/missions/{name}.json"));
    let examples = ["mission", "validate", "mc"].map(|name| format!("examples/{name}.json"));
    for path in examples.iter().chain(&demos) {
        let input = load(path);
        assert!(schema_accepts(&input), "{path}");
        assert!(parser_accepts(&input), "{path}");
    }
}

/// The schema forbids unknown fields, so a field added to the Rust types and
/// not to the schema fails here.
#[test]
fn schema_knows_every_field_the_engine_writes() {
    let schema_accepts = schema_check();
    let minimal = json!({
        "chief": load("examples/mission.json")["chief"],
        "deputy": load("examples/mission.json")["deputy"],
        "waypoints": [{ "position_ric_km": [0.0, 1.0, 0.0] }],
    });
    for input in [minimal, full_input()] {
        let parsed: PipelineInput = serde_json::from_value(input).unwrap();
        let written = serde_json::to_value(&parsed).unwrap();
        assert!(schema_accepts(&written), "rejected: {written:#}");
    }
}

/// Every field is optional, nullable or required in the schema exactly when it
/// is for the parser.
#[test]
fn schema_and_parser_agree_on_optional_fields() {
    let schema_accepts = schema_check();
    let full = full_input();
    assert!(schema_accepts(&full) && parser_accepts(&full));

    let disagreements: Vec<String> = field_pointers(&full, "")
        .iter()
        .flat_map(|pointer| {
            [
                (format!("without {pointer}"), without(&full, pointer)),
                (format!("null {pointer}"), with_null(&full, pointer)),
            ]
        })
        .filter(|(_, input)| schema_accepts(input) != parser_accepts(input))
        .map(|(edit, _)| edit)
        .collect();
    assert!(disagreements.is_empty(), "{disagreements:#?}");
}

/// The defaults in the schema are the ones the parser fills in.
#[test]
fn schema_defaults_match_the_parser() {
    let schema = load("docs/schema/pipeline-input.schema.json");
    let mission = load("examples/mission.json");
    let parsed: PipelineInput = serde_json::from_value(json!({
        "chief": mission["chief"],
        "deputy": mission["deputy"],
        "waypoints": mission["waypoints"],
    }))
    .unwrap();
    let written = serde_json::to_value(&parsed).unwrap();

    let defaults_in = |properties: &Value, values: &Value| -> usize {
        properties
            .as_object()
            .unwrap()
            .iter()
            .filter_map(|(name, property)| Some((name, property.get("default")?)))
            .inspect(|(name, default)| assert_eq!(*default, &values[name.as_str()], "{name}"))
            .count()
    };
    let top_level = defaults_in(&schema["properties"], &written);
    let config = defaults_in(
        &schema["$defs"]["MissionConfig"]["properties"],
        &written["config"],
    );
    assert!(top_level > 0 && config > 0, "no defaults were compared");
}
