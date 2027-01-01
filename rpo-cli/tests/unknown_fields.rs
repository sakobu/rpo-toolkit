//! A field the CLI does not know is an error, so that a misspelled `safety`
//! block cannot silently skip the safety analysis.

use std::path::Path;
use std::process::{Command, Output};

use serde_json::{json, Value};

fn example(name: &str) -> Value {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("examples")
        .join(name);
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn run(command: &[&str], case: &str, input: &Value) -> Output {
    let path = std::env::temp_dir().join(format!("rpo-cli-{case}-{}.json", std::process::id()));
    std::fs::write(&path, input.to_string()).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_rpo-cli"))
        .args(command)
        .arg("--input")
        .arg(&path)
        .output()
        .unwrap();
    std::fs::remove_file(&path).unwrap();
    output
}

#[test]
fn mission_names_every_unknown_field() {
    let mut input = example("mission.json");
    let safety = input["config"]["safety"].take();
    input["config"] = json!({ "saftey": safety });
    input["lambert_tof"] = json!(3600.0);
    input["waypoints"][1]["tof"] = json!(4200.0);
    input["perch"]["v_bar"]["offset"] = json!(1.0);

    let output = run(&["mission"], "unknown-mission", &input);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(output.status.code(), Some(1), "stderr: {stderr}");
    for field in ["config.saftey", "lambert_tof", "waypoints[1].tof", "perch.v_bar.offset"] {
        assert!(stderr.contains(field), "{field} not in: {stderr}");
    }
}

#[test]
fn plumbing_commands_reject_unknown_fields() {
    let cases: [(&[&str], &str); 5] = [
        (&["classify"], "classify.json"),
        (&["transfer"], "transfer.json"),
        (&["convert", "--to", "mean"], "convert.json"),
        (&["propagate"], "propagate.json"),
        (&["roe"], "roe.json"),
    ];
    for (command, file) in cases {
        let case = format!("unknown-{}", command[0]);
        let valid = example(file);
        let output = run(command, &case, &valid);
        assert!(output.status.success(), "{file}: {output:?}");

        let mut misspelled = valid;
        misspelled["proximty"] = json!({});
        let output = run(command, &case, &misspelled);
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert_eq!(output.status.code(), Some(1), "{file}: {stderr}");
        assert!(stderr.contains("proximty"), "{file}: {stderr}");
    }
}

/// `classify` and `roe` read part of a mission file, which must be free of
/// unknown fields as a whole.
#[test]
fn commands_that_read_part_of_a_mission_accept_a_mission_file() {
    for command in ["classify", "roe"] {
        let case = format!("mission-{command}");
        let valid = example("mission.json");
        let output = run(&[command], &case, &valid);
        assert!(output.status.success(), "{command}: {output:?}");

        let mut misspelled = valid;
        misspelled["proximty"] = misspelled["proximity"].take();
        misspelled.as_object_mut().unwrap().remove("proximity");
        let output = run(&[command], &case, &misspelled);
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert_eq!(output.status.code(), Some(1), "{command}: {stderr}");
        assert!(stderr.trim_end().ends_with(": proximty"), "{command}: {stderr}");
    }
}
