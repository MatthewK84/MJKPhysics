//! `mjk trace` (#33): one row for each tick, whose fingerprints and fields are the run log's, to a
//! file or standard output, and the exit code of each failure.

use std::io;
use std::path::PathBuf;
use std::process::{Command, Output};

use mjk_sim::snapshot::LEN;
use mjk_sim::telemetry::TELEMETRY_LEN;

const HOVER: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/hover.toml");
/// Bytes in a row: a fingerprint, the snapshot and the telemetry.
const ROW: usize = 8 * (1 + LEN + TELEMETRY_LEN);

fn mjk(args: &[&str]) -> io::Result<Output> {
    Command::new(env!("CARGO_BIN_EXE_mjk")).args(args).output()
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

/// A path of this test's own in Cargo's directory for test files.
fn temporary(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name)
}

/// The 64-bit words of `bytes`.
fn words(bytes: &[u8]) -> Vec<u64> {
    let (chunks, _) = bytes.as_chunks::<8>();
    chunks
        .iter()
        .map(|word| u64::from_le_bytes(*word))
        .collect()
}

#[test]
fn a_trace_holds_every_tick_and_agrees_with_the_run_log() {
    let traced = mjk(&["trace", HOVER, "-"]).expect("runs");
    assert!(traced.status.success(), "{}", text(&traced.stderr));
    assert_eq!(traced.stdout.len(), 30_001 * ROW);
    let run = mjk(&["run", HOVER, "--log", "-"]).expect("runs");
    let log: serde_json::Value = serde_json::from_slice(&run.stdout).expect("JSON");
    let rows: Vec<Vec<u64>> = traced.stdout.chunks(ROW).map(words).collect();

    let checkpoints = log["checkpoints"].as_array().expect("an array");
    assert_eq!(checkpoints.len(), 31);
    for (row, point) in rows.iter().step_by(1000).zip(checkpoints) {
        let hash = row.first().map(|hash| format!("{hash:016x}"));
        assert_eq!(hash.as_deref(), point["hash"].as_str());
    }
    let channels = log["channels"].as_array().expect("an array");
    assert_eq!(channels.len(), 14);
    for (place, channel) in channels.iter().enumerate() {
        let logged: Vec<Option<u64>> = channel["values"]
            .as_array()
            .expect("an array")
            .iter()
            .map(|value| value.as_f64().map(f64::to_bits))
            .collect();
        let here: Vec<Option<u64>> = rows
            .iter()
            .step_by(10)
            .map(|row| row.get(1 + place).copied())
            .collect();
        assert_eq!(here, logged, "{}", channel["name"]);
    }
}

#[test]
fn a_trace_goes_to_a_file() {
    let path = temporary("hover.trace");
    let path = path.to_str().expect("a path in UTF-8");
    let output = mjk(&["trace", HOVER, path]).expect("runs");
    assert!(output.status.success(), "{}", text(&output.stderr));
    assert_eq!(output.stdout, b"");
    let written = std::fs::read(path).expect("written");
    assert_eq!(written, mjk(&["trace", HOVER, "-"]).expect("runs").stdout);
}

#[test]
fn a_wrong_command_line_or_file_has_its_exit_code() {
    for args in [
        &["trace"][..],
        &["trace", HOVER],
        &["trace", HOVER, "-", "x"],
    ] {
        let output = mjk(args).expect("runs");
        assert_eq!(output.status.code(), Some(2), "{args:?}");
        assert!(text(&output.stderr).starts_with("error: name a scenario file, then"));
    }
    let missing = mjk(&["trace", "no-such-scenario.toml", "-"]).expect("runs");
    assert_eq!(missing.status.code(), Some(5));
    let airframe = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../airframes/example-quadrotor.toml"
    );
    let wrong_kind = mjk(&["trace", airframe, "-"]).expect("runs");
    assert_eq!(wrong_kind.status.code(), Some(3));
    let unwritable = mjk(&["trace", HOVER, "no-such-directory/trace"]).expect("runs");
    assert_eq!(unwritable.status.code(), Some(5));
}
