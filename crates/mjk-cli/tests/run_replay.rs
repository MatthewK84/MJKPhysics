//! `mjk run` and `mjk replay` (#17, #28): a recorded run, of the reference scenario or of a
//! scenario file, replays to the bit, through files or the standard streams; a changed record
//! diverges at the tick it affects; a scenario's failed assertion exits with code 1; and every
//! failure exits with its documented code and a message naming what is wrong.

use std::io::{self, Write};
use std::path::PathBuf;
use std::process::{self, Command, Output, Stdio};
use std::{env, fs};

use mjk_math::Xoshiro256StarStar;
use serde_json::Value;

fn mjk(args: &[&str]) -> io::Result<Output> {
    Command::new(env!("CARGO_BIN_EXE_mjk")).args(args).output()
}

/// Runs `mjk` with `input` on standard input.
fn mjk_reading(args: &[&str], input: &[u8]) -> io::Result<Output> {
    let mut child = Command::new(env!("CARGO_BIN_EXE_mjk"))
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()?;
    if let Some(mut stdin) = child.stdin.take() {
        stdin.write_all(input)?;
    }
    child.wait_with_output()
}

/// An empty scratch directory for one test.
fn scratch(test: &str) -> io::Result<PathBuf> {
    let dir = env::temp_dir().join(format!("mjk-run-{}-{test}", process::id()));
    if dir.exists() {
        fs::remove_dir_all(&dir)?;
    }
    fs::create_dir_all(&dir)?;
    Ok(dir)
}

/// The reference run's log, as `mjk run reference --log -` writes it.
fn reference_log() -> Vec<u8> {
    mjk(&["run", "reference", "--log", "-"])
        .map(|output| output.stdout)
        .unwrap_or_default()
}

/// The reference log with `change` applied to its JSON.
fn changed_log(change: impl FnOnce(&mut Value)) -> Vec<u8> {
    let mut log: Value = serde_json::from_slice(&reference_log()).unwrap_or(Value::Null);
    change(&mut log);
    serde_json::to_vec(&log).unwrap_or_default()
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

#[test]
fn a_run_written_to_files_replays_to_the_bit() {
    let dir = scratch("files").expect("a scratch directory");
    let (log, csv) = (dir.join("run.json"), dir.join("run.csv"));
    let run = mjk(&[
        "run",
        "reference",
        "--log",
        &log.to_string_lossy(),
        "--csv",
        &csv.to_string_lossy(),
    ])
    .expect("runs");
    assert!(run.status.success(), "{run:?}");
    assert_eq!(
        text(&run.stdout),
        "reference run, seed 14: 10000 ticks at 1000 Hz, 20 inputs, 11 checkpoints, final \
         fingerprint ba6762fb8571ca0f\n"
    );
    let replay = mjk(&["replay", &log.to_string_lossy()]).expect("runs");
    assert!(replay.status.success(), "{replay:?}");
    assert_eq!(
        text(&replay.stdout),
        "replay matches its record: 10000 ticks, 11 checkpoints and 14014 samples, bit for bit\n"
    );
    let table = fs::read_to_string(&csv).unwrap_or_default();
    assert!(
        table.starts_with("time (s),north (m),east (m),down (m),velocity_north (m/s),"),
        "{table}"
    );
    assert_eq!(table.lines().count(), 1002);
    assert_eq!(fs::read(&log).ok(), Some(reference_log()));
    fs::remove_dir_all(dir).expect("cleaned up");
}

#[test]
fn logs_go_to_standard_output_and_replay_reads_standard_input() {
    let first = mjk(&["run", "reference", "--log", "-"]).expect("runs");
    let second = mjk(&["run", "reference", "--log", "-"]).expect("runs");
    assert!(first.status.success());
    assert_eq!(first.stdout, second.stdout, "byte-identical across runs");
    assert!(
        text(&first.stderr).starts_with("reference run, seed 14:"),
        "the summary moves aside"
    );
    let log: Value = serde_json::from_slice(&first.stdout).expect("one JSON document");
    assert_eq!(log["format_version"], 3);
    assert_eq!(
        log.get("source"),
        None,
        "only a scenario file's log carries its source"
    );
    assert_eq!(log["checkpoints"][10]["hash"], "ba6762fb8571ca0f");
    let replay = mjk_reading(&["replay", "-"], &first.stdout).expect("runs");
    assert!(replay.status.success(), "{replay:?}");
    let csv = mjk(&["run", "reference", "--csv", "-"]).expect("runs");
    assert!(text(&csv.stdout).starts_with("time (s),"));
}

#[test]
fn the_seed_changes_the_run() {
    let output = mjk(&["run", "reference", "--seed", "15"]).expect("runs");
    let summary = text(&output.stdout);
    assert!(summary.starts_with("reference run, seed 15:"), "{summary}");
    assert!(!summary.contains("ba6762fb8571ca0f"), "{summary}");
}

#[test]
fn a_changed_record_diverges_with_exit_code_1() {
    let log = changed_log(|log| {
        let command = &mut log["inputs"][1]["command"]["reference"];
        let thrust = command["thrust_n"].as_f64().unwrap_or_default();
        command["thrust_n"] = Value::from(thrust * (1.0 + 1e-9));
    });
    let replay = mjk_reading(&["replay", "-"], &log).expect("runs");
    assert_eq!(replay.status.code(), Some(1));
    let report = text(&replay.stdout);
    assert!(
        report.starts_with("replay diverged at tick 510: north was "),
        "{report}"
    );
}

#[test]
fn a_malformed_or_unsupported_record_exits_with_code_3_naming_the_field() {
    let unknown = changed_log(|log| log["inputs"][2]["tikc"] = Value::from(1));
    let version = changed_log(|log| log["format_version"] = Value::from(4));
    let old = changed_log(|log| log["format_version"] = Value::from(2));
    let mut trailing = reference_log();
    trailing.extend_from_slice(b"{}");
    let cases = [
        (
            unknown,
            "error: standard input: inputs[2].tikc: unknown field `tikc`",
        ),
        (
            version,
            "error: standard input: format_version: this build replays only 3; found 4",
        ),
        (
            old,
            "error: standard input: format_version: format version 2 is no longer replayed; \
             record the run again",
        ),
        (
            trailing,
            "error: standard input: (document): trailing characters",
        ),
        (b"[1, 2".to_vec(), "error: standard input: "),
    ];
    for (input, message) in cases {
        let replay = mjk_reading(&["replay", "-"], &input).expect("runs");
        assert_eq!(replay.status.code(), Some(3), "{message}");
        let report = text(&replay.stderr);
        assert!(report.starts_with(message), "{report}");
    }
}

#[test]
fn files_that_cannot_be_read_or_written_exit_with_code_5() {
    let dir = scratch("io").expect("a scratch directory");
    let missing = dir.join("missing.json");
    let replay = mjk(&["replay", &missing.to_string_lossy()]).expect("runs");
    assert_eq!(replay.status.code(), Some(5));
    assert!(text(&replay.stderr).starts_with("error: cannot read "));
    let blocked = dir.join("a-file");
    fs::write(&blocked, "").expect("a scratch file");
    let target = blocked.join("run.json");
    let run = mjk(&["run", "reference", "--log", &target.to_string_lossy()]).expect("runs");
    assert_eq!(run.status.code(), Some(5));
    assert!(text(&run.stderr).starts_with("error: cannot write "));
    let absent = dir.join("hover.toml");
    let unread = mjk(&["run", &absent.to_string_lossy()]).expect("runs");
    assert_eq!(unread.status.code(), Some(5));
    assert!(text(&unread.stderr).starts_with("error: cannot read "));
    fs::remove_dir_all(dir).expect("cleaned up");
}

#[test]
fn command_line_mistakes_exit_with_code_2() {
    let cases: [(&[&str], &str); 7] = [
        (
            &["run"],
            "name a scenario file, or `reference` for the built-in scenario",
        ),
        (
            &["run", "reference", "--seed", "-1"],
            "--seed takes a whole number from 0 to 18446744073709551615; found `-1`",
        ),
        (
            &["run", "reference", "--speed", "2"],
            "unknown option to run: `--speed 2`",
        ),
        (
            &["run", "reference", "--log"],
            "unknown option to run: `--log`",
        ),
        (
            &["run", "reference", "--log", "-", "--csv", "-"],
            "only one of --log, --csv and --loading can write to standard output",
        ),
        (&["replay"], "name one run log to replay"),
        (
            &["replay", "a.json", "b.json"],
            "name one run log to replay",
        ),
    ];
    for (args, message) in cases {
        let output = mjk(args).expect("runs");
        assert_eq!(output.status.code(), Some(2), "{args:?}");
        let report = text(&output.stderr);
        assert!(report.starts_with(&format!("error: {message}")), "{report}");
        assert!(report.contains("usage: mjk"), "{report}");
    }
}

#[test]
fn json_numbers_read_back_to_the_same_bits() {
    // Replay compares to the bit, so every finite double must survive JSON exactly: serde_json's
    // default float parser is not exact, which is why the CLI enables `float_roundtrip`.
    let mut random = Xoshiro256StarStar::named(17, "json");
    let edges = [
        0.0,
        -0.0,
        f64::MIN_POSITIVE,
        f64::MIN_POSITIVE / 3.0,
        5e-324,
        f64::MAX,
        f64::MIN,
        f64::EPSILON,
        0.1,
        1.0 / 3.0,
    ];
    let samples = (0..100_000)
        .map(|_| f64::from_bits(random.next_u64()))
        .filter(|value| value.is_finite())
        .chain(edges);
    for value in samples {
        let text = serde_json::to_string(&value).unwrap_or_default();
        let back: f64 = serde_json::from_str(&text).unwrap_or(f64::NAN);
        assert_eq!(back.to_bits(), value.to_bits(), "{text}");
    }
}

/// The example quadrotor, from the repository.
const AIRFRAME: &str = include_str!("../../../airframes/example-quadrotor.toml");

/// A two-second hover at 5 m on the example quadrotor in `quad.toml` beside it, pushed east
/// at one second, with `assertion` appended.
fn short_scenario(assertion: &str) -> String {
    format!(
        "schema_version = 1\n\
         kind = \"scenario\"\n\
         name = \"short\"\n\
         airframe = \"quad.toml\"\n\
         rotor_model = \"coefficients\"\n\
         duration_s = 2.0\n\
         start_m = [0.0, 0.0, -5.0]\n\
         cruise_m_s = 2.0\n\
         [[mission]]\n\
         hold = {{ duration_s = 2.0 }}\n\
         [[events]]\n\
         push = {{ time_s = 1.0, velocity_m_s = [0.0, 0.5, 0.0] }}\n\
         {assertion}"
    )
}

/// A scratch directory holding `scenario.toml` with `contents`, and the example quadrotor beside
/// it as `quad.toml`.
fn scenario_dir(test: &str, contents: &str) -> io::Result<PathBuf> {
    let dir = scratch(test)?;
    fs::write(dir.join("scenario.toml"), contents)?;
    fs::write(dir.join("quad.toml"), AIRFRAME)?;
    Ok(dir)
}

#[test]
fn a_scenario_file_flies_its_airframe_reports_its_assertions_and_replays() {
    let assertion =
        "[[assertions]]\nposition = { at_m = [0.0, 0.0, -5.0], max_m = 0.05, to_s = 1.0 }\n";
    let dir = scenario_dir("scenario", &short_scenario(assertion)).expect("a scratch directory");
    let scenario = dir.join("scenario.toml");
    let log = dir.join("run.json");
    let run = mjk(&[
        "run",
        &scenario.to_string_lossy(),
        "--log",
        &log.to_string_lossy(),
    ])
    .expect("runs");
    assert_eq!(run.status.code(), Some(0), "{}", text(&run.stderr));
    let report = text(&run.stdout);
    assert!(
        report.starts_with("short run, seed 14: 2000 ticks at 1000 Hz, 0 inputs, 3 checkpoints"),
        "{report}"
    );
    assert!(
        report.contains(
            "\npass: position within 0.05 m of (0, 0, -5) m from 0 s to 1 s: worst 0.000 m at "
        ),
        "{report}"
    );
    assert!(report.ends_with("\n1 of 1 assertions passed\n"), "{report}");
    let replay = mjk(&["replay", &log.to_string_lossy()]).expect("runs");
    assert_eq!(replay.status.code(), Some(0), "{}", text(&replay.stderr));
    assert_eq!(
        text(&replay.stdout),
        "replay matches its record: 2000 ticks, 3 checkpoints and 2814 samples, bit for bit\n"
    );
    fs::remove_dir_all(dir).expect("cleaned up");
}

/// What a scenario does to its vehicle follows the summary, one to a line.
#[test]
fn a_run_prints_its_events() {
    let fault = "[[events]]\ncell_failure = { time_s = 1.0, cells = 1 }\n\
        [[events]]\nmotor_failure = { time_s = 1.5, rotor = 0 }\n";
    let dir = scenario_dir("events", &short_scenario(fault)).expect("a scratch directory");
    let scenario = dir.join("scenario.toml");
    let run = mjk(&["run", &scenario.to_string_lossy(), "--log", "-"]).expect("runs");
    assert_eq!(run.status.code(), Some(0), "{}", text(&run.stderr));
    let report = text(&run.stderr);
    let lines: Vec<&str> = report
        .lines()
        .filter(|line| line.starts_with("event: "))
        .collect();
    assert_eq!(
        lines
            .iter()
            .rev()
            .take(2)
            .rev()
            .copied()
            .collect::<Vec<&str>>(),
        [
            "event: 1.000 s: 1 of the battery's cells fail",
            "event: 1.500 s: the motor of rotor 0 fails",
        ]
    );
    let replay = mjk_reading(&["replay", "-"], &run.stdout).expect("runs");
    assert_eq!(replay.status.code(), Some(0), "{}", text(&replay.stderr));
    fs::remove_dir_all(dir).expect("cleaned up");
}

/// A fault in a part that the airframe lacks is the scenario's error.
#[test]
fn a_fault_in_a_part_that_is_not_there_is_an_input_error() {
    let fault = "[[events]]\nmotor_failure = { time_s = 1.5, rotor = 4 }\n";
    let dir = scenario_dir("no-part", &short_scenario(fault)).expect("a scratch directory");
    let scenario = dir.join("scenario.toml");
    let run = mjk(&["run", &scenario.to_string_lossy()]).expect("runs");
    assert_eq!(run.status.code(), Some(3), "{}", text(&run.stderr));
    assert!(text(&run.stderr).contains("there is no rotor 4"));
    fs::remove_dir_all(dir).expect("cleaned up");
}

/// The crashes of a run follow its summary, one to a line, and its log holds them; a replay of that
/// matches.
#[test]
fn a_run_prints_and_logs_its_crashes() {
    let wall = "[[obstacles]]\nbuilding = { name = \"wall\", foot_m = [0.0, 1.0, 0.0], size_m = [9.0, 1.0, 9.0] }\n";
    let hard = short_scenario(wall).replace("[0.0, 0.5, 0.0]", "[0.0, 4.0, 0.0]");
    let dir = scenario_dir("crash", &hard).expect("a scratch directory");
    let scenario = dir.join("scenario.toml");
    let run = mjk(&["run", &scenario.to_string_lossy(), "--log", "-"]).expect("runs");
    assert_eq!(run.status.code(), Some(0), "{}", text(&run.stderr));
    let log: Value = serde_json::from_slice(&run.stdout).unwrap_or(Value::Null);
    let logged = log["crashes"].as_array().expect("crashes");
    let report = text(&run.stderr);
    let lines: Vec<&str> = report
        .lines()
        .filter(|line| line.starts_with("crash: "))
        .collect();
    assert_eq!(lines.len(), logged.len());
    let first = logged.first().expect("a crash");
    assert_eq!(
        (&first["kind"], &first["against"]),
        (&"strike".into(), &"wall".into())
    );
    let part = first["part"].as_str().expect("a name");
    assert!(
        lines[0].contains(&format!("{part} struck wall: ")),
        "{}",
        lines[0]
    );
    assert!(
        logged.iter().any(|own| own.get("against").is_none()),
        "a loss"
    );
    let replay = mjk_reading(&["replay", "-"], &run.stdout).expect("runs");
    assert_eq!(replay.status.code(), Some(0), "{}", text(&replay.stderr));
    fs::remove_dir_all(dir).expect("cleaned up");
}

#[test]
fn a_failed_assertion_exits_with_code_1_after_writing_the_log() {
    let assertion = "[[assertions]]\nposition = { at_m = [0.0, 0.0, -5.0], max_m = 0.05 }\n";
    let dir = scenario_dir("failed", &short_scenario(assertion)).expect("a scratch directory");
    let scenario = dir.join("scenario.toml");
    let run = mjk(&["run", &scenario.to_string_lossy(), "--log", "-"]).expect("runs");
    assert_eq!(run.status.code(), Some(1));
    let report = text(&run.stderr);
    assert!(
        report.contains("\nFAIL: position within 0.05 m of (0, 0, -5) m from 0 s to 2 s: worst "),
        "{report}"
    );
    assert!(report.ends_with("\n0 of 1 assertions passed\n"), "{report}");
    let log: Value = serde_json::from_slice(&run.stdout).unwrap_or(Value::Null);
    assert_eq!(log["scenario"], Value::from("short"));
    assert_eq!(log["source"]["airframe_text"], Value::from(AIRFRAME));
    fs::remove_dir_all(dir).expect("cleaned up");
}

#[test]
fn the_seed_option_replaces_the_scenarios_seed() {
    let seeded = short_scenario("").replacen("duration_s = 2.0", "seed = 3\nduration_s = 2.0", 1);
    let dir = scenario_dir("seed", &seeded).expect("a scratch directory");
    let scenario = dir.join("scenario.toml");
    let own = mjk(&["run", &scenario.to_string_lossy()]).expect("runs");
    assert!(
        text(&own.stdout).starts_with("short run, seed 3:"),
        "{}",
        text(&own.stderr)
    );
    let run = mjk(&[
        "run",
        &scenario.to_string_lossy(),
        "--seed",
        "99",
        "--log",
        "-",
    ])
    .expect("runs");
    assert!(text(&run.stderr).starts_with("short run, seed 99:"));
    let replay = mjk_reading(&["replay", "-"], &run.stdout).expect("runs");
    assert_eq!(replay.status.code(), Some(0), "{}", text(&replay.stderr));
    fs::remove_dir_all(dir).expect("cleaned up");
}

#[test]
fn a_scenario_read_from_standard_input_finds_its_airframe_from_the_working_directory() {
    let dir = scenario_dir("stdin", &short_scenario("")).expect("a scratch directory");
    let mut child = Command::new(env!("CARGO_BIN_EXE_mjk"))
        .args(["run", "-"])
        .current_dir(&dir)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("runs");
    if let Some(mut stdin) = child.stdin.take() {
        stdin
            .write_all(short_scenario("").as_bytes())
            .expect("written");
    }
    let run = child.wait_with_output().expect("runs");
    assert_eq!(run.status.code(), Some(0), "{}", text(&run.stderr));
    assert!(text(&run.stdout).starts_with("short run, seed 14:"));
    fs::remove_dir_all(dir).expect("cleaned up");
}

#[test]
fn scenario_file_failures_exit_with_their_codes() {
    let dir = scratch("scenario-failures").expect("a scratch directory");
    let malformed = dir.join("malformed.toml");
    fs::write(
        &malformed,
        short_scenario("").replace("duration_s = 2.0", "duration_s = 0.0"),
    )
    .expect("written");
    let refused = mjk(&["run", &malformed.to_string_lossy()]).expect("runs");
    assert_eq!(refused.status.code(), Some(3));
    let refusal = text(&refused.stderr);
    assert!(
        refusal.contains("malformed.toml: duration_s: must be more than 0 s"),
        "{refusal}"
    );
    let orphan = dir.join("orphan.toml");
    fs::write(&orphan, short_scenario("")).expect("written");
    let unread = mjk(&["run", &orphan.to_string_lossy()]).expect("runs");
    assert_eq!(unread.status.code(), Some(5));
    let missing = text(&unread.stderr);
    assert!(missing.starts_with("error: cannot read "), "{missing}");
    assert!(missing.contains("quad.toml"), "{missing}");
    fs::write(
        dir.join("quad.toml"),
        AIRFRAME.replace(
            "mass = { value = 12, unit = \"g\"",
            "mass = { value = -12, unit = \"g\"",
        ),
    )
    .expect("written");
    let implausible = mjk(&["run", &orphan.to_string_lossy()]).expect("runs");
    let complaint = text(&implausible.stderr);
    assert_eq!(implausible.status.code(), Some(3), "{complaint}");
    assert!(complaint.contains("quad.toml: "), "{complaint}");
    fs::remove_dir_all(dir).expect("cleaned up");
}

/// The numbers of the column called `name` in `csv`.
fn column(csv: &str, name: &str) -> Vec<f64> {
    let mut lines = csv.lines();
    let header = lines.next().unwrap_or_default();
    let place = header.split(',').position(|own| own == name);
    let at = |line: &str| {
        let value = line.split(',').nth(place.unwrap_or(usize::MAX));
        value.and_then(|text| text.parse().ok()).unwrap_or(f64::NAN)
    };
    lines.map(at).collect()
}

#[test]
fn a_run_says_where_its_wing_and_its_propeller_carry_the_load() {
    let dir = scratch("loading").expect("a scratch directory");
    let route = format!(
        "{}/../../scenarios/fixed-wing/aerosonde-speeds.toml",
        env!("CARGO_MANIFEST_DIR")
    );
    let (csv, state) = (dir.join("loading.csv"), dir.join("state.csv"));
    let run = mjk(&[
        "run",
        &route,
        "--loading",
        &csv.to_string_lossy(),
        "--csv",
        &state.to_string_lossy(),
    ])
    .expect("runs");
    assert!(run.status.success(), "{run:?}");
    let [found, expected] = [csv, state].map(|path| fs::read_to_string(path).unwrap_or_default());
    // One row for each row of the state log, at the same times.
    let times = column(&found, "time (s)");
    assert!(times.len() > 100);
    assert_eq!(times, column(&expected, "time (s)"));
    let lift: Vec<Vec<f64>> = (0..24)
        .map(|strip| column(&found, &format!("wing_lift_{strip} (N/m)")))
        .collect();
    // In trimmed flight at the start the wing carries the aircraft's 11 kg, over 2.9 m.
    let first: f64 = lift.iter().filter_map(|strip| strip.first()).sum();
    let carried = first * 2.8956 / 24.0;
    assert!((105.0..110.0).contains(&carried), "{carried} N");
    let thrust = column(&found, "rotor_thrust_0 (N)");
    assert!(thrust.iter().all(|own| own.is_finite()));
    assert!(fs::remove_dir_all(&dir).is_ok());
}

#[test]
fn the_reference_run_has_no_loading_and_one_log_goes_to_standard_output() {
    let run = mjk(&["run", "reference", "--loading", "-"]).expect("runs");
    assert_eq!(run.status.code(), Some(2));
    assert!(text(&run.stderr).contains("--loading takes a scenario file"));
    for pair in [
        ["--csv", "--loading"],
        ["--log", "--loading"],
        ["--log", "--csv"],
    ] {
        let [one, other] = pair;
        let both = mjk(&["run", "a.toml", one, "-", other, "-"]).expect("runs");
        assert_eq!(both.status.code(), Some(2));
        assert!(text(&both.stderr).contains("only one of --log, --csv and --loading"));
    }
}
