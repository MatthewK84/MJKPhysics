//! `mjk batch` and `mjk run --sample`
//! ([#77](https://github.com/MatthewK84/MJKPhysics/issues/77)): the report, the tables, a run of the
//! batch on its own, and the errors.

use std::path::PathBuf;
use std::process::{self, Command, Output};
use std::{env, fs, io};

const QUAD: &str = include_str!("../../../airframes/example-quadrotor.toml");

/// A second of hover in a wind, a little off the place it has to hold in some runs.
const HOVER: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"hover\"\n\
    airframe = \"quad.toml\"\n\
    rotor_model = \"coefficients\"\n\
    seed = 3\n\
    duration_s = 1.0\n\
    start_m = [0.0, 0.0, -10.0]\n\
    cruise_m_s = 2.0\n\
    mission = []\n\
    [wind]\n\
    speed_m_s = 3.0\n\
    from_deg = 270.0\n\
    [[assertions]]\n\
    position = { at_m = [0.0, 0.0, -10.0], max_m = 0.0085 }\n\
    [dispersions]\n\
    uncertainties = false\n\
    scenario = { \"wind.speed_m_s\" = 1.0 }\n";

fn mjk(args: &[&str]) -> io::Result<Output> {
    Command::new(env!("CARGO_BIN_EXE_mjk")).args(args).output()
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

/// A directory with `scenario` and its airframe in it.
fn files(test: &str, scenario: &str) -> io::Result<PathBuf> {
    let dir = env::temp_dir().join(format!("mjk-batch-{}-{test}", process::id()));
    if dir.exists() {
        fs::remove_dir_all(&dir)?;
    }
    fs::create_dir_all(&dir)?;
    fs::write(dir.join("hover.toml"), scenario)?;
    fs::write(dir.join("quad.toml"), QUAD)?;
    Ok(dir)
}

/// What a batch prints and the two tables it writes.
struct Told {
    report: String,
    runs: String,
    envelope: String,
}

/// Twelve runs of the hover on `threads`, in a directory named after `test`.
fn twelve(test: &str, threads: &str) -> io::Result<Told> {
    let dir = files(test, HOVER)?;
    let scenario = dir.join("hover.toml").to_string_lossy().into_owned();
    let out = dir.join("out").to_string_lossy().into_owned();
    let args = format!("batch|{scenario}|--runs|12|--threads|{threads}|--out|{out}");
    let run = mjk(&args.split('|').collect::<Vec<&str>>())?;
    assert_eq!(run.status.code(), Some(1), "{run:?}");
    let told = Told {
        report: text(&run.stdout).replace(&scenario, "hover.toml"),
        runs: fs::read_to_string(dir.join("out/runs.csv"))?,
        envelope: fs::read_to_string(dir.join("out/envelope.csv"))?,
    };
    fs::remove_dir_all(dir)?;
    Ok(told)
}

#[test]
fn a_batch_writes_the_same_tables_on_any_number_of_threads() {
    let told = twelve("alone", "1").expect("runs");
    let shared = twelve("shared", "3").expect("runs");
    assert_eq!(told.report, shared.report);
    assert_eq!(
        (&told.runs, &told.envelope),
        (&shared.runs, &shared.envelope)
    );
    let rows: Vec<&str> = told.runs.lines().collect();
    assert_eq!(
        rows[0],
        "run,seed,scenario: wind.speed_m_s,passed,worst of assertion 1 (m),crashes,north (m),east (m),down (m),final fingerprint,error"
    );
    assert_eq!(rows.len(), 13);
    assert!(rows.iter().all(|row| row.split(',').count() == 11));
    let moments: Vec<&str> = told.envelope.lines().collect();
    assert!(moments[0].starts_with("time (s),north 0 % (m),north 5 % (m),north 50 % (m)"));
    assert_eq!(moments.len(), 12);
    assert!(moments.iter().all(|line| line.split(',').count() == 46));
}

#[test]
fn a_batch_reports_how_often_its_assertions_hold() {
    let told = twelve("report", "2").expect("runs");
    let failed: Vec<&str> = told
        .runs
        .lines()
        .filter(|row| row.split(',').nth(3) == Some("false"))
        .filter_map(|row| row.split(',').next())
        .collect();
    let held = 12 - failed.len();
    assert!((1..12).contains(&held), "{}", told.runs);
    let expected = [
        "hover.toml with Example quadrotor: 12 runs, seed 3, 1 numbers vary".to_owned(),
        "  scenario: wind.speed_m_s: 3 ± 1".to_owned(),
        format!("held in {held} of 12 flights: position within 0.0085 m"),
        format!("{held} of 12 runs passed; the chance of a pass is "),
        format!(
            "failed: {}; fly one with `mjk run hover.toml --seed 3 --sample {}`",
            failed.join(", "),
            failed[0]
        ),
    ];
    let lines: Vec<&str> = told.report.lines().collect();
    assert_eq!(lines.len(), expected.len(), "{}", told.report);
    for (line, start) in lines.iter().zip(&expected) {
        assert!(line.starts_with(start), "{line} for {start}");
    }
}

#[test]
fn a_run_of_a_batch_flies_on_its_own() {
    let dir = files("sample", HOVER).expect("a scratch directory");
    let scenario = dir.join("hover.toml").to_string_lossy().into_owned();
    let out = dir.join("out").to_string_lossy().into_owned();
    mjk(&[
        "batch", &scenario, "--runs", "4", "--seed", "8", "--out", &out,
    ])
    .expect("runs");
    let runs = fs::read_to_string(dir.join("out/runs.csv")).expect("a table");
    let row: Vec<&str> = runs.lines().nth(4).expect("run 4").split(',').collect();
    let log = dir.join("log.json").to_string_lossy().into_owned();
    let csv = dir.join("loading.csv").to_string_lossy().into_owned();
    let alone = mjk(&[
        "run",
        &scenario,
        "--seed",
        "8",
        "--sample",
        "4",
        "--log",
        &log,
        "--loading",
        &csv,
    ]);
    let told = text(&alone.expect("runs").stdout);
    assert!(told.contains(&format!("seed {}: ", row[1])), "{told}");
    assert!(
        told.contains(&format!("final fingerprint {}\n", row[9])),
        "{told}"
    );
    let replay = mjk(&["replay", &log]).expect("runs");
    assert!(replay.status.success(), "{replay:?}");
    let export = mjk(&["export", &log, "--csv", &out]).expect("runs");
    assert!(export.status.success(), "{export:?}");
    fs::remove_dir_all(dir).expect("removes it");
}

#[test]
fn a_batch_with_no_assertion_passes() {
    let (scenario, _) = HOVER.split_once("[[assertions]]").expect("an assertion");
    let dir = files("quiet", scenario).expect("a scratch directory");
    let path = dir.join("hover.toml").to_string_lossy().into_owned();
    let run = mjk(&["batch", &path, "--runs", "2"]).expect("runs");
    assert!(run.status.success(), "{run:?}");
    let told = text(&run.stdout);
    assert!(told.contains("2 runs, seed 3, 3 numbers vary\n"), "{told}");
    assert_eq!(told.lines().count(), 4, "{told}");
    fs::remove_dir_all(dir).expect("removes it");
}

#[test]
fn a_command_that_makes_no_sense_is_a_usage_error() {
    let cases = [
        ("batch", "name a scenario file, then --runs and how many"),
        (
            "batch x.toml",
            "name a scenario file, then --runs and how many",
        ),
        (
            "batch x.toml --runs 0",
            "--runs takes a whole number from 1 up; found `0`",
        ),
        (
            "batch x.toml --runs 2 --threads x",
            "--threads takes a whole number",
        ),
        (
            "batch x.toml --runs 2 --fast",
            "unknown option to batch: `--fast`",
        ),
        ("run reference --sample 1", "--sample takes a scenario file"),
    ];
    for (args, expected) in cases {
        let run = mjk(&args.split(' ').collect::<Vec<&str>>()).expect("runs");
        let told = text(&run.stderr);
        assert!(told.contains(expected), "{told} for {args}");
        assert_eq!(run.status.code(), Some(2), "{args}");
    }
}

#[test]
fn a_number_that_is_not_there_cannot_vary() {
    let wild = HOVER.replace("\"wind.speed_m_s\" = 1.0", "\"wind.speed\" = 1.0");
    let dir = files("refused", &wild).expect("a scratch directory");
    let path = dir.join("hover.toml").to_string_lossy().into_owned();
    for args in [
        ["batch", &path, "--runs", "2"],
        ["run", &path, "--sample", "2"],
    ] {
        let run = mjk(&args).expect("runs");
        let told = text(&run.stderr);
        assert!(told.contains("there is no wind.speed in "), "{told}");
        assert_eq!(run.status.code(), Some(3), "{args:?}");
    }
    fs::remove_dir_all(dir).expect("removes it");
}
