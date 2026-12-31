//! `mjk validate` (#12, #14, #17): each study's output is identical on every run and is what the
//! book publishes, whether printed one study at a time or written as a set of tables.

use std::path::{Path, PathBuf};
use std::process::{self, Command, Output};
use std::{env, fs, io};

const INTEGRATORS: &str = include_str!("../../../docs/src/validation/integrator-study.md");
const DETERMINISM: &str = include_str!("../../../docs/src/validation/determinism.md");
const ATMOSPHERE: &str = include_str!("../../../docs/src/validation/atmosphere.md");
const ANALYTIC: &str = include_str!("../../../docs/src/validation/analytic.md");
const MOTOR: &str = include_str!("../../../docs/src/validation/motor.md");
const BATTERY: &str = include_str!("../../../docs/src/validation/battery.md");
const PROPELLER: &str = include_str!("../../../docs/src/validation/propeller.md");
const ROTOR_DRAG: &str = include_str!("../../../docs/src/validation/rotor-drag.md");
const DYNAMIC_INFLOW: &str = include_str!("../../../docs/src/validation/dynamic-inflow.md");
const ROTOR_TIERS: &str = include_str!("../../../docs/src/validation/rotor-tiers.md");
const BODY_AERO: &str = include_str!("../../../docs/src/validation/body-aero.md");
const FLIGHT_CONTROL: &str = include_str!("../../../docs/src/validation/flight-control.md");
const GEOMETRIC_CONTROL: &str = include_str!("../../../docs/src/validation/geometric-control.md");
const WING_ROUTES: &str = include_str!("../../../docs/src/validation/wing-routes.md");
const SKYWALKER_X8: &str = include_str!("../../../docs/src/validation/skywalker-x8.md");
const TURBULENCE: &str = include_str!("../../../docs/src/validation/turbulence.md");
const INERTIAL_SENSORS: &str = include_str!("../../../docs/src/validation/inertial-sensors.md");
const CONTACT: &str = include_str!("../../../docs/src/validation/contact.md");
const AEROSONDE: &str = include_str!("../../../docs/src/validation/aerosonde.md");
const MULTIROTOR: &str = include_str!("../../../docs/src/validation/multirotor.md");

fn mjk(args: &[&str]) -> io::Result<Output> {
    Command::new(env!("CARGO_BIN_EXE_mjk")).args(args).output()
}

#[test]
fn each_study_is_byte_identical_and_matches_the_book() {
    let studies = [
        ("integrators", INTEGRATORS),
        ("determinism", DETERMINISM),
        ("atmosphere", ATMOSPHERE),
        ("analytic", ANALYTIC),
        ("motor", MOTOR),
        ("battery", BATTERY),
        ("propeller", PROPELLER),
        ("rotor-drag", ROTOR_DRAG),
        ("dynamic-inflow", DYNAMIC_INFLOW),
        ("rotor-tiers", ROTOR_TIERS),
        ("body-aero", BODY_AERO),
        ("flight-control", FLIGHT_CONTROL),
        ("geometric-control", GEOMETRIC_CONTROL),
        ("wing-routes", WING_ROUTES),
        ("skywalker-x8", SKYWALKER_X8),
        ("aerosonde", AEROSONDE),
        ("turbulence", TURBULENCE),
        ("inertial-sensors", INERTIAL_SENSORS),
        ("contact", CONTACT),
    ];
    for (study, published) in studies {
        let first = mjk(&["validate", study]).expect("the mjk binary runs");
        let second = mjk(&["validate", study]).expect("the mjk binary runs");
        assert!(first.status.success(), "{study}");
        assert_eq!(first.stdout, second.stdout, "{study}");
        assert_eq!(String::from_utf8_lossy(&first.stdout), published, "{study}");
    }
}

#[test]
fn the_multirotor_suite_prints_its_report() {
    let output = mjk(&["validate", "--suite", "multirotor"]).expect("the mjk binary runs");
    assert!(output.status.success(), "{output:?}");
    assert_eq!(String::from_utf8_lossy(&output.stdout), MULTIROTOR);
}

/// A path for a fresh directory for one test; nothing is there yet.
fn scratch(name: &str) -> io::Result<PathBuf> {
    let dir = env::temp_dir().join(format!("mjk-validate-{}-{name}", process::id()));
    if dir.exists() {
        fs::remove_dir_all(&dir)?;
    }
    Ok(dir)
}

fn read(path: &Path) -> String {
    fs::read_to_string(path).unwrap_or_default()
}

#[test]
fn validate_writes_every_table_byte_identically_and_as_published() {
    let first = scratch("first").expect("a scratch directory");
    let second = scratch("second").expect("a scratch directory");
    let published = [
        ("integrator-study.md", INTEGRATORS),
        ("determinism.md", DETERMINISM),
        ("atmosphere.md", ATMOSPHERE),
        ("analytic.md", ANALYTIC),
        ("motor.md", MOTOR),
        ("battery.md", BATTERY),
        ("propeller.md", PROPELLER),
        ("rotor-drag.md", ROTOR_DRAG),
        ("dynamic-inflow.md", DYNAMIC_INFLOW),
        ("rotor-tiers.md", ROTOR_TIERS),
        ("body-aero.md", BODY_AERO),
        ("flight-control.md", FLIGHT_CONTROL),
        ("geometric-control.md", GEOMETRIC_CONTROL),
        ("wing-routes.md", WING_ROUTES),
        ("skywalker-x8.md", SKYWALKER_X8),
        ("aerosonde.md", AEROSONDE),
        ("turbulence.md", TURBULENCE),
        ("inertial-sensors.md", INERTIAL_SENSORS),
        ("contact.md", CONTACT),
        ("multirotor.md", MULTIROTOR),
    ];
    for dir in [&first, &second] {
        let output = mjk(&["validate", "--out", &dir.to_string_lossy()]).expect("runs");
        assert!(output.status.success(), "{output:?}");
        let listing = String::from_utf8_lossy(&output.stdout);
        assert_eq!(listing.lines().count(), published.len(), "{listing}");
        assert!(
            listing.lines().all(|line| line.starts_with("pass  ")),
            "{listing}"
        );
        assert_eq!(
            String::from_utf8_lossy(&output.stderr),
            "note: tier-mission takes minutes and was not run; run it with `mjk validate \
             tier-mission`\n"
        );
        assert!(!dir.join("tier-mission.md").exists());
    }
    for (file, table) in published {
        assert_eq!(read(&first.join(file)), table, "{file}");
        assert_eq!(
            fs::read(first.join(file)).ok(),
            fs::read(second.join(file)).ok()
        );
    }
    fs::remove_dir_all(first).expect("cleaned up");
    fs::remove_dir_all(second).expect("cleaned up");
}

#[test]
fn validate_names_a_directory_it_cannot_create() {
    let dir = scratch("blocked").expect("a scratch directory");
    fs::create_dir_all(&dir).expect("the scratch directory");
    let file = dir.join("a-file");
    fs::write(&file, "not a directory").expect("a scratch file");
    let blocked = file.join("tables");
    let output = mjk(&["validate", "--out", &blocked.to_string_lossy()]).expect("runs");
    assert_eq!(output.status.code(), Some(5));
    let text = String::from_utf8_lossy(&output.stderr);
    assert!(text.starts_with("error: cannot create "), "{text}");
    fs::remove_dir_all(dir).expect("cleaned up");
}

#[test]
fn unknown_studies_and_options_are_usage_errors() {
    let cases = [
        (
            &["validate", "fly"][..],
            "unknown study `fly`: the studies are integrators",
        ),
        (
            &["validate", "fly"][..],
            "geometric-control, wing-routes, skywalker-x8, aerosonde, turbulence, inertial-sensors, contact and tier-mission",
        ),
        (&["validate", "--out"][..], "--out takes a directory"),
        (&["validate", "all", "--out"][..], "--out takes a directory"),
        (
            &["validate", "all", "motor"][..],
            "unknown arguments to validate: `all motor`",
        ),
        (&["validate", "--suite"][..], "--suite takes a suite"),
        (
            &["validate", "--suite", "motor"][..],
            "unknown suite `motor`: the suite is multirotor",
        ),
        (
            &["validate", "multirotor"][..],
            "unknown study `multirotor`",
        ),
        (
            &["validate", "analytic", "--timing"][..],
            "unknown arguments to validate: `analytic --timing`",
        ),
    ];
    for (args, message) in cases {
        let output = mjk(args).expect("runs");
        assert_eq!(output.status.code(), Some(2), "{args:?}");
        let text = String::from_utf8_lossy(&output.stderr);
        assert!(text.contains(message), "{text}");
        assert!(text.contains("usage: mjk"), "{text}");
    }
}

#[test]
fn timing_reports_every_method() {
    let output = mjk(&["validate", "integrators", "--timing"]).expect("the mjk binary runs");
    assert!(output.status.success());
    let text = String::from_utf8_lossy(&output.stdout);
    for name in ["RK4, not renormalized", "RK4, renormalized", "RKMK4"] {
        assert!(text.contains(name), "{text}");
    }
    assert!(text.contains(" ns"), "{text}");
}

#[test]
fn version_help_and_unknown_arguments() {
    let version = mjk(&["--version"]).expect("the mjk binary runs");
    assert!(String::from_utf8_lossy(&version.stdout).starts_with("mjk "));
    let help = mjk(&[]).expect("the mjk binary runs");
    assert!(String::from_utf8_lossy(&help.stdout).contains("validate"));
    let unknown = mjk(&["fly"]).expect("the mjk binary runs");
    assert_eq!(unknown.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&unknown.stderr).contains("unknown arguments `fly`"));
}
