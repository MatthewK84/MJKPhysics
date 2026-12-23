//! The bindings called natively (#32): every kind of failure with the engine's message, the
//! airframe a scenario names, and the fingerprint of a whole flight. What only JavaScript can
//! check, the exceptions and the memory view, is in `viewer/tests/engine.test.ts`.

use mjk_core::EngineError;
use mjk_sim::config::{load_airframe, load_scenario};
use mjk_sim::run_log::hex;
use mjk_sim::scenario::fly;
use mjk_wasm::{Failure, FailureKind, Sim, airframe_file, snapshot_fields};

const SCENARIO: &str = include_str!("../../../scenarios/hover.toml");
const AIRFRAME: &str = include_str!("../../../airframes/example-quadrotor.toml");
const PAGE: &str = include_str!("../../../docs/src/bindings.md");

fn refused(scenario: &str, airframe: &str) -> Option<Failure> {
    Sim::new(scenario, airframe).err()
}

#[test]
fn a_flight_ends_with_the_engines_fingerprint() {
    let scenario = load_scenario("hover.toml", SCENARIO).expect("loads");
    let airframe = load_airframe("example-quadrotor.toml", AIRFRAME).expect("loads");
    let whole = fly(&scenario, &airframe.airframe).expect("flies");
    let mut sim = Sim::new(SCENARIO, AIRFRAME).expect("starts");
    for _ in 0..30_000 / 16 {
        assert_eq!(sim.step(16).expect("finite"), 16);
    }
    assert!(sim.finished());
    assert_eq!(sim.state_hash(), hex(whole.final_hash));
}

#[test]
fn malformed_files_are_config_errors_naming_the_file() {
    let scenario = refused("schema_version = 1\n", AIRFRAME).expect("refused");
    assert_eq!(scenario.kind, FailureKind::Config);
    assert!(scenario.message.contains("scenario"), "{scenario}");
    let airframe = refused(SCENARIO, "schema_version = 1\n").expect("refused");
    assert_eq!(airframe.kind, FailureKind::Config);
    assert!(
        airframe.message.contains("example-quadrotor.toml"),
        "{airframe}"
    );
}

#[test]
fn each_engine_error_keeps_its_kind_and_message() {
    let errors = [
        (
            EngineError::Numerical {
                sim_time_s: Some(1.5),
                quantity: "north",
                value: f64::NAN,
            },
            "NumericalError",
        ),
        (
            EngineError::Convergence {
                solver: "inflow",
                iterations: 50,
                residual: 0.1,
            },
            "ConvergenceError",
        ),
    ];
    for (error, name) in errors {
        let message = error.to_string();
        let failure = Failure::from(error);
        assert_eq!(failure.kind.name(), name);
        assert_eq!(failure.message, message);
        assert_eq!(failure.to_string(), format!("{name}: {message}"));
    }
}

#[test]
fn a_scenario_names_its_airframe() {
    assert_eq!(
        airframe_file(SCENARIO).ok().as_deref(),
        Some("../airframes/example-quadrotor.toml")
    );
    let refused = airframe_file("kind = 3").err();
    assert!(matches!(
        refused,
        Some(Failure {
            kind: FailureKind::Config,
            ..
        })
    ));
}

#[test]
fn the_field_names_are_distinct_and_in_the_book() {
    let mut names = snapshot_fields();
    assert_eq!(names.first().map(String::as_str), Some("time"));
    for name in &names {
        assert!(PAGE.contains(&format!("`{name}`")), "the book lacks {name}");
    }
    names.sort();
    names.dedup();
    assert_eq!(names.len(), 25);
}
