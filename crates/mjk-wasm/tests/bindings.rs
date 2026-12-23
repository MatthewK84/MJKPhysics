//! The bindings called natively (#32): every kind of failure with the engine's message, the
//! airframe a scenario names, and the fingerprint of a whole flight. What only JavaScript can
//! check, the exceptions and the memory view, is in `viewer/tests/engine.test.ts`.

use mjk_core::EngineError;
use mjk_sim::config::{load_airframe, load_scenario};
use mjk_sim::run_log::hex;
use mjk_sim::scenario::fly;
use mjk_wasm::{Failure, FailureKind, Sim, airframe_drawing, airframe_file, snapshot_fields};

const SCENARIO: &str = include_str!("../../../scenarios/hover.toml");
const AIRFRAME: &str = include_str!("../../../airframes/example-quadrotor.toml");
const CRAZYFLIE_HOVER: &str = include_str!("../../../scenarios/crazyflie-hover.toml");
const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");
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

fn near(found: &[f64], expected: &[f64]) -> bool {
    let mut pairs = found.iter().zip(expected);
    found.len() == expected.len() && pairs.all(|(a, b)| (a - b).abs() < 1e-15)
}

#[test]
fn the_airframe_is_drawn_as_its_file_says() {
    let drawing = airframe_drawing(CRAZYFLIE_HOVER, CRAZYFLIE).expect("loads");
    assert_eq!(drawing.frame_material(), "circuit-board");
    assert_eq!(drawing.color().as_deref(), Some("#1c2422"));
    assert!(near(
        &drawing.body(),
        &[0.0, 0.0, 0.01, 0.034, 0.034, 0.0016]
    ));
    let sizes = [
        drawing.arm_width(),
        drawing.motor_diameter(),
        drawing.motor_height(),
    ];
    assert!(near(&sizes, &[0.008, 0.007, 0.016]));
    let battery = drawing.battery().expect("a battery");
    assert!(near(&battery, &[0.0, 0.0, 0.0057, 0.03, 0.02, 0.007]));
    assert_eq!(drawing.landing_gear().as_deref(), Some("feet"));
    let height = drawing.landing_gear_height().expect("landing gear");
    assert!(near(&[height], &[0.0167]));
    assert_eq!(drawing.model(), None);
    assert!(near(&drawing.reference(), &[0.0, 0.0, 0.0]));
    let propellers = drawing.propellers();
    assert_eq!(propellers.len(), 1);
    let propeller = propellers.first().expect("a propeller");
    assert_eq!(propeller.blades(), 2);
    assert!(near(&[propeller.radius()], &[0.0225]));
    let stations = propeller.stations();
    assert_eq!(stations.len(), 21);
    assert!(near(stations.get(..2).expect("two numbers"), &[0.15, 0.13]));
    assert_eq!(propeller.section().len(), 122);
    let rotors = propeller.rotors();
    let spins: Vec<String> = rotors.iter().map(mjk_wasm::RotorDrawing::spin).collect();
    assert_eq!(spins, ["ccw", "cw", "ccw", "cw"]);
    let second = rotors.get(1).expect("four rotors");
    assert_eq!(second.index(), 1);
    assert!(near(&second.hub(), &[-0.032_527, 0.032_527, 0.0]));
    assert!(near(&second.axis(), &[0.0, 0.0, -1.0]));
}

#[test]
fn a_shape_needs_two_good_files() {
    for (scenario, airframe) in [("kind = 3", CRAZYFLIE), (CRAZYFLIE_HOVER, "kind = 3")] {
        let refused = airframe_drawing(scenario, airframe).err().expect("refused");
        assert_eq!(refused.kind, FailureKind::Config);
    }
}
