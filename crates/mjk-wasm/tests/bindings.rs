//! The bindings called natively (#32): every kind of failure with the engine's message, the
//! airframe a scenario names, and the fingerprint of a whole flight. What only JavaScript can
//! check, the exceptions and the memory view, is in `viewer/tests/engine.test.ts`.

use mjk_core::EngineError;
use mjk_sim::config::{load_airframe, load_scenario};
use mjk_sim::run_log::hex;
use mjk_sim::scenario::fly;
use mjk_wasm::{
    Failure, FailureKind, Sim, airframe_drawing, airframe_file, snapshot_fields, telemetry_fields,
};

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
    names.extend(telemetry_fields());
    assert_eq!(names.first().map(String::as_str), Some("time"));
    for name in &names {
        assert!(PAGE.contains(&format!("`{name}`")), "the book lacks {name}");
    }
    names.sort();
    names.dedup();
    assert_eq!(names.len(), 29 + 43);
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
    assert_eq!(drawing.center_of_pressure(), None);
    assert!(near(&[drawing.mass()], &[0.027]), "{}", drawing.mass());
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

#[test]
fn a_pilot_flies_in_each_mode_and_the_log_says_so() {
    let mut sim = Sim::new(SCENARIO, AIRFRAME).expect("starts");
    // Up and away from the ground first.
    assert_eq!(sim.step(8000).expect("finite"), 8000);
    for mode in ["position", "altitude", "angle", "acro"] {
        sim.command(mode, 0.1, -0.2, 0.3, 0.4).expect("in range");
        assert_eq!(sim.step(20).expect("finite"), 20);
    }
    assert_eq!(sim.touchdown_speed(), None);
    let log = sim.run_log().expect("writes");
    let sticks = r#"{"roll":0.1,"pitch":-0.2,"yaw":0.3,"throttle":0.4}"#;
    let inputs = format!(
        r#""inputs":[{{"tick":8000,"command":{{"position":{sticks}}}}},{{"tick":8020,"command":{{"altitude":{sticks}}}}},{{"tick":8040,"command":{{"angle":{sticks}}}}},{{"tick":8060,"command":{{"acro":{{"rates_rad_s":[0.1,-0.2,0.3],"throttle":0.4}}}}}}]"#
    );
    assert!(log.contains(&inputs), "{inputs} is not in {log:.200}");
    assert!(log.contains(r#""format_version":3,"scenario":"hover","seed":14,"#));
    assert!(log.contains(r#""ticks":8080,"#));
    assert!(log.contains(r#""airframe_file":"../airframes/example-quadrotor.toml""#));
    assert!(log.contains(&format!(r#""final_hash":"{}""#, sim.state_hash())));
}

#[test]
fn a_command_that_makes_no_sense_is_a_config_error() {
    let mut sim = Sim::new(SCENARIO, AIRFRAME).expect("starts");
    let mode = sim
        .command("manual", 0.0, 0.0, 0.0, 0.0)
        .expect_err("refused");
    assert_eq!(mode.kind, FailureKind::Config);
    assert_eq!(
        mode.message,
        "a pilot flies acro, angle, altitude or position; found \"manual\""
    );
    let range = sim
        .command("angle", 0.0, 1.5, 0.0, 0.0)
        .expect_err("refused");
    assert_eq!(range.kind, FailureKind::Config);
    assert_eq!(range.message, "pitch must be from -1 to 1; found 1.5");
}

#[test]
fn a_piloted_flight_that_comes_down_says_how_fast() {
    let mut sim = Sim::new(SCENARIO, AIRFRAME).expect("starts");
    assert_eq!(sim.step(8000).expect("finite"), 8000);
    sim.command("angle", 0.0, 0.0, 0.0, -1.0).expect("in range");
    let flown = sim.step(u32::MAX).expect("finite");
    assert!(sim.finished());
    let speed = sim.touchdown_speed().expect("came down");
    // From 5 m, nearly in free fall: at most √(2 · 9.81 · 5) = 9.9 m/s.
    assert!((8.0..9.9).contains(&speed), "{speed} m/s after {flown} ms");
}
