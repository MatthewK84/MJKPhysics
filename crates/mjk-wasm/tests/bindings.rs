//! The bindings called natively (#32): every kind of failure with the engine's message, the
//! airframe a scenario names, and the fingerprint of a whole flight. What only JavaScript can
//! check, the exceptions and the memory view, is in `viewer/tests/engine.test.ts`.

use mjk_core::EngineError;
use mjk_sim::config::{Elevations, fingerprint, load_airframe, load_scenario, load_scenario_over};
use mjk_sim::failure::FailureKind;
use mjk_sim::run_log::{ScenarioSource, hex, record_scenario};
use mjk_sim::scenario::fly;
use mjk_wasm::{
    Failure, Landscape, Sim, airframe_drawing, airframe_file, airframe_name, landscape,
    loading_shape, scenery, snapshot_fields, telemetry_fields, terrain_file,
};

const SCENARIO: &str = include_str!("../../../scenarios/hover.toml");
const AIRFRAME: &str = include_str!("../../../airframes/example-quadrotor.toml");
const CRAZYFLIE_HOVER: &str = include_str!("../../../scenarios/crazyflie-hover.toml");
const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");
const ROUTE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const CRASH: &str = include_str!("../../../scenarios/x500-crash.toml");
const SLUNG: &str = include_str!("../../../scenarios/x500-slung-load.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const WINDY: &str = include_str!("../../../scenarios/windy-hover.toml");
const PAGE: &str = include_str!("../../../docs/src/bindings.md");

fn refused(scenario: &str, airframe: &str) -> Option<Failure> {
    Sim::new(scenario, airframe, None, None, None).err()
}

#[test]
fn a_flight_ends_with_the_engines_fingerprint() {
    let scenario = load_scenario("hover.toml", SCENARIO).expect("loads");
    let airframe = load_airframe("example-quadrotor.toml", AIRFRAME).expect("loads");
    let whole = fly(&scenario, &airframe.airframe).expect("flies");
    let mut sim = Sim::new(SCENARIO, AIRFRAME, None, None, None).expect("starts");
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

/// Whether `ground` is the 4 by 3 heights of `a_flight_over_a_terrain_file`, with the start at 0.
fn lies_around_the_start(ground: &Landscape) {
    assert!(near(&ground.southwest(), &[-15.0, -10.0]));
    assert!(near(&[ground.spacing()], &[10.0]));
    assert_eq!(ground.points(), [4, 3]);
    let heights = ground.heights();
    // The start is halfway between the second row and the third, whose middle points are 0.4 and 0.7 up.
    let wanted = (0..12_u8).map(|index| 0.1 * f64::from(index) - 0.55);
    let wanted: Vec<f64> = wanted.collect();
    assert_eq!(heights.len(), 12);
    assert!(
        heights
            .iter()
            .zip(&wanted)
            .all(|(own, wanted_m)| (own - wanted_m).abs() < 0.01),
        "{heights:?}"
    );
}

/// A page reads the terrain file that a scenario names, and hands its bytes over: the flight is the one
/// that the engine flies over the same heights, and its log knows the file.
#[test]
fn a_flight_over_a_terrain_file() {
    let heights = (0..12_u8).map(|index| 1600.0 + 0.1 * f64::from(index));
    let terrain = Elevations::new(10.0, [4, 3], heights.collect()).expect("terrain");
    let land = "[ground]\nfriction = 0.8\n[ground.terrain]\nfile = \"hill.terrain\"\n\
                origin_m = [15.0, 10.0]\n[[mission]]\nland = {}\n";
    let head = "schema_version = 1\nkind = \"scenario\"\nname = \"hill\"\nairframe = \"x500.toml\"\n\
                rotor_model = \"coefficients\"\nduration_s = 4.0\nstart_m = [0.0, 0.0, -1.0]\n\
                cruise_m_s = 1.0\n";
    let hill = format!("{head}{land}");
    assert_eq!(terrain_file(&hill).as_deref(), Some("hill.terrain"));
    assert_eq!(terrain_file(SCENARIO), None);
    assert_eq!(airframe_file(&hill).ok().as_deref(), Some("x500.toml"));

    let scenario = load_scenario_over("hill.toml", &hill, Some(&terrain)).expect("loads");
    let airframe = load_airframe("x500.toml", X500).expect("loads");
    let whole = fly(&scenario, &airframe.airframe).expect("flies");
    let bytes = terrain.write();
    let mut sim = Sim::new(&hill, X500, None, Some(bytes.clone()), None).expect("starts");
    assert_eq!(sim.step(u32::MAX).ok(), Some(4_000));
    assert_eq!(sim.state_hash(), hex(whole.final_hash));
    assert!(
        sim.run_log()
            .expect("a log")
            .contains(&hex(fingerprint(&bytes)))
    );

    assert!(airframe_drawing(&hill, X500, Some(bytes.clone())).is_ok());
    let mut around = scenery(&hill, X500, Some(bytes.clone())).expect("loads");
    let ground = around.take_terrain().expect("uneven ground");
    assert!(around.take_terrain().is_none());
    lies_around_the_start(&ground);
    lies_around_the_start(&landscape(&bytes, 15.0, 10.0).expect("the same ground"));
    let beyond = landscape(&bytes, 31.0, 10.0).err().expect("refused");
    assert_eq!(beyond.kind, FailureKind::Config);
    assert!(beyond.message.contains("ends before the start"), "{beyond}");
    assert!(landscape(&[1, 2, 3], 0.0, 0.0).is_err());
    let without = refused(&hill, X500).expect("refused");
    assert!(without.message.contains("hill.terrain"), "{without}");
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
    assert_eq!(names.len(), 37 + 101);
}

/// The seed is the scenario's own unless one is given, which is then in the run log too.
#[test]
fn a_seed_is_flown_and_recorded() {
    let mut own = Sim::new(WINDY, AIRFRAME, None, None, None).expect("starts");
    let mut other = Sim::new(WINDY, AIRFRAME, Some(u64::MAX), None, None).expect("starts");
    assert_eq!((own.seed(), other.seed()), (14, u64::MAX));
    for sim in [&mut own, &mut other] {
        assert_eq!(sim.step(500).ok(), Some(500));
    }
    assert_ne!(own.state_hash(), other.state_hash());
    let log = other.run_log().expect("is written");
    assert!(log.contains("\"seed\":18446744073709551615"), "{log}");
}

/// A run of a batch (#77): the aircraft that flies weighs more than its controllers were designed for.
#[test]
fn a_design_is_flown_and_recorded() {
    let heavier = AIRFRAME.replacen("mass = { value = 350,", "mass = { value = 400,", 1);
    let design = Some(AIRFRAME.to_owned());
    let source = ScenarioSource {
        scenario_file: "hover.toml".to_owned(),
        scenario_text: WINDY.to_owned(),
        airframe_file: "example-quadrotor.toml".to_owned(),
        airframe_text: heavier.clone(),
        design_text: design.clone(),
        terrain: None,
    };
    let whole = record_scenario(&source, None).expect("flies");
    let mut sim = Sim::new(WINDY, &heavier, None, None, design).expect("starts");
    let mut knowing = Sim::new(WINDY, &heavier, None, None, None).expect("starts");
    for own in [&mut sim, &mut knowing] {
        assert_eq!(own.step(u32::MAX).ok(), Some(30_000));
    }
    assert_eq!(sim.state_hash(), whole.log.final_hash);
    assert_ne!(knowing.state_hash(), sim.state_hash());
    assert!(sim.run_log().expect("a log").contains("\"design_text\":"));
    assert!(!knowing.run_log().expect("a log").contains("design_text"));
    let bad = Sim::new(WINDY, AIRFRAME, None, None, Some(String::new())).err();
    assert_eq!(bad.expect("refused").kind, FailureKind::Config);
}

#[test]
fn an_airframe_file_says_what_the_aircraft_is_called() {
    assert_eq!(airframe_name(X8).ok().as_deref(), Some("Skywalker X8"));
    let wrong = airframe_name("kind = 3").err();
    assert!(matches!(
        wrong,
        Some(Failure {
            kind: FailureKind::Config,
            ..
        })
    ));
}

fn near(found: &[f64], expected: &[f64]) -> bool {
    let mut pairs = found.iter().zip(expected);
    found.len() == expected.len() && pairs.all(|(a, b)| (a - b).abs() < 1e-15)
}

#[test]
fn the_airframe_is_drawn_as_its_file_says() {
    let drawing = airframe_drawing(CRAZYFLIE_HOVER, CRAZYFLIE, None).expect("loads");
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
    assert!(near(&[drawing.mass()], &[0.028]), "{}", drawing.mass());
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
        let refused = airframe_drawing(scenario, airframe, None)
            .err()
            .expect("refused");
        assert_eq!(refused.kind, FailureKind::Config);
    }
}

#[test]
fn a_pilot_flies_in_each_mode_and_the_log_says_so() {
    let mut sim = Sim::new(SCENARIO, AIRFRAME, None, None, None).expect("starts");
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
fn an_autopilot_drives_four_motors_and_the_log_says_so() {
    let mut sim = Sim::new(SCENARIO, AIRFRAME, None, None, None).expect("starts");
    sim.drive(&[0.5, 0.25, 0.75, 1.0], &[]).expect("in range");
    assert_eq!(sim.step(3).expect("finite"), 3);
    let few = sim.drive(&[0.5; 3], &[]).expect_err("refused");
    assert_eq!(few.kind, FailureKind::Config);
    assert_eq!(
        few.message,
        "an autopilot drives 4 motors and at most 8 surfaces; found 3 and 0"
    );
    let many = sim.drive(&[0.5; 4], &[0.0; 9]).expect_err("refused");
    assert_eq!(many.kind, FailureKind::Config);
    let range = sim.drive(&[0.0, 0.0, 2.0, 0.0], &[]).expect_err("refused");
    assert_eq!(range.kind, FailureKind::Config);
    sim.drive(&[0.0; 4], &[0.5, -1.0]).expect("in range");
    let log = sim.run_log().expect("writes");
    let first = r#""inputs":[{"tick":0,"command":{"autopilot":{"motors":[0.5,0.25,0.75,1.0]}}},"#;
    let steered = r#""surfaces":[0.5,-1.0,0.0,0.0,0.0,0.0,0.0,0.0]"#;
    assert!(log.contains(first) && log.contains(steered), "{log:.200}");
    sim.command("angle", 0.0, 0.0, 0.0, 0.0).expect("in range");
    let late = sim.drive(&[0.5; 4], &[]).expect_err("refused");
    assert_eq!(late.kind, FailureKind::Simulation);
}

#[test]
fn a_command_that_makes_no_sense_is_a_config_error() {
    let mut sim = Sim::new(SCENARIO, AIRFRAME, None, None, None).expect("starts");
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
    let mut sim = Sim::new(SCENARIO, AIRFRAME, None, None, None).expect("starts");
    assert_eq!(sim.step(8000).expect("finite"), 8000);
    sim.command("angle", 0.0, 0.0, 0.0, -1.0).expect("in range");
    let flown = sim.step(u32::MAX).expect("finite");
    assert!(sim.finished());
    let speed = sim.touchdown_speed().expect("came down");
    // From 5 m, nearly in free fall: at most √(2 · 9.81 · 5) = 9.9 m/s.
    assert!((8.0..9.9).contains(&speed), "{speed} m/s after {flown} ms");
}

#[test]
fn a_route_is_flown_like_a_scenario() {
    assert_eq!(
        airframe_file(ROUTE).ok().as_deref(),
        Some("../../airframes/skywalker-x8.toml")
    );
    let mut sim = Sim::new(ROUTE, X8, None, None, None).expect("starts");
    assert_eq!(sim.length(), 240_000);
    assert_eq!(sim.step(1000).expect("finite"), 1000);
    assert!(!sim.finished());
    let log = sim.run_log().expect("writes");
    assert!(log.contains(r#""inputs":[],"#));
    assert!(log.contains(&format!(r#""final_hash":"{}""#, sim.state_hash())));
    let refused = sim
        .command("angle", 0.0, 0.0, 0.0, 0.0)
        .expect_err("no pilot");
    assert_eq!(refused.kind, FailureKind::Simulation);
    assert_eq!(refused.message, "a route cannot be flown by hand yet");
    assert_eq!(sim.touchdown_speed(), None);
    let wrong = Sim::new(ROUTE, AIRFRAME, None, None, None)
        .err()
        .expect("refused");
    assert_eq!(wrong.kind, FailureKind::Config);
}

#[test]
fn an_aircraft_is_drawn_with_its_wings_and_surfaces() {
    let drawing = airframe_drawing(ROUTE, X8, None).expect("loads");
    let wings = drawing.wings();
    assert_eq!(wings.len(), 4);
    let right = wings.first().expect("a wing");
    assert_eq!(right.section().len(), 82);
    let strips = right.strips();
    let flaps: Vec<Option<usize>> = strips.iter().map(mjk_wasm::StripDrawing::surface).collect();
    assert_eq!(flaps, [None, None, Some(1), None]);
    let hinges: Vec<f64> = strips
        .iter()
        .filter_map(mjk_wasm::StripDrawing::hinge)
        .collect();
    assert!(near(&hinges, &[0.8]));
    let ends = strips.first().expect("a strip").ends();
    assert_eq!(ends.len(), 18);
    // The root: its leading edge, then a chord aft and a chord up.
    let root = [0.36, 0.0, 0.0, -0.62, 0.0, 0.0, 0.0, 0.0, -0.62];
    assert!(
        near(ends.get(..9).expect("nine numbers"), &root),
        "{ends:?}"
    );
    let surfaces = drawing.surfaces();
    let elevon = surfaces.get(1).expect("two elevons");
    assert_eq!(
        (elevon.index(), elevon.name().as_str()),
        (1, "right elevon")
    );
    let limit = 20.0_f64.to_radians();
    assert!(near(&elevon.limits(), &[-limit, limit]));
    let axis = elevon.axis();
    assert!(axis.get(1).is_some_and(|east| *east > 0.8), "{axis:?}");
    assert!(
        elevon
            .hinge()
            .get(1)
            .is_some_and(|east| (east - 0.3535).abs() < 1e-12)
    );
    let fuselages = drawing.fuselages();
    let body = fuselages.first().expect("a body").sections();
    assert_eq!(body.len(), 40);
    let nose = body.get(..5).expect("five numbers");
    assert!(near(nose, &[0.415, 0.0, 0.0, 0.03, 0.024]), "{nose:?}");
}

/// The wind and its gusts, in rows of six.
#[test]
fn the_wind_around_a_flight_is_listed() {
    let windy = scenery(WINDY, AIRFRAME, None).expect("loads");
    // 8 m/s at 10 m is this much at 2 m, over a roughness of 3 cm.
    let wind = windy.wind().expect("a wind");
    assert_eq!(wind.len(), 3);
    for (found, expected) in wind.iter().zip([0.0, 5.783_579_554, 0.0]) {
        assert!((found - expected).abs() < 1e-9, "{wind:?}");
    }
    assert!(near(&windy.gusts(), &[15.0, 0.0, 5.0, 0.0, 20.0, 1.0]));
}

/// The same numbers as [`SceneDrawing`](mjk_sim::drawing::SceneDrawing), in rows of ten.
#[test]
fn what_is_around_a_flight_is_listed() {
    let crash = scenery(CRASH, X500, None).expect("loads");
    assert_eq!(crash.kinds(), ["pole", "trunk", "crown", "building"]);
    let solids = crash.solids();
    assert_eq!(solids.len(), 40);
    let pole = [10.0, 0.25, -3.0, 0.16, 0.16, 6.0, 1.0, 0.0, 0.0, 0.0];
    assert!(near(&solids[..10], &pole));
    assert_eq!((crash.load(), crash.rope()), (None, None));
    assert_eq!(crash.battery().map(|sides| sides.len()), Some(3));
    assert!(near(&crash.rise(), &[0.0; 2]));
    let slung = scenery(SLUNG, X500, None).expect("loads");
    assert!(near(&slung.load().expect("a box"), &[0.15, 0.15, 0.1]));
    assert_eq!(slung.rope(), Some(1.5));
    assert!(slung.solids().is_empty());
    assert!(slung.wind().is_none() && slung.gusts().is_empty());
    assert!(scenery("kind = 3", X500, None).is_err());
}

#[test]
fn a_flight_says_where_its_rotors_and_its_wing_carry_the_load() {
    assert_eq!(loading_shape(), [4, 8, 24, 24]);
    let mut sim = Sim::new(ROUTE, X8, None, None, None).expect("starts");
    let first = sim.loading();
    assert_eq!(sim.step(16).expect("finite"), 16);
    assert_eq!(sim.loading(), first, "read in place");
}
