//! A flight whose motors an autopilot outside the engine drives
//! ([#74](https://github.com/MatthewK84/MJKPhysics/issues/74)): when its outputs count, who gives way to
//! whom, and that they fly the run again without it.

use mjk_aero::actuator::MAX_SURFACES;
use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_core::EngineError;
use mjk_dynamics::InputLog;
use mjk_sim::autopilot::{Actuators, Input, OutputError};
use mjk_sim::config::{Airframe, Scenario, load_airframe, load_route, load_scenario};
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::route::RouteSession;
use mjk_sim::run_log::{
    LoggedCommand, ReplayError, RunLog, ScenarioSource, record_session, replay_run, watch_run,
};
use mjk_sim::scenario::{FlyError, Session, fly_recorded};
use mjk_sim::snapshot::fields;
use mjk_sim::telemetry::TELEMETRY_FIELDS;

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const LANDING: &str = include_str!("../../../scenarios/x500-landing.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");

/// A second on the ground.
const SCENARIO: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"stand\"\n\
    airframe = \"x500.toml\"\n\
    rotor_model = \"coefficients\"\n\
    duration_s = 1.0\n\
    start_m = [0.0, 0.0, 0.0]\n\
    cruise_m_s = 2.0\n\
    mission = []\n\
    [ground]\n\
    friction = 0.6\n\
    standing = true\n";

fn loaded(text: &str) -> Result<(Scenario, Airframe), EngineError> {
    let scenario = load_scenario("stand.toml", text)?;
    Ok((scenario, load_airframe("x500.toml", X500)?.airframe))
}

/// The commands that the ESCs hold.
fn commands(session: &Session) -> Vec<f64> {
    let row = session.snapshot();
    let named = fields().zip(row);
    named
        .filter(|(field, _)| field.name.starts_with("command_"))
        .map(|(_, value)| value)
        .collect()
}

const fn motors(motors: [f64; 4]) -> Actuators {
    Actuators {
        motors,
        surfaces: [0.0; MAX_SURFACES],
    }
}

const fn all(command: f64) -> Actuators {
    motors([command; 4])
}

#[test]
fn outputs_count_at_once_and_until_the_next() {
    let (scenario, airframe) = loaded(SCENARIO).expect("loads");
    let mut session = Session::new(&scenario, &airframe).expect("starts");
    assert_eq!(session.step(3).expect("finite"), 3);
    let first = motors([0.1, 0.2, 0.3, 0.4]);
    // Of two at a tick the last counts, and the same again adds nothing.
    session.drive(&all(0.9)).expect("in range");
    session.drive(&first).expect("in range");
    assert_eq!(session.step(1).expect("finite"), 1);
    assert_eq!(commands(&session), first.motors);
    session.drive(&first).expect("in range");
    assert_eq!(session.step(41).expect("finite"), 41);
    assert_eq!(commands(&session), first.motors);
    session.drive(&all(1.0)).expect("in range");
    assert_eq!(session.step(1).expect("finite"), 1);
    assert_eq!(commands(&session), [1.0; 4]);
    let given: Vec<(u64, Input)> = session
        .inputs()
        .events()
        .iter()
        .map(|event| (event.tick, event.input))
        .collect();
    let wanted = [
        (3, Input::Autopilot(first)),
        (45, Input::Autopilot(all(1.0))),
    ];
    assert_eq!(given, wanted);
}

/// What the controller at rest would ask for is no setpoint.
#[test]
fn an_autopilots_setpoints_are_not_known() {
    let (scenario, airframe) = loaded(LANDING).expect("loads");
    let mut session = Session::new(&scenario, &airframe).expect("starts");
    let known = |flight: &Session| {
        let row = TELEMETRY_FIELDS.into_iter().zip(flight.telemetry());
        row.filter(|(field, value)| field.name.contains("setpoint") && !value.is_nan())
            .count()
    };
    assert_eq!(session.step(100).expect("finite"), 100);
    assert_eq!(known(&session), 9);
    session.drive(&all(0.6)).expect("in range");
    assert_eq!(session.step(1).expect("finite"), 1);
    assert_eq!(known(&session), 0);
    session
        .command(PilotCommand::Position(Sticks::default()))
        .expect("in range");
    assert_eq!(session.step(100).expect("finite"), 100);
    assert_eq!(known(&session), 9);
}

#[test]
fn an_output_out_of_range_is_refused_by_its_motor() {
    let (scenario, airframe) = loaded(SCENARIO).expect("loads");
    let mut session = Session::new(&scenario, &airframe).expect("starts");
    for value in [-0.001, 1.001, f64::NAN, f64::INFINITY] {
        let refused = session.drive(&motors([0.0, 1.0, value, value]));
        let found = match refused {
            Err(FlyError::Output(OutputError::Motor {
                index,
                value: found,
            })) => Some((index, found.to_bits())),
            _ => None,
        };
        assert_eq!(found, Some((2, value.to_bits())));
    }
    assert!(session.inputs().events().is_empty());
    let error = FlyError::Output(OutputError::Motor {
        index: 2,
        value: 1.5,
    });
    assert_eq!(
        error.to_string(),
        "an autopilot's output for a motor is from 0 to 1; found 1.5 for motor 2"
    );
}

/// An autopilot is told where on the earth it flies, which only a run with sensors knows.
#[test]
fn a_file_says_where_on_the_earth_it_flies() {
    let route = WING.replacen("name = ", "sensors = true\nname = ", 1);
    let stand = SCENARIO.replacen("name = ", "sensors = true\nname = ", 1);
    for text in [&route, &stand] {
        let flyable = Flyable::load("flight.toml", text).expect("loads");
        let place = flyable.home().expect("it has sensors").place();
        let latitude_deg = place.latitude_rad.to_degrees();
        assert!((latitude_deg - 47.397_742).abs() < 1e-9, "{latitude_deg}");
    }
    for text in [WING, SCENARIO] {
        let flyable = Flyable::load("flight.toml", text).expect("loads");
        assert_eq!(flyable.home(), None);
    }
}

#[test]
fn there_is_room_for_other_outputs_at_every_tick_and_a_pilot_after() {
    let (scenario, airframe) = loaded(SCENARIO).expect("loads");
    let mut session = Session::new(&scenario, &airframe).expect("starts");
    for tick in 0..999_u32 {
        let odd = f64::from(tick % 2);
        session.drive(&all(0.3 + 0.1 * odd)).expect("in range");
        assert_eq!(session.step(1).expect("finite"), 1);
    }
    session.drive(&all(0.5)).expect("in range");
    let command = PilotCommand::Angle(Sticks::default());
    session.command(command).expect("in range");
    assert_eq!(session.step(1).expect("finite"), 1);
    assert_eq!(session.inputs().events().len(), 1001);
    assert!(session.finished());
}

/// After the end nothing is taken any more, nor is it an error.
#[test]
fn outputs_after_the_end_are_not_kept() {
    let (scenario, airframe) = loaded(SCENARIO).expect("loads");
    let mut session = Session::new(&scenario, &airframe).expect("starts");
    session.drive(&all(0.2)).expect("in range");
    assert_eq!(session.step(1000).expect("finite"), 1000);
    assert!(session.drive(&all(0.7)).is_ok());
    assert_eq!(session.inputs().events().len(), 1);
}

#[test]
fn a_pilot_takes_over_from_an_autopilot_but_not_the_other_way() {
    let (scenario, airframe) = loaded(LANDING).expect("loads");
    let mut session = Session::new(&scenario, &airframe).expect("starts");
    session.drive(&all(0.6)).expect("in range");
    assert_eq!(session.step(500).expect("finite"), 500);
    let hold = PilotCommand::Position(Sticks::default());
    session.command(hold).expect("in range");
    assert_eq!(session.step(500).expect("finite"), 500);
    assert!(commands(&session).iter().all(|command| *command < 0.59));
    let refused = session.drive(&all(0.6));
    assert!(matches!(refused, Err(FlyError::Piloted)));
    let whole = fly_recorded(&scenario, &airframe, session.inputs(), 1000).expect("flies");
    assert_eq!(whole.final_hash, session.state_hash());
}

#[test]
fn an_autopilot_keeps_the_motors_after_a_landing() {
    let (scenario, airframe) = loaded(LANDING).expect("loads");
    let mut session = Session::new(&scenario, &airframe).expect("starts");
    assert_eq!(session.step(15_000).expect("finite"), 15_000);
    assert_eq!(commands(&session), [0.0; 4]);
    session.drive(&all(0.3)).expect("in range");
    assert_eq!(session.step(1).expect("finite"), 1);
    assert_eq!(commands(&session), [0.3; 4]);
}

/// The log of a flight whose motors speed up and slow down, and its last fingerprint.
fn driven() -> Result<(RunLog, u64), FlyError> {
    let source = ScenarioSource {
        scenario_file: "stand.toml".to_owned(),
        scenario_text: SCENARIO.to_owned(),
        airframe_file: "x500.toml".to_owned(),
        airframe_text: X500.to_owned(),
        design_text: None,
        terrain: None,
    };
    let loaded = source.load().map_err(FlyError::State)?;
    let mut session = AnySession::new(&loaded.flyable, loaded.craft())?;
    for step in 0..100_u32 {
        let lift = 0.6 + f64::from(step) / 1000.0;
        session.drive(&all(lift))?;
        session.step(7)?;
    }
    let log = record_session(&source, &loaded.flyable, &session);
    Ok((log, session.state_hash()))
}

#[test]
fn the_log_flies_the_run_again_without_the_autopilot() {
    let (log, hash) = driven().expect("flies");
    assert_eq!((log.ticks, log.inputs.len()), (700, 100));
    let report = replay_run("run.json", &log).expect("flies");
    assert_eq!((report.ticks, report.divergence), (700, None));
    let mut last = 0;
    watch_run("run.json", &log, &mut |session| last = session.state_hash()).expect("the same");
    assert_eq!(last, hash);
    // The scenario alone leaves the motors still.
    let (scenario, airframe) = loaded(SCENARIO).expect("loads");
    let alone = fly_recorded(&scenario, &airframe, &InputLog::with_capacity(0), 700);
    assert_ne!(alone.expect("flies").final_hash, hash);
}

#[test]
fn a_log_with_an_impossible_output_is_refused() {
    let (mut log, _) = driven().expect("flies");
    let mut last = log.inputs.last().copied().expect("driven");
    last.command = Input::Autopilot(all(1.2)).into();
    log.inputs.push(last);
    let refused = match replay_run("run.json", &log) {
        Err(ReplayError::Log(EngineError::Config { path, reason, .. })) => {
            Some((path.to_string(), reason))
        }
        _ => None,
    };
    let why = "an autopilot's output for a motor is from 0 to 1; found 1.2 for motor 0";
    let wanted = ("inputs[100].command".to_owned(), why.to_owned());
    assert_eq!(refused, Some(wanted));
}

/// A ramp that waits for a second.
const LAUNCH: &str = "[launch]\n\
    push = { bungee = { force_n = 130.0, end_force_n = 10.0, stroke_m = 6.0 } }\n\
    climb_deg = 15.0\n\
    wait_s = 1.0\n\
    [[route]]\n";

/// The X8 in level flight along a line that turns right after 100 m.
const WING: &str = "schema_version = 1\n\
    kind = \"route\"\n\
    name = \"straight-on\"\n\
    airframe = \"x8.toml\"\n\
    duration_s = 12.0\n\
    start_m = [0.0, 0.0, -100.0]\n\
    airspeed_m_s = 18.0\n\
    [[route]]\n\
    waypoint = { position_m = [100.0, 0.0, -100.0] }\n\
    [[route]]\n\
    waypoint = { position_m = [100.0, 600.0, -100.0] }\n\
    [[route]]\n\
    loiter = { center_m = [100.0, 900.0, -100.0], radius_m = 100.0 }\n\
    [[assertions]]\n\
    cross_track = { max_m = 1.0 }\n";

fn wing(scenario: &str) -> Result<(ScenarioSource, AnySession), FlyError> {
    let source = ScenarioSource {
        scenario_file: "route.toml".to_owned(),
        scenario_text: scenario.to_owned(),
        airframe_file: "x8.toml".to_owned(),
        airframe_text: X8.to_owned(),
        design_text: None,
        terrain: None,
    };
    let loaded = source.load().map_err(FlyError::State)?;
    let session = AnySession::new(&loaded.flyable, loaded.craft())?;
    Ok((source, session))
}

/// What the aircraft of `session` has under the name of a state variable.
fn value(session: &AnySession, name: &str) -> Option<f64> {
    let mut named = fields().zip(session.snapshot());
    named
        .find(|(field, _)| field.name == name)
        .map(|(_, value)| value)
}

fn steering(throttle: f64, surfaces: [f64; 2]) -> Actuators {
    let mut outputs = motors([throttle, 0.0, 0.0, 0.0]);
    let own = outputs.surfaces.iter_mut().zip(surfaces);
    own.for_each(|(slot, surface)| *slot = surface);
    outputs
}

#[test]
fn control_surfaces_go_to_their_share_of_the_range() {
    // The left elevon goes 20 degrees up and only 10 down.
    let uneven = X8.replacen(
        "max_deflection = { value = 20,",
        "max_deflection = { value = 10,",
        1,
    );
    let airframe = load_airframe("x8.toml", &uneven).expect("loads").airframe;
    let scenario = load_route("route.toml", WING).expect("loads");
    let mut session = RouteSession::new(&scenario, &airframe).expect("starts");
    let held = |flight: &RouteSession| {
        let [left, right, ..] = flight.flight().plant().held().surfaces_rad;
        [left, right].map(f64::to_degrees)
    };
    for (given, wanted) in [
        ([0.5, -0.5], [5.0, -10.0]),
        ([-1.0, 1.0], [-20.0, 20.0]),
        ([0.0, 0.0], [0.0, 0.0]),
    ] {
        session.drive(&steering(0.25, given)).expect("in range");
        assert_eq!(session.step(1).expect("finite"), 1);
        let found = held(&session);
        let off = found
            .iter()
            .zip(wanted)
            .map(|(own, own_wanted)| own - own_wanted);
        assert!(off.into_iter().all(|by| by.abs() < 1e-12), "{found:?}");
        let duty = session.flight().plant().held().duty;
        assert_eq!(duty.to_bits(), 0.25_f64.to_bits());
    }
}

#[test]
fn an_impossible_surface_is_refused_by_its_number() {
    let (_, mut session) = wing(WING).expect("starts");
    for bad in [-1.001, 1.001, f64::NAN] {
        let refused = session.drive(&steering(0.5, [1.0, bad]));
        let found = match refused {
            Err(FlyError::Output(OutputError::Surface { index, .. })) => Some(index),
            _ => None,
        };
        assert_eq!(found, Some(1), "{bad}");
    }
    assert!(session.inputs().events().is_empty());
    let error = OutputError::Surface {
        index: 1,
        value: -1.5,
    };
    assert_eq!(
        error.to_string(),
        "an autopilot's output for a control surface is from -1 to 1; found -1.5 for surface 1"
    );
}

/// The route goes on past its first waypoint although the aircraft does not turn there.
#[test]
fn a_driven_flight_is_measured_against_the_route() {
    let (_, mut session) = wing(WING).expect("starts");
    session.drive(&steering(0.5, [0.0, 0.0])).expect("in range");
    assert_eq!(session.step(8000).expect("finite"), 8000);
    let past = value(&session, "north").map_or(0.0, |x| x - 100.0);
    assert!(past > 25.0, "{past}");
    let verdicts = session.flown().verdicts;
    let [verdict] = verdicts.as_slice() else {
        panic!("one check: {verdicts:?}");
    };
    assert!((verdict.worst - past).abs() < 1.0, "{verdict:?}, {past}");
    let row = TELEMETRY_FIELDS.into_iter().zip(session.telemetry());
    // Where it should be on the route is known, but not how it is to get there.
    let setpoints = row.filter(|(field, _)| field.name.contains("setpoint"));
    let known = setpoints.filter(|(_, own)| !own.is_nan());
    let known: Vec<_> = known.map(|(field, _)| field.name).collect();
    assert!(
        known.iter().all(|name| name.starts_with("position")) && known.len() == 3,
        "{known:?}"
    );
}

#[test]
fn a_driven_route_flies_again_from_its_log() {
    let (source, mut session) = wing(WING).expect("starts");
    for step in 0..100_u32 {
        let up = f64::from(step % 7) / -20.0;
        session.drive(&steering(0.5, [up, up])).expect("in range");
        assert_eq!(session.step(3).expect("finite"), 3);
    }
    let pilot = Input::Pilot(PilotCommand::Angle(Sticks::default()));
    assert!(matches!(session.give(pilot), Err(FlyError::Unpiloted)));
    let loaded = source.load().expect("loads");
    let mut log = record_session(&source, &loaded.flyable, &session);
    assert_eq!((log.ticks, log.inputs.len()), (300, 100));
    let report = replay_run("run.json", &log).expect("flies");
    assert_eq!((report.ticks, report.divergence), (300, None));
    let mut last = log.inputs.last().copied().expect("driven");
    last.command = pilot.into();
    log.inputs.push(last);
    let refused = match replay_run("run.json", &log) {
        Err(ReplayError::Log(EngineError::Config { path, reason, .. })) => {
            Some((path.to_string(), reason))
        }
        _ => None,
    };
    let wanted = ("inputs[100].command", "a route has no pilot");
    assert_eq!(refused, Some((wanted.0.to_owned(), wanted.1.to_owned())));
}

/// The log of an aircraft without control surfaces does not speak of them.
#[test]
fn the_log_names_surfaces_only_where_they_move() {
    let written = |outputs: Actuators| {
        let input = LoggedCommand::from(Input::Autopilot(outputs));
        toml::to_string(&input).expect("serializes")
    };
    assert!(!written(all(0.5)).contains("surfaces"));
    let moved = steering(0.5, [0.0, -0.25]);
    let text = written(moved);
    assert!(text.contains("surfaces = [0.0, -0.25"), "{text}");
    let read: LoggedCommand = toml::from_str(&written(all(0.5))).expect("reads back");
    assert_eq!(read, Input::Autopilot(all(0.5)).into());
}

/// An autopilot decides on the motor even in the launcher, where the controller may not.
#[test]
fn a_launcher_leaves_the_motor_to_an_autopilot() {
    let launched = WING.replacen("[[route]]\n", LAUNCH, 1);
    let (_, mut session) = wing(&launched).expect("starts");
    session.drive(&steering(0.3, [0.0, 0.0])).expect("in range");
    assert_eq!(session.step(900).expect("finite"), 900);
    assert!(value(&session, "command_0").is_some_and(|own| own > 0.0));
    let speed =
        ["velocity_north", "velocity_east", "velocity_down"].map(|name| value(&session, name));
    assert_eq!(speed, [Some(0.0); 3], "it waits");
    assert_eq!(session.step(1000).expect("finite"), 1000);
    assert!(value(&session, "north").is_some_and(|x| x > 1.0));
}
