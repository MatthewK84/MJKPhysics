//! A flight whose motors an autopilot outside the engine drives
//! ([#74](https://github.com/MatthewK84/MJKPhysics/issues/74)): when its outputs count, who gives way to
//! whom, and that they fly the run again without it.

use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_core::EngineError;
use mjk_dynamics::InputLog;
use mjk_sim::autopilot::{Actuators, Input, OutputError};
use mjk_sim::config::{Airframe, Scenario, load_airframe, load_scenario};
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::run_log::{
    ReplayError, RunLog, ScenarioSource, record_session, replay_run, watch_run,
};
use mjk_sim::scenario::{FlyError, Session, fly_recorded};
use mjk_sim::snapshot::fields;
use mjk_sim::telemetry::TELEMETRY_FIELDS;

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const LANDING: &str = include_str!("../../../scenarios/x500-landing.toml");
const ROUTE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");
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

const fn all(command: f64) -> Actuators {
    Actuators {
        motors: [command; 4],
    }
}

#[test]
fn outputs_count_at_once_and_until_the_next() {
    let (scenario, airframe) = loaded(SCENARIO).expect("loads");
    let mut session = Session::new(&scenario, &airframe).expect("starts");
    assert_eq!(session.step(3).expect("finite"), 3);
    let first = Actuators {
        motors: [0.1, 0.2, 0.3, 0.4],
    };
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
        let motors = [0.0, 1.0, value, value];
        let refused = session.drive(&Actuators { motors });
        let found = match refused {
            Err(FlyError::Output(error)) => Some((error.motor, error.value.to_bits())),
            _ => None,
        };
        assert_eq!(found, Some((2, value.to_bits())));
    }
    assert!(session.inputs().events().is_empty());
    let error = FlyError::Output(OutputError {
        motor: 2,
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
    let route = ROUTE.replacen("name = ", "sensors = true\nname = ", 1);
    let stand = SCENARIO.replacen("name = ", "sensors = true\nname = ", 1);
    for text in [&route, &stand] {
        let flyable = Flyable::load("flight.toml", text).expect("loads");
        let place = flyable.home().expect("it has sensors").place();
        let latitude_deg = place.latitude_rad.to_degrees();
        assert!((latitude_deg - 47.397_742).abs() < 1e-9, "{latitude_deg}");
    }
    for text in [ROUTE, SCENARIO] {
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

#[test]
fn a_route_has_no_motors_to_drive_yet() {
    let route = Flyable::load("x8-rectangle.toml", ROUTE).expect("loads");
    let airframe = load_airframe("x8.toml", X8).expect("loads").airframe;
    let mut session = AnySession::new(&route, &airframe).expect("starts");
    assert!(matches!(session.drive(&all(0.5)), Err(FlyError::Unpiloted)));
    assert!(session.inputs().is_none());
}
