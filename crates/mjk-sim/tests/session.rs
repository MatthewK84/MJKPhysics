//! A scenario flown a few ticks at a time (#32): the same flight as [`fly`], tick for tick,
//! whatever the steps; the snapshot's fields; and the error a state that is not finite gives.

use mjk_core::EngineError;
use mjk_math::Vec3;
use mjk_sim::config::{Action, Airframe, Event, Scenario, load_airframe, load_scenario};
use mjk_sim::scenario::{FlyError, Session, fly};
use mjk_sim::snapshot::{LEN, Snapshot, fields, first_not_finite};

const AIRFRAME: &str = include_str!("../../../airframes/example-quadrotor.toml");

/// Three seconds of hover, 10 m up, pushed and knocked on the way.
const SCENARIO: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"nudged\"\n\
    airframe = \"example-quadrotor.toml\"\n\
    rotor_model = \"coefficients\"\n\
    duration_s = 3.0\n\
    start_m = [1.0, 2.0, -10.0]\n\
    cruise_m_s = 2.0\n\
    [[mission]]\n\
    hold = { duration_s = 1.0 }\n\
    [[events]]\n\
    push = { time_s = 0.5, velocity_m_s = [0.0, 1.0, 0.0] }\n\
    [[events]]\n\
    knock = { time_s = 1.25, axis = [1.0, 0.0, 0.0], angle_deg = 20.0 }\n";

fn airframe() -> Option<Airframe> {
    load_airframe("example-quadrotor.toml", AIRFRAME)
        .ok()
        .map(|loaded| loaded.airframe)
}

fn scenario() -> Option<Scenario> {
    load_scenario("nudged.toml", SCENARIO).ok()
}

fn session() -> Option<Session> {
    Session::new(&scenario()?, &airframe()?).ok()
}

/// The value of the field called `name`.
fn field(row: &Snapshot, name: &str) -> Option<f64> {
    fields()
        .zip(row)
        .find(|(channel, _)| channel.name == name)
        .map(|(_, value)| *value)
}

#[test]
fn uneven_steps_fly_the_same_flight_as_the_command_line() {
    let whole = fly(
        &scenario().expect("the scenario loads"),
        &airframe().expect("the airframe loads"),
    )
    .expect("flies");
    let mut session = session().expect("starts");
    let mut hashes = Vec::new();
    // Steps of 1, 2, 3, … ticks, cut at each checkpoint.
    let mut size = 0;
    for _ in 0..3000 {
        if session.finished() {
            break;
        }
        if session.tick().is_multiple_of(1000) {
            hashes.push(session.state_hash());
        }
        size = size % 37 + 1;
        let to_checkpoint = 1000 - u32::try_from(session.tick() % 1000).expect("small");
        let ticks = size.min(to_checkpoint);
        assert_eq!(session.step(ticks).expect("finite"), ticks);
    }
    hashes.push(session.state_hash());
    let recorded: Vec<u64> = whole.checkpoints.iter().map(|point| point.hash).collect();
    assert_eq!(hashes.len(), 4);
    assert_eq!(hashes, recorded);
    assert_eq!(session.state_hash(), whole.final_hash);
}

#[test]
fn a_session_stops_at_the_scenarios_end() {
    let mut session = session().expect("starts");
    assert_eq!(session.tick(), 0);
    assert!(!session.finished());
    assert_eq!(session.step(0).expect("finite"), 0);
    assert_eq!(session.step(2999).expect("finite"), 2999);
    assert!(!session.finished());
    assert_eq!(session.step(u32::MAX).expect("finite"), 1);
    assert_eq!(session.tick(), 3000);
    assert!(session.finished());
    let end = session.state_hash();
    assert_eq!(session.step(10).expect("finite"), 0);
    assert_eq!(session.state_hash(), end);
}

#[test]
fn the_snapshot_holds_the_state_the_rotors_and_the_battery() {
    let mut session = session().expect("starts");
    let start = session.snapshot();
    let at = |row: &Snapshot, name: &str| field(row, name).expect("a field");
    assert_eq!(fields().count(), LEN);
    assert_eq!(LEN, 37);
    assert_eq!(
        [
            at(&start, "time"),
            at(&start, "north"),
            at(&start, "east"),
            at(&start, "down"),
            at(&start, "attitude_w"),
            at(&start, "charge_drawn"),
        ]
        .map(f64::to_bits),
        [0.0, 1.0, 2.0, -10.0, 1.0, 0.0].map(f64::to_bits)
    );
    for rotor in 0..4 {
        let speed = at(&start, &format!("rotor_speed_{rotor}"));
        let command = at(&start, &format!("command_{rotor}"));
        assert!((100.0..2000.0).contains(&speed), "{speed} rad/s");
        assert!((0.1..0.9).contains(&command), "{command}");
    }
    // It has no control surfaces.
    for surface in 0..8 {
        let angle = at(&start, &format!("surface_angle_{surface}"));
        assert_eq!(angle.to_bits(), 0.0_f64.to_bits());
    }
    let volts = at(&start, "bus_voltage");
    let amps = at(&start, "battery_current");
    assert!((9.0..12.6).contains(&volts), "{volts} V");
    assert!((1.0..60.0).contains(&amps), "{amps} A");

    session.step(500).expect("finite");
    let pushed = session.snapshot();
    assert_eq!(at(&pushed, "time").to_bits(), 0.5_f64.to_bits());
    assert!((at(&pushed, "velocity_east") - 1.0).abs() < 1e-3);
    let drawn = at(&pushed, "charge_drawn");
    assert!(
        (drawn - 0.5 * amps).abs() < 0.02 * drawn,
        "{drawn} A·s in half a second at {amps} A"
    );
    // The rotors roll the vehicle back, so left and right run at different speeds.
    session.step(100).expect("finite");
    let correcting = session.snapshot();
    let speeds: Vec<u64> = (0..4)
        .map(|rotor| at(&correcting, &format!("rotor_speed_{rotor}")).to_bits())
        .collect();
    let first = speeds.first().copied();
    assert!(speeds.iter().any(|speed| Some(*speed) != first));
}

#[test]
fn a_state_that_is_not_finite_is_an_error_naming_the_field_and_time() {
    let mut scenario = scenario().expect("the scenario loads");
    scenario.events = vec![Event {
        time_s: 0.04,
        tick: 40,
        action: Action::Push {
            velocity_m_s: Vec3::new(0.0, f64::INFINITY, 0.0),
        },
    }];
    let airframe = airframe().expect("the airframe loads");
    let mut session = Session::new(&scenario, &airframe).expect("starts");
    assert_eq!(session.step(39).expect("finite so far"), 39);
    for _ in 0..2 {
        let error = session.step(10).expect_err("the push is infinite");
        assert!(
            matches!(
                error,
                FlyError::State(EngineError::Numerical {
                    sim_time_s: Some(time_s),
                    quantity: "velocity_east",
                    value,
                }) if (time_s - 0.04).abs() < 1e-12 && value.is_infinite()
            ),
            "{error}"
        );
        assert_eq!(session.tick(), 40);
    }
}

#[test]
fn every_field_is_checked_and_the_first_bad_one_reported() {
    let good = [0.0; LEN];
    assert_eq!(first_not_finite(&good), None);
    for (place, channel) in fields().enumerate() {
        let mut row = good;
        for slot in row.iter_mut().skip(place) {
            *slot = f64::NAN;
        }
        let found = first_not_finite(&row).map(|(field, _)| field);
        assert_eq!(found, Some(channel));
    }
}

#[test]
fn a_session_needs_a_quadrotor() {
    let mut tricopter = airframe().expect("the airframe loads");
    tricopter.rotors.pop();
    let refused = Session::new(&scenario().expect("the scenario loads"), &tricopter).err();
    assert!(matches!(refused, Some(FlyError::Rotors { found: 3 })));
}

#[test]
fn rotors_turn_as_far_as_their_speeds_add_up_to() {
    let mut session = session().expect("starts");
    let at = |row: &Snapshot, name: &str| field(row, name).expect("a field");
    let hover_rad_s = at(&session.snapshot(), "rotor_speed_0");
    let mut turned = [0.0; 4];
    // Past the push and the knock, which change the speeds.
    for _ in 0..1500 {
        let before = session.snapshot();
        session.step(1).expect("finite");
        let after = session.snapshot();
        for (rotor, angle) in turned.iter_mut().enumerate() {
            let name = format!("rotor_speed_{rotor}");
            *angle += f64::midpoint(at(&before, &name), at(&after, &name)) * 0.001;
        }
    }
    let end = session.snapshot();
    for (rotor, angle) in turned.iter().enumerate() {
        let found = at(&end, &format!("rotor_angle_{rotor}"));
        assert!(
            (found - angle).abs() < 1e-9 * angle,
            "{found} rad, not {angle}"
        );
    }
    let [first, ..] = turned;
    let steady = 1.5 * hover_rad_s;
    assert!((first - steady).abs() > 0.1, "the knock changes the speeds");
}

#[test]
fn rotors_turn_the_same_whatever_the_steps() {
    let [mut one, mut many] = [session(), session()].map(|session| session.expect("starts"));
    one.step(1000).expect("finite");
    for _ in 0..100 {
        many.step(10).expect("finite");
    }
    let at = |session: &Session| field(&session.snapshot(), "rotor_angle_2").map(f64::to_bits);
    assert_eq!(at(&one), at(&many));
}
