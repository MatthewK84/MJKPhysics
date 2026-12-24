//! A flight's telemetry (#40): each number against the state, the airframe and the controller it
//! comes from, and NaN for what a flight does not have.

use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_env::G0_M_S2;
use mjk_math::{Body, Rotation, Vec3, World};
use mjk_sim::config::{Airframe, GEOMETRIC_SE3, load_airframe, load_scenario};
use mjk_sim::log::Channel;
use mjk_sim::scenario::Session;
use mjk_sim::snapshot::fields;
use mjk_sim::telemetry::TELEMETRY_FIELDS;

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");

/// Three seconds that start in hover, 10 m up.
const HOVER: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"instruments\"\n\
    airframe = \"airframe.toml\"\n\
    rotor_model = \"coefficients\"\n\
    duration_s = 3.0\n\
    start_m = [0.0, 0.0, -10.0]\n\
    cruise_m_s = 2.0\n\
    [[mission]]\n\
    hold = { duration_s = 3.0 }\n";

/// 0.5 s in, the vehicle moves north, east and down, and is turned about all axes.
const EVENTS: &str = "[[events]]\n\
    push = { time_s = 0.5, velocity_m_s = [3.0, 4.0, 1.0] }\n\
    [[events]]\n\
    knock = { time_s = 0.5, axis = [0.6, 0.0, 0.8], angle_deg = 25.0 }\n";

fn airframe(text: &str) -> Option<Airframe> {
    let loaded = load_airframe("airframe.toml", text).ok()?;
    Some(loaded.airframe)
}

fn session(airframe_text: &str, events: &str) -> Option<Session> {
    let scenario = load_scenario("instruments.toml", &format!("{HOVER}{events}")).ok()?;
    Session::new(&scenario, &airframe(airframe_text)?).ok()
}

/// The number called `name` among `channels` and their `values`; infinity, which no test accepts, if
/// there is none.
fn called(name: &str, channels: impl Iterator<Item = Channel>, values: &[f64]) -> f64 {
    let mut named = channels.zip(values);
    let found = named.find(|(channel, _)| channel.name == name);
    found.map_or(f64::INFINITY, |(_, value)| *value)
}

/// The number called `name` in the telemetry of `session`.
fn shown(session: &Session, name: &str) -> f64 {
    called(name, TELEMETRY_FIELDS.into_iter(), &session.telemetry())
}

/// The number called `name` in the state of `session`.
fn state(session: &Session, name: &str) -> f64 {
    called(name, fields(), &session.snapshot())
}

/// The four numbers called `name` and a rotor's number.
fn rotors(session: &Session, name: &str) -> [f64; 4] {
    [0, 1, 2, 3].map(|rotor| shown(session, &format!("{name}_{rotor}")))
}

/// The three numbers called `roll`, `pitch` and `yaw`, and `end`.
fn axes(session: &Session, end: &str) -> [f64; 3] {
    ["roll", "pitch", "yaw"].map(|axis| shown(session, &format!("{axis}{end}")))
}

#[test]
fn a_hover_is_level_still_and_carried_by_its_rotors() {
    let session = session(EXAMPLE, "").expect("starts");
    assert!(axes(&session, "").iter().all(|angle| angle.abs() < 1e-15));
    assert!(shown(&session, "airspeed") < 1e-15);
    assert!(shown(&session, "ground_speed") < 1e-15);
    let weight = airframe(EXAMPLE)
        .expect("the airframe loads")
        .mass
        .mass_kg()
        * G0_M_S2;
    let thrust: f64 = rotors(&session, "rotor_thrust").iter().sum();
    // At 10 m the ground still adds a hundred-thousandth, Eq. (ROTF-18).
    let more = thrust / weight - 1.0;
    assert!((0.0..2e-5).contains(&more), "{thrust} N for {weight} N");
    // The controller has not run yet, so it holds no attitude.
    assert!(
        axes(&session, "_setpoint")
            .iter()
            .all(|angle| angle.is_nan())
    );
}

#[test]
fn the_rotors_draw_what_the_battery_gives() {
    let mut session = session(EXAMPLE, EVENTS).expect("starts");
    assert_eq!(session.step(560).expect("finite"), 560);
    let currents = rotors(&session, "rotor_current");
    let sum: f64 = currents.iter().sum();
    let battery = state(&session, "battery_current");
    assert!((sum - battery).abs() < 1e-9 * battery, "{sum} A");
    let first = currents.first().copied().expect("four");
    assert!(currents.iter().any(|current| (current - first).abs() > 0.1));
}

#[test]
fn speeds_and_angles_are_the_states() {
    let mut session = session(EXAMPLE, EVENTS).expect("starts");
    assert_eq!(session.step(500).expect("finite"), 500);
    // Over the last tick the vehicle has barely moved from what the push and knock left.
    let [north, east, down] =
        ["velocity_north", "velocity_east", "velocity_down"].map(|name| state(&session, name));
    let ground = shown(&session, "ground_speed");
    assert!((ground - (north * north + east * east).sqrt()).abs() < 1e-12);
    assert!((ground - 5.0).abs() < 0.05, "{ground} m/s");
    let air = shown(&session, "airspeed");
    assert!((air * air - ground * ground - down * down).abs() < 1e-10);
    assert!((down - 1.0).abs() < 0.05, "{down} m/s");
    let turn_rad: Vec3<Body> = Vec3::new(0.6, 0.0, 0.8) * 25.0_f64.to_radians();
    let wanted = Rotation::<World, Body>::identity()
        .plus(turn_rad)
        .to_euler();
    let found = axes(&session, "");
    for (angle, expected) in found
        .iter()
        .zip([wanted.roll_rad, wanted.pitch_rad, wanted.yaw_rad])
    {
        assert!((angle - expected).abs() < 0.01, "{found:?}, not {wanted:?}");
        assert!(expected.abs() > 0.02, "{wanted:?}");
    }
}

#[test]
fn a_pilot_in_angle_mode_sees_the_tilt_asked_for_and_in_acro_only_rates() {
    let mut session = session(EXAMPLE, "").expect("starts");
    let sticks = Sticks {
        roll: 0.5,
        pitch: -0.25,
        yaw: 0.0,
        throttle: 0.0,
    };
    session
        .command(PilotCommand::Angle(sticks))
        .expect("a pilot flies it");
    assert_eq!(session.step(1500).expect("finite"), 1500);
    let asked = axes(&session, "_setpoint");
    let is = axes(&session, "");
    assert!(asked[0] > 0.1 && asked[1] < -0.05, "{asked:?}");
    for (wanted, found) in asked.iter().zip(is) {
        assert!((wanted - found).abs() < 0.02, "{found} of {wanted} rad");
    }
    let rates_rad_s = Vec3::new(0.3, -0.2, 0.1);
    session
        .command(PilotCommand::Acro {
            rates_rad_s,
            throttle: 0.0,
        })
        .expect("a pilot flies it");
    assert_eq!(session.step(40).expect("finite"), 40);
    assert!(
        axes(&session, "_setpoint")
            .iter()
            .all(|angle| angle.is_nan())
    );
    let rates = axes(&session, "_rate_setpoint").map(f64::to_bits);
    assert_eq!(rates, [0.3, -0.2, 0.1].map(f64::to_bits));
}

#[test]
fn what_a_flight_does_not_have_is_not_a_number() {
    let lagging = session(CRAZYFLIE, "").expect("starts");
    assert!(rotors(&lagging, "rotor_current").iter().all(|a| a.is_nan()));
    assert!(rotors(&lagging, "rotor_thrust").iter().all(|n| *n > 0.05));

    let mut airframe = airframe(EXAMPLE).expect("the airframe loads");
    let table = airframe.controller.as_mut().expect("a controller");
    table.kind = GEOMETRIC_SE3.to_owned();
    table.gains.clear();
    let scenario = load_scenario("instruments.toml", HOVER).expect("the scenario loads");
    let mut geometric = Session::new(&scenario, &airframe).expect("starts");
    assert_eq!(geometric.step(10).expect("finite"), 10);
    let attitude = axes(&geometric, "_setpoint");
    assert!(attitude.iter().all(|angle| angle.abs() < 0.01));
    let rates = axes(&geometric, "_rate_setpoint");
    assert!(rates.iter().all(|rate| rate.is_nan()));
}
