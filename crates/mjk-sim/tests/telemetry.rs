//! A flight's telemetry (#40, #41): each number against the state, the airframe and the controller it
//! comes from, and NaN for what a flight does not have.

use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_env::G0_M_S2;
use mjk_math::{Body, EulerAngles, Rotation, Vec3, World};
use mjk_sim::config::{Airframe, GEOMETRIC_SE3, load_airframe, load_scenario};
use mjk_sim::drawing::Drawing;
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
    // At 10 m the ground still adds a hundred-thousandth, Eq. (BODY-3).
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
    let asked = vector(&geometric, "position_setpoint", NED);
    assert!(close(asked, [0.0, 0.0, -10.0], 1e-12), "{asked:?}");
    let rates = axes(&geometric, "_rate_setpoint");
    assert!(rates.iter().all(|rate| rate.is_nan()));
}

/// The three numbers called `name`, an underscore and each of `ends`.
fn vector(session: &Session, name: &str, ends: [&str; 3]) -> [f64; 3] {
    ends.map(|end| shown(session, &format!("{name}_{end}")))
}

const XYZ: [&str; 3] = ["x", "y", "z"];
const NED: [&str; 3] = ["north", "east", "down"];

/// Rotor `rotor`'s force, body axes, N.
fn rotor_force(session: &Session, rotor: usize) -> Vec3<Body> {
    let [x, y, z] = XYZ.map(|axis| {
        let name = format!("rotor_force_{axis}_{rotor}");
        shown(session, &name)
    });
    Vec3::new(x, y, z)
}

/// The attitude of `session`, from its angles.
fn attitude(session: &Session) -> Rotation<World, Body> {
    let [roll_rad, pitch_rad, yaw_rad] = axes(session, "");
    Rotation::from_euler(EulerAngles {
        roll_rad,
        pitch_rad,
        yaw_rad,
    })
}

/// The sum of the rotors' forces and the drag, and their moment about the center of mass, from where
/// they act on `drawing`.
fn summed(session: &Session, drawing: &Drawing) -> Option<[Vec3<Body>; 2]> {
    let [x, y, z] = vector(session, "drag", XYZ);
    let drag: Vec3<Body> = Vec3::new(x, y, z);
    let mut force = drag;
    let mut moment = drawing.center_of_pressure_m?.cross(drag);
    for rotor in drawing.rotors() {
        let share = rotor_force(session, rotor.index);
        force += share;
        moment += rotor.hub_m.cross(share);
    }
    Some([force, moment])
}

/// Whether each number is less than `within` from the one expected; not if it is NaN.
fn close(found: [f64; 3], expected: [f64; 3], within: f64) -> bool {
    let mut pairs = found.iter().zip(expected);
    pairs.all(|(a, b)| (a - b).abs() < within)
}

#[test]
fn the_rotors_and_the_drag_make_up_the_force_and_moment_of_the_air() {
    let mut session = session(EXAMPLE, EVENTS).expect("starts");
    assert_eq!(session.step(560).expect("finite"), 560);
    let drawing = Drawing::new(&airframe(EXAMPLE).expect("the airframe loads"));
    let [force, moment] = summed(&session, &drawing).expect("has drag");
    let total = vector(&session, "aero_force", NED);
    let expected = attitude(&session).rotate(force).to_array();
    assert!(close(total, expected, 1e-9), "{total:?}, not {expected:?}");
    // This rotor model has no hub moment, so where the forces act gives all of it but the air's torque
    // on the rotors, about their upright axes.
    let [x, y, torque] = vector(&session, "aero_moment", XYZ);
    let found = [x, y, 0.0];
    let level = [moment.x, moment.y, 0.0];
    assert!(moment.x.abs() > 1e-3, "{moment:?}");
    assert!(moment.z.abs() < 1e-9 && torque.abs() > 1e-3, "{torque} N m");
    assert!(close(found, level, 1e-9), "{found:?}, not {level:?}");
}

#[test]
fn a_blade_element_rotor_pushes_sideways_as_well() {
    let text = HOVER.replacen("\"coefficients\"", "\"bemt-oblique\"", 1);
    assert_ne!(text, HOVER);
    let push = "[[events]]\npush = { time_s = 0.002, velocity_m_s = [5.0, 0.0, 0.0] }\n";
    let scenario = load_scenario("instruments.toml", &format!("{text}{push}")).expect("loads");
    let airframe = airframe(EXAMPLE).expect("the airframe loads");
    let mut session = Session::new(&scenario, &airframe).expect("starts");
    assert_eq!(session.step(4).expect("finite"), 4);
    let drawing = Drawing::new(&airframe);
    for rotor in drawing.rotors() {
        let force = rotor_force(&session, rotor.index);
        let along = shown(&session, &format!("rotor_thrust_{}", rotor.index));
        assert!((force.dot(rotor.axis) - along).abs() < 1e-12);
        // Flying north, it is dragged south.
        assert!(force.x < -1e-3, "{force:?}");
    }
    let [force, _] = summed(&session, &drawing).expect("has drag");
    let total = vector(&session, "aero_force", NED);
    let expected = attitude(&session).rotate(force).to_array();
    assert!(close(total, expected, 1e-9), "{total:?}, not {expected:?}");
}

#[test]
fn an_airframe_without_drag_data_has_no_drag_and_a_hover_carries_the_weight() {
    let session = session(CRAZYFLIE, "").expect("starts");
    assert!(vector(&session, "drag", XYZ).iter().all(|n| n.is_nan()));
    let airframe = airframe(CRAZYFLIE).expect("the airframe loads");
    let weight = airframe.mass.mass_kg() * G0_M_S2;
    let [north, east, down] = vector(&session, "aero_force", NED);
    assert!(north.abs() < 1e-12 && east.abs() < 1e-12);
    assert!((down / weight + 1.0).abs() < 1e-4, "{down} N of {weight} N");
}

#[test]
fn the_position_asked_for_is_the_missions_until_a_pilot_flies_by_angles() {
    let asked = |flown: &Session| vector(flown, "position_setpoint", NED);
    let mut session = session(EXAMPLE, "").expect("starts");
    // The controller has not run yet.
    assert!(asked(&session).iter().all(|place| place.is_nan()));
    assert_eq!(session.step(1).expect("finite"), 1);
    let hovering = asked(&session);
    assert!(close(hovering, [0.0, 0.0, -10.0], 1e-12), "{hovering:?}");
    session
        .command(PilotCommand::Angle(Sticks::default()))
        .expect("a pilot flies it");
    assert_eq!(session.step(40).expect("finite"), 40);
    assert!(asked(&session).iter().all(|place| place.is_nan()));
}
