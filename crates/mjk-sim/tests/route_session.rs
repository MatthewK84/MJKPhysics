//! A route in flight, as a front end reads it (#52): the state's numbers against the aircraft they
//! come from, the telemetry against the laws of motion, and the size of a step.

use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_env::G0_M_S2;
use mjk_math::Vec3;
use mjk_sim::config::load_airframe;
use mjk_sim::flight::fixed_wing::motion;
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::route::RouteSession;
use mjk_sim::run_log::{ScenarioSource, record_session, replay_run};
use mjk_sim::scenario::FlyError;
use mjk_sim::snapshot::{LEN, Snapshot, check_finite, fields};
use mjk_sim::telemetry::TELEMETRY_FIELDS;

const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const QUADROTOR: &str = include_str!("../../../airframes/example-quadrotor.toml");
const HOVER: &str = include_str!("../../../scenarios/hover.toml");
const RECTANGLE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");

type Failure = Box<dyn std::error::Error>;

fn source(text: &str, airframe: &str) -> ScenarioSource {
    ScenarioSource {
        scenario_file: "flight.toml".to_owned(),
        scenario_text: text.to_owned(),
        airframe_file: "airframe.toml".to_owned(),
        airframe_text: airframe.to_owned(),
        design_text: None,
        terrain: None,
    }
}

fn start(source: &ScenarioSource) -> Result<(Flyable, AnySession), Failure> {
    let flyable = Flyable::load(&source.scenario_file, &source.scenario_text)?;
    let airframe = load_airframe(&source.airframe_file, &source.airframe_text)?.airframe;
    let session = AnySession::new(&flyable, &airframe).map_err(|error| error.to_string())?;
    Ok((flyable, session))
}

/// The X8 on its rectangle, `ticks` in.
fn rectangle(ticks: u32) -> Result<Box<RouteSession>, Failure> {
    let (_, mut session) = start(&source(RECTANGLE, X8))?;
    session.step(ticks).map_err(|error| error.to_string())?;
    match session {
        AnySession::Route(route) => Ok(route),
        AnySession::Scenario(_) => Err("a route".into()),
    }
}

/// The number called `name` in the state of `session`; infinity if there is none.
fn state(session: &RouteSession, name: &str) -> f64 {
    let row = session.snapshot();
    let mut named = fields().zip(row);
    let found = named.find(|(channel, _)| channel.name == name);
    found.map_or(f64::INFINITY, |(_, value)| value)
}

/// The same in its telemetry.
fn shown(session: &RouteSession, name: &str) -> f64 {
    let mut named = TELEMETRY_FIELDS.iter().zip(session.telemetry());
    let found = named.find(|(channel, _)| channel.name == name);
    found.map_or(f64::INFINITY, |(_, value)| value)
}

fn vector(session: &RouteSession, names: [&str; 3]) -> [f64; 3] {
    names.map(|name| shown(session, name))
}

#[test]
fn the_surfaces_shown_are_the_simulated_ones() -> Result<(), Failure> {
    // In the first turn, where the elevons are apart.
    let session = rectangle(35_000)?;
    let simulated = session.flight().plant().surfaces_rad(session.state());
    let drawn: Vec<f64> = (0..8)
        .map(|index| state(&session, &format!("surface_angle_{index}")))
        .collect();
    assert_eq!(drawn, simulated.to_vec());
    assert!((simulated[0] - simulated[1]).abs() > 1e-4, "{simulated:?}");
    assert_eq!(
        simulated.iter().filter(|angle| angle.abs() > 0.0).count(),
        2
    );
    Ok(())
}

#[test]
fn the_propeller_turns_at_its_speed() -> Result<(), Failure> {
    let mut session = rectangle(35_000)?;
    let [speed, angle] = ["rotor_speed_0", "rotor_angle_0"].map(|name| state(&session, name));
    assert!((300.0..900.0).contains(&speed), "{speed} rad/s");
    session.step(1).map_err(|error| error.to_string())?;
    let [later, turned] = ["rotor_speed_0", "rotor_angle_0"].map(|name| state(&session, name));
    assert!((turned - angle - 0.0005 * (speed + later)).abs() < 1e-9);
    assert!((state(&session, "time") - 35.001).abs() < 1e-12);
    let duty = session.flight().plant().held().duty;
    assert_eq!(Some(state(&session, "command_0")), Some(duty));
    assert!((0.2..0.9).contains(&duty));
    for name in ["rotor_speed_1", "command_1", "rotor_angle_3"] {
        assert!(state(&session, name).abs() < 1e-300, "{name}");
    }
    let supply = [
        state(&session, "bus_voltage"),
        state(&session, "battery_current"),
    ];
    let bus = session
        .flight()
        .plant()
        .bus(session.state())
        .ok_or("a bus")?;
    assert_eq!(supply.to_vec(), vec![bus.voltage_v, bus.current_a]);
    let charge = session.state().power.battery.charge_drawn_a_s;
    assert_eq!(Some(state(&session, "charge_drawn")), Some(charge));
    Ok(())
}

/// The air's force and the weight give the acceleration between two ticks.
#[test]
fn the_loads_shown_move_the_aircraft() -> Result<(), Failure> {
    let mut session = rectangle(35_000)?;
    let force = vector(
        &session,
        ["aero_force_north", "aero_force_east", "aero_force_down"],
    );
    let before = session.state().body.velocity;
    session.step(1).map_err(|error| error.to_string())?;
    let gained = (session.state().body.velocity - before) * 1000.0;
    let mass_kg = load_airframe("x8.toml", X8)?.airframe.mass.mass_kg();
    let expected = Vec3::from_array(force) * (1.0 / mass_kg) + Vec3::new(0.0, 0.0, G0_M_S2);
    assert!((gained - expected).norm() < 0.02, "{gained:?} {expected:?}");
    let moment = vector(
        &session,
        ["aero_moment_x", "aero_moment_y", "aero_moment_z"],
    );
    let loads = session
        .flight()
        .plant()
        .loads(session.state())
        .ok_or("loads")?;
    assert_eq!(moment.to_vec(), loads.total.moment_b.to_array().to_vec());
    // The thrust is the propeller's force, which is forward.
    let push = vector(
        &session,
        ["rotor_force_x_0", "rotor_force_y_0", "rotor_force_z_0"],
    );
    assert_eq!(push.to_vec(), loads.push.force_b.to_array().to_vec());
    assert!((shown(&session, "rotor_thrust_0") - push[0]).abs() < 1e-9 && push[0] > 1.0);
    assert_eq!(
        Some(shown(&session, "rotor_current_0")),
        Some(state(&session, "battery_current"))
    );
    Ok(())
}

#[test]
fn the_instruments_show_what_is_asked_and_flown() -> Result<(), Failure> {
    // On a straight, where the attitude has settled.
    let session = rectangle(10_000)?;
    let asked = session.flight().asked();
    let wanted = vector(&session, ["roll_setpoint", "pitch_setpoint", "airspeed"]);
    assert_eq!(
        wanted.get(..2),
        Some([asked.roll_rad, asked.pitch_rad].as_slice())
    );
    assert!((wanted[2] - 18.0).abs() < 0.5);
    let flown = vector(&session, ["roll", "pitch", "ground_speed"]);
    assert!((flown[0] - wanted[0]).abs() < 0.1 && (flown[1] - wanted[1]).abs() < 0.05);
    let down = session.state().body.velocity.z;
    let square = wanted[2] * wanted[2] - flown[2] * flown[2];
    assert!((square - down * down).abs() < 1e-9);
    let rates = vector(
        &session,
        [
            "roll_rate_setpoint",
            "pitch_rate_setpoint",
            "yaw_rate_setpoint",
        ],
    );
    let own = session.flight().loops().rate_setpoint();
    assert_eq!(rates.to_vec(), own.to_array().to_vec());
    // What an aircraft with one propeller and one air force does not have.
    for name in [
        "yaw_setpoint",
        "rotor_thrust_1",
        "rotor_current_3",
        "rotor_force_z_2",
        "drag_x",
    ] {
        assert!(shown(&session, name).is_nan(), "{name}");
    }
    Ok(())
}

/// Where the aircraft is told to be is as far away as its errors say, on the route.
#[test]
fn the_place_asked_for_is_the_nearest_on_the_route() -> Result<(), Failure> {
    let names = [
        "position_setpoint_north",
        "position_setpoint_east",
        "position_setpoint_down",
    ];
    for ticks in [10_000, 35_000] {
        let session = rectangle(ticks)?;
        let autopilot = session.flight().autopilot().ok_or("an autopilot")?;
        let errors = autopilot.errors(&motion(session.state()));
        let away = Vec3::from_array(vector(&session, names)) - session.state().body.position;
        assert!((libm::hypot(away.x, away.y) - errors.right_m.abs()).abs() < 1e-9);
        assert!((away.z - errors.above_m).abs() < 1e-12);
        assert!(errors.right_m.abs() > 1e-3, "{errors:?}");
    }
    Ok(())
}

#[test]
fn nothing_is_asked_for_before_the_first_tick() -> Result<(), Failure> {
    let session = rectangle(0)?;
    let names = ["roll_setpoint", "pitch_setpoint", "roll_rate_setpoint"];
    assert!(vector(&session, names).iter().all(|value| value.is_nan()));
    assert!(shown(&session, "position_setpoint_down").is_finite());
    let one = rectangle(1)?;
    assert!(vector(&one, names).iter().all(|value| value.is_finite()));
    Ok(())
}

#[test]
fn the_size_of_a_step_changes_nothing() -> Result<(), Failure> {
    let text = RECTANGLE.replacen("duration_s = 240.0", "duration_s = 2.0", 1);
    let flight = source(text.split("[[assert").next().unwrap_or_default(), X8);
    let (flyable, mut whole) = start(&flight)?;
    let (_, mut uneven) = start(&flight)?;
    assert_eq!(whole.step(5000).map_err(|error| error.to_string())?, 2000);
    let at_first = uneven.state_hash();
    let mut flown = 0;
    for ticks in [16, 17].into_iter().cycle().take(200) {
        flown += uneven.step(ticks).map_err(|error| error.to_string())?;
    }
    assert_eq!(flown, 2000);
    assert!(whole.finished() && uneven.finished());
    assert_eq!(whole.state_hash(), uneven.state_hash());
    assert_ne!(whole.state_hash(), at_first);
    assert_eq!(whole.snapshot().to_vec(), uneven.snapshot().to_vec());
    let bits = |session: &AnySession| session.telemetry().map(f64::to_bits);
    assert_eq!(bits(&whole), bits(&uneven));
    // Its log flies again.
    let log = record_session(&flight, &flyable, &whole);
    assert_eq!((log.ticks, log.inputs.len()), (2000, 0));
    let report = replay_run("log.json", &log).map_err(|error| error.to_string())?;
    assert_eq!(report.divergence, None);
    Ok(())
}

#[test]
fn a_route_takes_no_pilot_and_a_scenario_does() -> Result<(), Failure> {
    let hold = PilotCommand::Position(Sticks {
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        throttle: 0.0,
    });
    let (_, mut route) = start(&source(RECTANGLE, X8))?;
    let refused = route.command(hold);
    assert!(matches!(refused, Err(FlyError::Unpiloted)), "{refused:?}");
    assert_eq!(
        FlyError::Unpiloted.to_string(),
        "a route cannot be flown by hand yet"
    );
    assert!(route.commands().is_none() && route.touchdown().is_none());
    let (flyable, mut scenario) = start(&source(HOVER, QUADROTOR))?;
    assert!(scenario.command(hold).is_ok());
    assert_eq!(scenario.commands().map(|log| log.events().len()), Some(1));
    assert_eq!(scenario.step(20).map_err(|error| error.to_string())?, 20);
    assert!(!scenario.finished());
    assert_eq!(scenario.flown().ticks, 20);
    let log = record_session(&source(HOVER, QUADROTOR), &flyable, &scenario);
    assert_eq!((log.scenario.as_str(), log.inputs.len()), ("hover", 1));
    Ok(())
}

#[test]
fn a_piloted_scenario_says_where_it_came_down() -> Result<(), Failure> {
    let (_, mut session) = start(&source(HOVER, QUADROTOR))?;
    session.step(9000).map_err(|error| error.to_string())?;
    let fall = PilotCommand::Angle(Sticks {
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        throttle: -1.0,
    });
    session.command(fall).map_err(|error| error.to_string())?;
    let flown = session.step(5000).map_err(|error| error.to_string())?;
    let down = session.touchdown().ok_or("came down")?;
    assert_eq!(down.tick, 9000 + u64::from(flown));
    Ok(())
}

#[test]
fn a_number_that_is_not_finite_is_named_with_its_time() {
    let mut row: Snapshot = [0.0; LEN];
    row[0] = 1.5;
    assert!(check_finite(&row).is_ok());
    if let Some(last) = row.last_mut() {
        *last = f64::NAN;
    }
    let error = check_finite(&row).err().map(|error| error.to_string());
    let message = error.unwrap_or_default();
    assert!(
        message.contains("surface_angle_7") && message.contains("1.5"),
        "{message}"
    );
}

/// A route's ground is under the aircraft: it needs shapes that touch it, and its memory counts in
/// the fingerprint of a flight it does not change.
#[test]
fn a_route_can_have_ground() -> Result<(), Failure> {
    let over = format!("{RECTANGLE}\n[ground]\nfriction = 0.5\n");
    let (_, mut alone) = start(&source(RECTANGLE, X8))?;
    let (_, mut above) = start(&source(&over, X8))?;
    for session in [&mut alone, &mut above] {
        session.step(100).map_err(|error| error.to_string())?;
    }
    let (alone, above) = (alone.flown(), above.flown());
    assert_eq!(alone.log, above.log);
    assert_ne!(alone.final_hash, above.final_hash);
    let bare = X8.split("[collision]").next().unwrap_or_default();
    let refused = start(&source(&over, bare)).err().ok_or("a refusal")?;
    assert!(refused.to_string().contains("[collision]"), "{refused}");
    Ok(())
}
