//! A pilot at the sticks (#39): what each mode does with them, how one takes over from a mission
//! and changes modes, where the flight ends, and that the recorded commands fly it again.

use mjk_control::multirotor::{MAX_ACRO_RATE_RAD_S, PilotCommand, Sticks};
use mjk_math::Vec3;
use mjk_sim::autopilot::Input;
use mjk_sim::config::{Airframe, Scenario, load_airframe, load_scenario};
use mjk_sim::flight::vehicle::gains_for;
use mjk_sim::scenario::{FlyError, Session, TICKS_PER_READING, fly, fly_recorded};
use mjk_sim::snapshot::fields;

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");

/// A minute of hover, 20 m up, with a push before anyone takes over.
const SCENARIO: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"high\"\n\
    airframe = \"airframe.toml\"\n\
    rotor_model = \"coefficients\"\n\
    duration_s = 60.0\n\
    start_m = [0.0, 0.0, -20.0]\n\
    cruise_m_s = 2.0\n\
    [[mission]]\n\
    hold = { duration_s = 1.0 }\n\
    [[events]]\n\
    push = { time_s = 0.5, velocity_m_s = [0.0, 0.5, 0.0] }\n";

const RELEASED: Sticks = Sticks {
    roll: 0.0,
    pitch: 0.0,
    yaw: 0.0,
    throttle: 0.0,
};

fn airframe(text: &str) -> Option<Airframe> {
    load_airframe("airframe.toml", text)
        .ok()
        .map(|loaded| loaded.airframe)
}

fn scenario() -> Option<Scenario> {
    load_scenario("high.toml", SCENARIO).ok()
}

fn session(text: &str) -> Option<Session> {
    Session::new(&scenario()?, &airframe(text)?).ok()
}

/// The value now of the field called `name`; not a number if there is none.
fn field(session: &Session, name: &str) -> f64 {
    fields()
        .zip(session.snapshot())
        .find(|(channel, _)| channel.name == name)
        .map_or(f64::NAN, |(_, value)| value)
}

/// Roll, pitch and yaw now, rad.
fn angles(session: &Session) -> [f64; 3] {
    let [w, x, y, z] =
        ["attitude_w", "attitude_x", "attitude_y", "attitude_z"].map(|name| field(session, name));
    let roll = libm::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    let pitch = libm::asin(2.0 * (w * y - z * x));
    let yaw = libm::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    [roll, pitch, yaw]
}

/// Asks for `command` and flies on for `ticks`.
fn hold(session: &mut Session, command: PilotCommand, ticks: u32) {
    assert!(session.command(command).is_ok(), "{command:?}");
    assert_eq!(session.step(ticks).ok(), Some(ticks), "{command:?}");
}

fn near(value: f64, wanted: f64, tolerance: f64) {
    assert!(
        (value - wanted).abs() <= tolerance,
        "{value} is not {wanted} within {tolerance}"
    );
}

/// The rows of `names` now.
fn values<const N: usize>(session: &Session, names: [&str; N]) -> [f64; N] {
    names.map(|name| field(session, name))
}

#[test]
fn position_mode_flies_along_the_heading_and_stops_where_it_is_let_go() {
    for text in [EXAMPLE, CRAZYFLIE, X500] {
        let gains = gains_for(&airframe(text).expect("loads")).expect("flies the cascade");
        let mut flight = session(text).expect("starts");
        let right = Sticks {
            yaw: 1.0,
            ..RELEASED
        };
        hold(&mut flight, PilotCommand::Position(right), 700);
        hold(&mut flight, PilotCommand::Position(RELEASED), 3000);
        let [_, _, heading] = angles(&flight);
        assert!(heading > 0.5, "turned to {heading}");
        let ahead = Sticks {
            pitch: -0.5,
            ..RELEASED
        };
        hold(&mut flight, PilotCommand::Position(ahead), 8000);
        let [north, east] = values(&flight, ["velocity_north", "velocity_east"]);
        let most = gains.max_speed_xy_m_s;
        near(libm::hypot(north, east), 0.5 * most, 0.05 * most);
        near(libm::atan2(east, north), heading, 0.03);
        // The X500's integral takes over 10 s to unwind after 6 m/s.
        hold(&mut flight, PilotCommand::Position(RELEASED), 20_000);
        let place = values(&flight, ["north", "east", "down"]);
        hold(&mut flight, PilotCommand::Position(RELEASED), 5000);
        for (now, before) in values(&flight, ["north", "east", "down"])
            .into_iter()
            .zip(place)
        {
            near(now, before, 0.02);
        }
        near(angles(&flight)[2], heading, 0.01);
    }
}

#[test]
fn full_sticks_in_a_corner_ask_for_no_more_than_one_alone() {
    let gains = gains_for(&airframe(CRAZYFLIE).expect("loads")).expect("flies the cascade");
    let mut flight = session(CRAZYFLIE).expect("starts");
    let corner = Sticks {
        roll: 1.0,
        pitch: 1.0,
        ..RELEASED
    };
    hold(&mut flight, PilotCommand::Position(corner), 8000);
    let [north, east] = values(&flight, ["velocity_north", "velocity_east"]);
    near(
        libm::hypot(north, east),
        gains.max_speed_xy_m_s,
        0.05 * gains.max_speed_xy_m_s,
    );
    // Back and to the right.
    assert!(north < 0.0 && east > 0.0, "{north}, {east}");
    let mut tilted = session(CRAZYFLIE).expect("starts");
    hold(&mut tilted, PilotCommand::Angle(corner), 1500);
    let [roll, pitch, _] = angles(&tilted);
    let each = gains.max_tilt_rad * core::f64::consts::FRAC_1_SQRT_2;
    near(roll, each, 0.02);
    near(pitch, each, 0.02);
}

#[test]
fn altitude_mode_climbs_with_the_throttle_and_holds_the_height_it_is_let_go_at() {
    for text in [EXAMPLE, CRAZYFLIE, X500] {
        let gains = gains_for(&airframe(text).expect("loads")).expect("flies the cascade");
        let mut flight = session(text).expect("starts");
        let up = Sticks {
            throttle: 1.0,
            ..RELEASED
        };
        hold(&mut flight, PilotCommand::Altitude(up), 3000);
        near(-field(&flight, "velocity_down"), gains.max_climb_m_s, 0.2);
        hold(&mut flight, PilotCommand::Altitude(RELEASED), 4000);
        let height = -field(&flight, "down");
        assert!(height > 22.0, "climbed to {height}");
        // Tilting must not cost height.
        let tilted = Sticks {
            roll: 0.5,
            ..RELEASED
        };
        hold(&mut flight, PilotCommand::Altitude(tilted), 3000);
        near(-field(&flight, "down"), height, 0.5);
        near(angles(&flight)[0], 0.5 * gains.max_tilt_rad, 0.03);
        let down = Sticks {
            throttle: -1.0,
            ..RELEASED
        };
        hold(&mut flight, PilotCommand::Altitude(down), 3000);
        near(field(&flight, "velocity_down"), gains.max_descent_m_s, 0.2);
    }
}

#[test]
fn angle_mode_tilts_with_the_sticks_and_levels_when_they_are_let_go() {
    for text in [EXAMPLE, CRAZYFLIE, X500] {
        let gains = gains_for(&airframe(text).expect("loads")).expect("flies the cascade");
        let mut flight = session(text).expect("starts");
        let back = Sticks {
            pitch: 0.5,
            ..RELEASED
        };
        hold(&mut flight, PilotCommand::Angle(back), 1500);
        let [_, pitch, _] = angles(&flight);
        near(pitch, 0.5 * gains.max_tilt_rad, 0.03);
        let turning = Sticks { yaw: 0.5, ..back };
        hold(&mut flight, PilotCommand::Angle(turning), 1500);
        near(
            field(&flight, "yaw_rate"),
            0.5 * gains.max_yaw_rate_rad_s,
            0.15 * gains.max_yaw_rate_rad_s,
        );
        hold(&mut flight, PilotCommand::Angle(RELEASED), 1500);
        let [roll, level, _] = angles(&flight);
        near(roll, 0.0, 0.02);
        near(level, 0.0, 0.02);
    }
}

#[test]
fn acro_turns_at_the_rates_asked_for_and_keeps_the_tilt() {
    for text in [EXAMPLE, CRAZYFLIE, X500] {
        let mut flight = session(text).expect("starts");
        let turn = |rate: f64| PilotCommand::Acro {
            rates_rad_s: Vec3::new(rate, 0.0, 0.0),
            throttle: 0.0,
        };
        hold(&mut flight, turn(1.0), 500);
        near(field(&flight, "roll_rate"), 1.0, 0.05);
        hold(&mut flight, turn(0.0), 500);
        let [tilt, _, _] = angles(&flight);
        assert!((0.3..0.7).contains(&tilt), "tilted by {tilt}");
        hold(&mut flight, turn(0.0), 500);
        near(angles(&flight)[0], tilt, 0.02);
    }
}

#[test]
fn a_released_throttle_is_the_thrust_of_hover_and_its_ends_are_the_most_and_the_least() {
    let vertical = |throttle: f64| {
        let mut flight = session(EXAMPLE)?;
        let sticks = Sticks {
            throttle,
            ..RELEASED
        };
        flight.command(PilotCommand::Angle(sticks)).ok()?;
        flight.step(300).ok()?;
        let before = field(&flight, "velocity_down");
        flight.step(100).ok()?;
        Some((field(&flight, "velocity_down") - before) / 0.1)
    };
    let [released, half, full, least] =
        [0.0, 0.5, 1.0, -1.0].map(|throttle| vertical(throttle).expect("flies"));
    near(released, 0.0, 0.05);
    assert!(full < half && half < -5.0, "{full}, {half}");
    // A twentieth of the most thrust leaves nearly a free fall.
    assert!((7.0..9.81).contains(&least), "{least}");
}

/// Every motor's command, 0 to 1.
fn motors(session: &Session) -> [f64; 4] {
    values(
        session,
        ["command_0", "command_1", "command_2", "command_3"],
    )
}

#[test]
fn changing_modes_in_hover_moves_nothing() {
    for text in [EXAMPLE, CRAZYFLIE, X500] {
        let mut flight = session(text).expect("starts");
        // The mission's push has been flown out.
        assert_eq!(flight.step(8000).ok(), Some(8000));
        let height = field(&flight, "down");
        let acro = PilotCommand::Acro {
            rates_rad_s: Vec3::zero(),
            throttle: 0.0,
        };
        let modes = [
            PilotCommand::Position(RELEASED),
            PilotCommand::Altitude(RELEASED),
            PilotCommand::Angle(RELEASED),
            acro,
            PilotCommand::Angle(RELEASED),
            PilotCommand::Position(RELEASED),
            acro,
            PilotCommand::Altitude(RELEASED),
            PilotCommand::Position(RELEASED),
        ];
        for mode in modes {
            let before = motors(&flight);
            for _ in 0..50 {
                hold(&mut flight, mode, 10);
                let mut pairs = motors(&flight).into_iter().zip(before);
                assert!(pairs.all(|(now, duty)| (now - duty).abs() <= 0.005));
            }
            let [roll, pitch, _] = angles(&flight);
            assert!(libm::hypot(roll, pitch) < 0.01, "{mode:?}: {roll}, {pitch}");
        }
        near(field(&flight, "down"), height, 0.02);
    }
}

#[test]
fn a_command_takes_effect_at_the_next_reading_and_the_last_before_it_counts() {
    let mut flight = session(EXAMPLE).expect("starts");
    assert_eq!(flight.step(1003).ok(), Some(1003));
    let up = PilotCommand::Altitude(Sticks {
        throttle: 1.0,
        ..RELEASED
    });
    let still = PilotCommand::Position(RELEASED);
    assert!(flight.command(up).is_ok());
    assert!(flight.command(still).is_ok());
    assert_eq!(flight.step(40).ok(), Some(40));
    // The same again is not worth recording.
    assert!(flight.command(still).is_ok());
    assert!(flight.command(up).is_ok());
    let recorded: Vec<_> = flight
        .inputs()
        .events()
        .iter()
        .map(|event| (event.tick, event.input))
        .collect();
    let wanted = [(1020, Input::Pilot(still)), (1060, Input::Pilot(up))];
    assert_eq!(recorded, wanted);
    assert_eq!(TICKS_PER_READING, 20);
}

#[test]
fn commands_out_of_range_are_refused_and_change_nothing() {
    let mut flight = session(EXAMPLE).expect("starts");
    let cases = [
        (
            PilotCommand::Angle(Sticks {
                roll: 1.01,
                ..RELEASED
            }),
            "roll must be from -1 to 1; found 1.01",
        ),
        (
            PilotCommand::Altitude(Sticks {
                pitch: f64::NAN,
                ..RELEASED
            }),
            "pitch must be from -1 to 1; found NaN",
        ),
        (
            PilotCommand::Position(Sticks {
                yaw: -2.0,
                ..RELEASED
            }),
            "yaw must be from -1 to 1; found -2",
        ),
        (
            PilotCommand::Acro {
                rates_rad_s: Vec3::new(0.0, 0.0, 35.0),
                throttle: 0.0,
            },
            "yaw must be from -34.90658503988659 to 34.90658503988659; found 35",
        ),
        (
            PilotCommand::Acro {
                rates_rad_s: Vec3::new(MAX_ACRO_RATE_RAD_S, 0.0, 0.0),
                throttle: -1.5,
            },
            "throttle must be from -1 to 1; found -1.5",
        ),
    ];
    for (command, message) in cases {
        let refusal = flight.command(command).expect_err(message);
        assert!(matches!(refusal, FlyError::Command(_)), "{refusal}");
        assert_eq!(refusal.to_string(), message);
    }
    assert!(flight.inputs().events().is_empty());
}

#[test]
fn only_the_cascade_has_a_pilots_modes() {
    let geometric = EXAMPLE
        .split_once("[controller]")
        .map(|(rest, _)| format!("{rest}[controller]\nkind = \"geometric-se3\"\n"))
        .expect("has a controller");
    let mut flight = session(&geometric).expect("starts");
    let refusal = flight
        .command(PilotCommand::Position(RELEASED))
        .expect_err("refused");
    assert!(matches!(refusal, FlyError::Flight(_)), "{refusal}");
    assert!(refusal.to_string().contains("cascaded-pid"), "{refusal}");
}

#[test]
fn a_piloted_flight_ends_at_the_ground_and_a_mission_does_not() {
    let mut flight = session(EXAMPLE).expect("starts");
    let fall = PilotCommand::Angle(Sticks {
        throttle: -1.0,
        ..RELEASED
    });
    assert!(flight.command(fall).is_ok());
    let flown = flight.step(60_000).expect("finite");
    let touchdown = flight.touchdown().expect("came down");
    assert_eq!(u64::from(flown), touchdown.tick);
    assert_eq!(flight.tick(), touchdown.tick);
    assert!(flight.finished());
    let down = field(&flight, "down");
    assert!((0.0..0.03).contains(&down), "{down}");
    // Falling 20 m with little drag: a little less than √(2 · 9.81 · 20) = 19.8 m/s.
    assert!((14.0..19.8).contains(&touchdown.speed_m_s), "{touchdown:?}");
    assert_eq!(flight.step(10).ok(), Some(0));
    assert!(flight.command(PilotCommand::Position(RELEASED)).is_ok());
    assert_eq!(flight.inputs().events().len(), 1);
}

#[test]
fn a_pilot_can_take_over_on_the_ground_and_climb_away_or_sink() {
    // No push: at the ground it could end the flight by itself.
    let low = SCENARIO.replace("-20.0]", "0.0]").replace(
        "velocity_m_s = [0.0, 0.5, 0.0]",
        "velocity_m_s = [0.0, 0.0, 0.0]",
    );
    let start = || {
        let scenario = load_scenario("low.toml", &low).ok()?;
        Session::new(&scenario, &airframe(EXAMPLE)?).ok()
    };
    let mut climbing = start().expect("starts");
    let climb = Sticks {
        throttle: 0.5,
        ..RELEASED
    };
    hold(&mut climbing, PilotCommand::Position(RELEASED), 2000);
    hold(&mut climbing, PilotCommand::Position(climb), 2000);
    assert!(climbing.touchdown().is_none());
    let mut sinking = start().expect("starts");
    let sink = Sticks {
        throttle: -0.5,
        ..RELEASED
    };
    assert!(sinking.command(PilotCommand::Position(sink)).is_ok());
    assert!(sinking.step(5000).is_ok());
    assert!(sinking.touchdown().is_some());
    near(field(&sinking, "down"), 0.05, 0.005);
}

#[test]
fn the_recorded_commands_fly_the_same_flight_again() {
    let whole = scenario().expect("loads");
    let frame = airframe(X500).expect("loads");
    let mut flight = Session::new(&whole, &frame).expect("starts");
    assert_eq!(flight.step(777).ok(), Some(777));
    // Sticks that move all the time, read by steps of 7 ticks, through every mode.
    for index in 0..1000_u32 {
        let phase = f64::from(index) * 0.013;
        let sticks = Sticks {
            roll: libm::sin(phase),
            pitch: libm::cos(1.7 * phase),
            yaw: 0.5 * libm::sin(0.6 * phase),
            throttle: 0.3 * libm::sin(0.9 * phase),
        };
        let command = match index / 250 {
            0 => PilotCommand::Position(sticks),
            1 => PilotCommand::Altitude(sticks),
            2 => PilotCommand::Angle(sticks),
            _ => PilotCommand::Acro {
                rates_rad_s: Vec3::new(sticks.roll, sticks.pitch, sticks.yaw),
                throttle: sticks.throttle,
            },
        };
        hold(&mut flight, command, 7);
    }
    let flown = flight.flown();
    assert_eq!(flown.ticks, 7777);
    let again = fly_recorded(&whole, &frame, flight.inputs(), flown.ticks).expect("flies");
    assert_eq!(again.final_hash, flown.final_hash);
    assert_eq!(again.checkpoints, flown.checkpoints);
    assert_eq!(again.log, flown.log);
    let alone = fly(&whole, &frame).expect("flies");
    assert_ne!(alone.checkpoints.get(7), flown.checkpoints.get(7));
}

#[test]
fn there_is_room_for_a_command_at_every_reading_to_the_last() {
    let short = SCENARIO.replacen("duration_s = 60.0", "duration_s = 2.0", 1);
    let scenario = load_scenario("high.toml", &short).expect("loads");
    let example = airframe(EXAMPLE).expect("loads");
    let mut session = Session::new(&scenario, &example).expect("starts");
    let period = u64::from(TICKS_PER_READING);
    for reading in 0..=2000 / period {
        let roll = if reading.is_multiple_of(2) { 0.1 } else { -0.1 };
        let command = PilotCommand::Angle(Sticks { roll, ..RELEASED });
        // The first at tick 0, and each other one just after the reading before its own.
        assert!(session.command(command).is_ok());
        let ticks = if reading == 0 { 1 } else { TICKS_PER_READING };
        // The scenario's end cuts the last step short.
        assert!(session.step(ticks).is_ok());
    }
    assert!(session.finished());
    let ticks: Vec<u64> = session
        .inputs()
        .events()
        .iter()
        .map(|event| event.tick)
        .collect();
    let every: Vec<u64> = (0..=2000).step_by(20).collect();
    assert_eq!(ticks, every);
    let again = fly_recorded(&scenario, &example, session.inputs(), 2000).expect("flies");
    assert_eq!(again.final_hash, session.state_hash());
}
