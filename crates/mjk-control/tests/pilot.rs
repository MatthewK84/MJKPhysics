//! A pilot's sticks (#39), each mode against the setpoint it stands for: the airframe's limits at
//! full stick, hover at a released throttle, what is held after a stick is released, and the
//! commands that are refused.

use std::f64::consts::FRAC_PI_2;

use mjk_control::multirotor::{
    FlatOutput, Gains, MAX_ACRO_RATE_RAD_S, Pilot, PilotCommand, PilotError, Setpoint, Sticks,
    VehicleLimits,
};
use mjk_dynamics::RigidBodyState;
use mjk_math::{Body, EulerAngles, Mat3, Rotation, Vec3, World};

const RELEASED: Sticks = Sticks {
    roll: 0.0,
    pitch: 0.0,
    yaw: 0.0,
    throttle: 0.0,
};

/// Hover takes 20 N of the 50 N there are.
fn limits() -> VehicleLimits {
    VehicleLimits {
        mass_kg: 2.0,
        inertia_kg_m2: Mat3::identity(),
        max_thrust_n: 50.0,
        gravity_m_s2: 10.0,
    }
}

fn gains() -> Gains {
    Gains {
        yaw_p: 4.0,
        max_yaw_rate_rad_s: 2.0,
        position_z_p: 1.5,
        max_tilt_rad: 0.6,
        max_speed_xy_m_s: 10.0,
        max_climb_m_s: 3.0,
        max_descent_m_s: 1.5,
        ..Gains::default()
    }
}

/// At (1, 2, −30) m, facing `yaw_rad`, moving at `velocity_m_s`.
fn state(yaw_rad: f64, velocity_m_s: Vec3<World>) -> RigidBodyState {
    RigidBodyState {
        position_m: Vec3::new(1.0, 2.0, -30.0),
        velocity_m_s,
        q_wb: Rotation::from_euler(EulerAngles {
            yaw_rad,
            pitch_rad: 0.0,
            roll_rad: 0.0,
        }),
        omega_rad_s: Vec3::zero(),
    }
}

fn at_rest() -> RigidBodyState {
    state(0.0, Vec3::zero())
}

fn asked(command: PilotCommand) -> Setpoint {
    Pilot::new(command).setpoint(&at_rest(), &limits(), &gains())
}

fn same(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-12
}

fn same_all(found: &[f64], wanted: &[f64]) -> bool {
    found.len() == wanted.len() && found.iter().zip(wanted).all(|(a, b)| same(*a, *b))
}

/// Position mode's setpoint: the position, the velocity and the heading.
fn track(setpoint: Setpoint) -> Option<([f64; 3], [f64; 3], f64)> {
    match setpoint {
        Setpoint::Track(FlatOutput {
            position_m,
            velocity_m_s,
            yaw_rad,
            ..
        }) => Some((position_m.to_array(), velocity_m_s.to_array(), yaw_rad)),
        _ => None,
    }
}

fn climb(setpoint: Setpoint) -> Option<f64> {
    match setpoint {
        Setpoint::AltitudeHold { climb_m_s, .. } => Some(climb_m_s),
        _ => None,
    }
}

fn thrust(throttle: f64, limits: &VehicleLimits) -> Option<f64> {
    let mut pilot = Pilot::new(PilotCommand::Angle(Sticks {
        throttle,
        ..RELEASED
    }));
    match pilot.setpoint(&at_rest(), limits, &gains()) {
        Setpoint::Angle { thrust_n, .. } => Some(thrust_n),
        _ => None,
    }
}

#[test]
fn acro_passes_the_rates_on() {
    let rates_rad_s = Vec3::<Body>::new(1.0, -2.0, 3.0);
    let setpoint = asked(PilotCommand::Acro {
        rates_rad_s,
        throttle: 0.5,
    });
    let expected = Setpoint::Acro {
        rates_rad_s,
        thrust_n: 35.0,
    };
    assert_eq!(setpoint, expected);
}

#[test]
fn the_throttle_runs_from_a_little_thrust_through_hover_to_all_of_it() {
    let cases = [
        (-1.0, 2.5),
        (-0.5, 11.25),
        (0.0, 20.0),
        (0.5, 35.0),
        (1.0, 50.0),
    ];
    for (throttle, wanted) in cases {
        let found = thrust(throttle, &limits()).expect("angle mode");
        assert!(
            same(found, wanted),
            "{throttle}: {found} N, expected {wanted} N"
        );
    }
}

#[test]
fn a_vehicle_too_heavy_or_too_light_still_gets_a_thrust_within_its_range() {
    let heavy = VehicleLimits {
        mass_kg: 9.0,
        ..limits()
    };
    assert!(same(thrust(0.0, &heavy).expect("angle mode"), 50.0));
    assert!(same(thrust(1.0, &heavy).expect("angle mode"), 50.0));
    let light = VehicleLimits {
        mass_kg: 0.1,
        ..limits()
    };
    assert!(same(thrust(0.0, &light).expect("angle mode"), 2.5));
    assert!(same(thrust(-1.0, &light).expect("angle mode"), 2.5));
}

#[test]
fn full_sticks_ask_for_the_airframes_limits() {
    let sticks = Sticks {
        roll: 0.5,
        pitch: -0.25,
        yaw: 0.5,
        throttle: 0.5,
    };
    let Setpoint::Angle {
        roll_rad,
        pitch_rad,
        yaw_rate_rad_s,
        ..
    } = asked(PilotCommand::Angle(sticks))
    else {
        panic!("not angle mode");
    };
    let found = [roll_rad, pitch_rad, yaw_rate_rad_s];
    assert!(same_all(&found, &[0.3, -0.15, 1.0]), "{found:?}");
    let Setpoint::AltitudeHold {
        roll_rad: roll,
        pitch_rad: pitch,
        yaw_rate_rad_s: yaw_rate,
        climb_m_s,
    } = asked(PilotCommand::Altitude(sticks))
    else {
        panic!("not altitude mode");
    };
    let held = [roll, pitch, yaw_rate, climb_m_s];
    assert!(same_all(&held, &[0.3, -0.15, 1.0, 1.5]), "{held:?}");
}

#[test]
fn sticks_in_a_corner_ask_for_no_more_than_one_alone() {
    let corner = Sticks {
        roll: 1.0,
        pitch: 1.0,
        ..RELEASED
    };
    let each = 0.6 * std::f64::consts::FRAC_1_SQRT_2;
    let Setpoint::Angle {
        roll_rad,
        pitch_rad,
        ..
    } = asked(PilotCommand::Angle(corner))
    else {
        panic!("not angle mode");
    };
    assert!(same_all(&[roll_rad, pitch_rad], &[each, each]));
}

#[test]
fn altitude_mode_climbs_and_descends_at_their_own_limits() {
    for (throttle, wanted) in [(1.0, 3.0), (0.2, 0.6), (-0.2, -0.3), (-1.0, -1.5)] {
        let setpoint = asked(PilotCommand::Altitude(Sticks {
            throttle,
            ..RELEASED
        }));
        assert!(same(climb(setpoint).expect("altitude mode"), wanted));
    }
}

#[test]
fn a_released_throttle_brakes_and_then_holds_the_height() {
    let (limits, gains) = (limits(), gains());
    let mut pilot = Pilot::new(PilotCommand::Altitude(RELEASED));
    // Still climbing at 1 m/s: stop first.
    let mut now = state(0.0, Vec3::new(0.0, 0.0, -1.0));
    let braking = climb(pilot.setpoint(&now, &limits, &gains));
    assert!(same(braking.expect("altitude mode"), 0.0));
    // Not yet at exactly the speed that counts as stopped.
    now.velocity_m_s.z = -0.3;
    now.position_m.z = -30.5;
    assert!(same(
        climb(pilot.setpoint(&now, &limits, &gains)).expect("altitude mode"),
        0.0
    ));
    // Stopped at 31 m: that height is held.
    now.velocity_m_s.z = -0.29;
    now.position_m.z = -31.0;
    assert!(same(
        climb(pilot.setpoint(&now, &limits, &gains)).expect("altitude mode"),
        0.0
    ));
    for (down_m, wanted) in [(-30.5, 0.75), (-31.4, -0.6), (-20.0, 3.0), (-40.0, -1.5)] {
        now.position_m.z = down_m;
        let found = climb(pilot.setpoint(&now, &limits, &gains)).expect("altitude mode");
        assert!(same(found, wanted), "at {down_m} m: {found} m/s");
    }
    // Moving the throttle lets the height go.
    pilot.ask(PilotCommand::Altitude(Sticks {
        throttle: 0.5,
        ..RELEASED
    }));
    assert!(same(
        climb(pilot.setpoint(&now, &limits, &gains)).expect("altitude mode"),
        1.5
    ));
    pilot.ask(PilotCommand::Altitude(RELEASED));
    assert!(same(
        climb(pilot.setpoint(&now, &limits, &gains)).expect("altitude mode"),
        0.0
    ));
}

#[test]
fn position_mode_flies_along_the_heading() {
    let sticks = Sticks {
        roll: 0.5,
        pitch: -0.25,
        yaw: 0.0,
        throttle: 0.5,
    };
    let mut pilot = Pilot::new(PilotCommand::Position(sticks));
    // Facing east, forward is east and right is south.
    let now = state(FRAC_PI_2, Vec3::zero());
    let (position, velocity, yaw) =
        track(pilot.setpoint(&now, &limits(), &gains())).expect("position mode");
    assert!(
        same_all(&position, &[1.0, 2.0, -30.0]),
        "nothing pulls back"
    );
    assert!(same_all(&velocity, &[-5.0, 2.5, -1.5]), "{velocity:?}");
    assert!(same(yaw, FRAC_PI_2));
}

#[test]
fn released_sticks_brake_and_then_hold_the_place_and_not_before() {
    let (limits, gains) = (limits(), gains());
    let mut pilot = Pilot::new(PilotCommand::Position(RELEASED));
    let mut now = state(0.0, Vec3::new(0.0, 0.4, 0.0));
    let braking = track(pilot.setpoint(&now, &limits, &gains)).expect("position mode");
    assert!(same_all(&braking.1, &[0.0, 0.0, 0.0]));
    now.position_m = Vec3::new(1.5, 2.5, -30.0);
    let still = track(pilot.setpoint(&now, &limits, &gains)).expect("position mode");
    assert!(same_all(&still.0, &[1.5, 2.5, -30.0]), "{still:?}");
    now.velocity_m_s = Vec3::new(0.2, -0.2, 0.0);
    let stopped = track(pilot.setpoint(&now, &limits, &gains)).expect("position mode");
    assert!(same_all(&stopped.0, &[1.5, 2.5, -30.0]));
    // Blown away, it asks for the place it held.
    now.position_m = Vec3::new(4.0, 5.0, -29.0);
    let blown = track(pilot.setpoint(&now, &limits, &gains)).expect("position mode");
    assert!(same_all(&blown.0, &[1.5, 2.5, -30.0]), "{blown:?}");
    // Either stick alone lets the place go and keeps the height.
    for (roll, pitch) in [(0.1, 0.0), (0.0, 0.1)] {
        let mut moved = pilot;
        moved.ask(PilotCommand::Position(Sticks {
            roll,
            pitch,
            ..RELEASED
        }));
        let gone = track(moved.setpoint(&now, &limits, &gains)).expect("position mode");
        assert!(same_all(&gone.0, &[4.0, 5.0, -30.0]), "{gone:?}");
    }
}

#[test]
fn a_yaw_stick_leads_the_heading_and_releasing_it_holds_the_heading() {
    let (limits, gains) = (limits(), gains());
    let turning = |yaw: f64| PilotCommand::Position(Sticks { yaw, ..RELEASED });
    let mut pilot = Pilot::new(turning(0.5));
    let mut now = state(0.4, Vec3::zero());
    let (_, _, lead) = track(pilot.setpoint(&now, &limits, &gains)).expect("position mode");
    // 0.5 · 2 rad/s over the yaw gain, 4 1/s.
    assert!(same(lead, 0.65), "{lead}");
    pilot.ask(turning(0.0));
    let (_, _, released) = track(pilot.setpoint(&now, &limits, &gains)).expect("position mode");
    assert!(same(released, 0.4));
    now.q_wb = state(0.7, Vec3::zero()).q_wb;
    let (_, _, held) = track(pilot.setpoint(&now, &limits, &gains)).expect("position mode");
    assert!(same(held, 0.4), "{held}");
    pilot.ask(turning(-0.5));
    let (_, _, back) = track(pilot.setpoint(&now, &limits, &gains)).expect("position mode");
    assert!(same(back, 0.45), "{back}");
}

#[test]
fn a_soft_yaw_loop_is_led_by_a_quarter_turn_at_most_and_one_without_gain_not_at_all() {
    let command = PilotCommand::Position(Sticks {
        yaw: 1.0,
        ..RELEASED
    });
    for (yaw_p, wanted) in [(0.5, FRAC_PI_2), (0.0, 0.0)] {
        let soft = Gains { yaw_p, ..gains() };
        let mut pilot = Pilot::new(command);
        let (_, _, yaw) =
            track(pilot.setpoint(&at_rest(), &limits(), &soft)).expect("position mode");
        assert!(same(yaw, wanted), "gain {yaw_p}: {yaw}");
    }
}

#[test]
fn another_mode_holds_anew_and_the_same_mode_goes_on_holding() {
    let (limits, gains) = (limits(), gains());
    let mut pilot = Pilot::new(PilotCommand::Altitude(RELEASED));
    let mut now = at_rest();
    assert!(climb(pilot.setpoint(&now, &limits, &gains)).is_some());
    now.position_m.z = -32.0;
    pilot.ask(PilotCommand::Altitude(Sticks {
        roll: 0.2,
        ..RELEASED
    }));
    let same_mode = climb(pilot.setpoint(&now, &limits, &gains)).expect("altitude mode");
    assert!(same(same_mode, -1.5), "back down to 30 m: {same_mode}");
    let position = PilotCommand::Position(RELEASED);
    pilot.ask(position);
    assert_eq!(pilot.command(), &position);
    let (held, _, _) = track(pilot.setpoint(&now, &limits, &gains)).expect("position mode");
    assert!(same_all(&held, &[1.0, 2.0, -32.0]), "{held:?}");
}

#[test]
fn sticks_and_rates_out_of_range_are_refused_by_name() {
    let full = Sticks {
        roll: 1.0,
        pitch: -1.0,
        yaw: 1.0,
        throttle: -1.0,
    };
    let modes = [
        PilotCommand::Angle,
        PilotCommand::Altitude,
        PilotCommand::Position,
    ];
    for mode in modes {
        assert_eq!(mode(full).check(), Ok(()));
        let low = mode(Sticks {
            pitch: -1.1,
            ..full
        });
        let error = low.check().expect_err("refused");
        assert_eq!(error.to_string(), "pitch must be from -1 to 1; found -1.1");
        let missing = mode(Sticks {
            throttle: f64::NAN,
            ..full
        });
        assert_eq!(
            missing.check().map_err(|fault| fault.axis),
            Err("throttle"),
            "not a number"
        );
    }
    let acro = |yaw: f64| PilotCommand::Acro {
        rates_rad_s: Vec3::new(0.0, 0.0, yaw),
        throttle: 0.0,
    };
    assert_eq!(acro(-MAX_ACRO_RATE_RAD_S).check(), Ok(()));
    let expected = PilotError {
        axis: "yaw",
        value: 35.0,
        limit: MAX_ACRO_RATE_RAD_S,
    };
    assert_eq!(acro(35.0).check(), Err(expected));
}

/// Front ends name the modes, and give rates as sticks in acro mode.
#[test]
fn a_mode_is_known_by_its_name() {
    let sticks = Sticks {
        roll: 0.1,
        pitch: 0.2,
        yaw: 0.3,
        throttle: 0.4,
    };
    let acro = PilotCommand::Acro {
        rates_rad_s: Vec3::new(0.1, 0.2, 0.3),
        throttle: 0.4,
    };
    let named = |mode| PilotCommand::named(mode, sticks);
    assert_eq!(named("acro"), Some(acro));
    assert_eq!(named("angle"), Some(PilotCommand::Angle(sticks)));
    assert_eq!(named("altitude"), Some(PilotCommand::Altitude(sticks)));
    assert_eq!(named("position"), Some(PilotCommand::Position(sticks)));
    assert_eq!(named("sport"), None);
}
