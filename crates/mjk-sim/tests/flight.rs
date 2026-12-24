//! The example quadrotor under the cascaded controller (#26): its gains come from its file and
//! a bad file is refused; it holds its hover, at tier 0 and at its own blade element tier after
//! a knock; it flies a mission, altitude hold and a turn in angle mode; the allocator's cuts
//! reach the loops; the battery's cutoff is seen; two runs are the same; and it settles after
//! large steps in every mode.

use mjk_aero::rotor::RotorTier;
use mjk_control::multirotor::{Gains, Mission, Mode, Setpoint, Waypoint};
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState, Rkmk4, World};
use mjk_math::{EulerAngles, Rotation, StateHash, Vec3, Xoshiro256StarStar};
use mjk_sim::config::{Airframe, load_airframe, sea_level};
use mjk_sim::flight::vehicle::{Flight, FlightError, gains_for};
use mjk_sim::validation::flight_control::{ALTITUDE_M, PHYSICS_HZ, example, hovering};

type Failure = Box<dyn std::error::Error>;
type Flown = World<Flight<4>, Rkmk4>;

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");

fn start() -> Vec3<mjk_math::World> {
    Vec3::new(0.0, 0.0, -ALTITUDE_M)
}

fn hold() -> Setpoint {
    Setpoint::Position {
        position_m: start(),
        yaw_rad: 0.0,
    }
}

fn state(flown: &Flown) -> Result<RigidBodyState, Failure> {
    Ok(flown.current().body.to_state().ok_or("a finite state")?)
}

fn run(flown: &mut Flown, ticks: u32) {
    for _ in 0..ticks {
        flown.step();
    }
}

#[test]
fn the_gains_come_from_the_file() -> Result<(), Failure> {
    let mut airframe = example()?;
    assert_eq!(gains_for(&airframe)?, Gains::default());
    let controller = airframe.controller.as_mut().ok_or("a controller")?;
    controller.gains.insert("yaw_p".to_owned(), 2.5);
    let gains = gains_for(&airframe)?;
    assert!((gains.yaw_p - 2.5).abs() < 1e-300);
    airframe.controller = None;
    assert_eq!(gains_for(&airframe)?, Gains::default());
    Ok(())
}

#[test]
fn a_controller_the_cascade_cannot_fly_is_refused() -> Result<(), Failure> {
    let mut airframe = example()?;
    let unknown = airframe.controller.as_mut().ok_or("a controller")?;
    unknown.gains.insert("attitude_d".to_owned(), 1.0);
    assert!(matches!(gains_for(&airframe), Err(FlightError::Gain(_))));
    let negative = airframe.controller.as_mut().ok_or("a controller")?;
    negative.gains.clear();
    negative.gains.insert("attitude_p".to_owned(), -1.0);
    assert!(matches!(gains_for(&airframe), Err(FlightError::Gain(_))));
    let other = airframe.controller.as_mut().ok_or("a controller")?;
    other.kind = "lqr".to_owned();
    let refused = gains_for(&airframe);
    assert_eq!(
        refused,
        Err(FlightError::Controller {
            kind: "lqr".to_owned()
        })
    );
    let message = refused
        .err()
        .map(|error| error.to_string())
        .unwrap_or_default();
    assert!(
        message.contains("`lqr`") && message.contains("`cascaded-pid`"),
        "{message}"
    );
    let flight = Flight::<4>::from_airframe(&airframe, None, sea_level(), 1000, Mode::Hold(hold()));
    assert!(matches!(flight, Err(FlightError::Controller { .. })));
    Ok(())
}

#[test]
fn a_physics_rate_the_loops_do_not_divide_is_refused() -> Result<(), Failure> {
    let airframe = example()?;
    let mode = Mode::Hold(hold());
    let tier = Some(RotorTier::Coefficients);
    let flight = Flight::<4>::from_airframe(&airframe, tier, sea_level(), 999, mode);
    assert!(matches!(flight, Err(FlightError::Rate(_))), "{flight:?}");
    Ok(())
}

#[test]
fn it_holds_its_hover() -> Result<(), Failure> {
    let airframe = example()?;
    let mut flown = hovering(&airframe, hold())?;
    let weight_n = airframe.mass.mass_kg() * mjk_env::G0_M_S2;
    for _ in 0..20 {
        run(&mut flown, 100);
        let now = state(&flown)?;
        assert!((now.position_m - start()).norm() < 1e-3, "{now:?}");
        let attitude = now.q_wb.to_euler();
        assert!(
            attitude.roll_rad.abs() + attitude.pitch_rad.abs() < 1e-6,
            "{attitude:?}"
        );
        let flight = flown.model();
        assert!((flight.wrench().thrust_n - weight_n).abs() < 0.01 * weight_n);
        let feedback = flight.feedback();
        assert!(!(feedback.roll_pitch_cut || feedback.yaw_cut || feedback.thrust_cut));
        assert!(flight.refused().is_none() && flight.cutoff().is_none());
    }
    Ok(())
}

/// The example flying `hold` at `tier`, knocked 10° in roll from its hover.
fn knocked(tier: Option<RotorTier>) -> Result<Flown, Failure> {
    let airframe = example()?;
    let mode = Mode::Hold(hold());
    let mut flight = Flight::<4>::from_airframe(&airframe, tier, sea_level(), PHYSICS_HZ, mode)?;
    let mut y0 = flight.hover_at(start())?;
    let roll = EulerAngles {
        yaw_rad: 0.0,
        pitch_rad: 0.0,
        roll_rad: 10.0_f64.to_radians(),
    };
    let at_rest = RigidBodyState::at_rest(start(), Rotation::from_euler(roll));
    y0.body = RigidBodyCoordinates::from(at_rest);
    Ok(World::new(flight, Rkmk4, y0, PHYSICS_HZ).map_err(|error| error.to_string())?)
}

#[test]
fn at_its_own_blade_element_tier_it_recovers_from_a_knock_as_at_tier_0() -> Result<(), Failure> {
    let mut coarse = knocked(Some(RotorTier::Coefficients))?;
    let mut fine = knocked(None)?;
    run(&mut coarse, 1000);
    run(&mut fine, 1000);
    let (coarse, fine) = (state(&coarse)?, state(&fine)?);
    for now in [coarse, fine] {
        assert!(
            now.q_wb.to_euler().roll_rad.abs() < 0.5_f64.to_radians(),
            "{now:?}"
        );
        assert!((now.position_m - start()).norm() < 0.03, "{now:?}");
    }
    let apart = coarse.q_wb.to_euler().roll_rad - fine.q_wb.to_euler().roll_rad;
    assert!(apart.abs() < 0.1_f64.to_radians(), "{apart}");
    assert!((coarse.position_m - fine.position_m).norm() < 0.01);
    Ok(())
}

#[test]
fn it_flies_a_mission_to_its_last_waypoint() -> Result<(), Failure> {
    let airframe = example()?;
    let point = |north: f64, east: f64, up: f64| Waypoint {
        position_m: Vec3::new(north, east, -ALTITUDE_M - up),
        yaw_rad: 0.0,
        acceptance_m: 0.2,
    };
    let mission =
        Mission::new(vec![point(2.0, 0.0, 0.0), point(2.0, 2.0, 1.0)]).ok_or("a mission")?;
    let mut flown = hovering(&airframe, hold())?;
    flown.model_mut().set_mode(Mode::Mission(mission))?;
    run(&mut flown, 8000);
    let finished = matches!(flown.model().mode(), Mode::Mission(flying) if flying.finished());
    assert!(finished, "{:?}", flown.model().mode());
    let now = state(&flown)?;
    assert!(
        (now.position_m - point(2.0, 2.0, 1.0).position_m).norm() < 0.05,
        "{now:?}"
    );
    Ok(())
}

#[test]
fn altitude_hold_climbs_level_and_angle_mode_turns() -> Result<(), Failure> {
    let airframe = example()?;
    let climb = Setpoint::AltitudeHold {
        roll_rad: 0.0,
        pitch_rad: 0.0,
        yaw_rate_rad_s: 0.0,
        climb_m_s: 1.0,
    };
    let mut climbing = hovering(&airframe, climb)?;
    run(&mut climbing, 2000);
    let climbed = state(&climbing)?;
    assert!((-climbed.velocity_m_s.z - 1.0).abs() < 0.05, "{climbed:?}");
    assert!(climbed.q_wb.to_euler().roll_rad.abs() < 1e-6, "{climbed:?}");
    let weight_n = airframe.mass.mass_kg() * mjk_env::G0_M_S2;
    let turn = Setpoint::Angle {
        roll_rad: 0.0,
        pitch_rad: 0.0,
        yaw_rate_rad_s: 0.5,
        thrust_n: weight_n,
    };
    let mut turning = hovering(&airframe, turn)?;
    run(&mut turning, 1000);
    let turned = state(&turning)?;
    assert!((turned.omega_rad_s.z - 0.5).abs() < 0.05, "{turned:?}");
    Ok(())
}

#[test]
fn what_the_allocator_cuts_reaches_the_loops() -> Result<(), Failure> {
    let airframe = example()?;
    let hard = Setpoint::Acro {
        rates_rad_s: Vec3::new(20.0, 0.0, 0.0),
        thrust_n: 5.0,
    };
    let mut flown = hovering(&airframe, hard)?;
    run(&mut flown, 4);
    let flight = flown.model();
    assert!(flight.feedback().roll_pitch_cut, "{:?}", flight.feedback());
    let cascade = flight.controller().cascade().ok_or("the cascade")?;
    assert!(flight.controller().geometric().is_none());
    let [roll, _, _] = cascade.rate_integrals();
    run(&mut flown, 20);
    let held_cascade = flown.model().controller().cascade().ok_or("the cascade")?;
    let [held, _, _] = held_cascade.rate_integrals();
    assert!((held - roll).abs() < 1e-300, "{roll} then {held}");
    let commands = flown.model().commands();
    assert!(
        commands.iter().all(|duty| (0.0..=1.0).contains(duty)),
        "{commands:?}"
    );
    Ok(())
}

#[test]
fn a_collective_the_allocator_moves_is_fed_back_and_a_still_one_is_not() -> Result<(), Failure> {
    let airframe = example()?;
    // A roll at low thrust: to give the moment the allocator must raise the collective, by
    // much less than the thrust asked for.
    let hard = Setpoint::Acro {
        rates_rad_s: Vec3::new(1.4, 0.0, 0.0),
        thrust_n: 8.0,
    };
    let mut flown = hovering(&airframe, hard)?;
    run(&mut flown, 2);
    let flight = flown.model();
    let asked = flight.wrench().thrust_n;
    assert!(flight.feedback().thrust_cut, "{:?}", flight.feedback());
    assert!((asked - 8.0).abs() < 1e-12, "{asked}");
    let mut level = hovering(&airframe, hold())?;
    run(&mut level, 2);
    assert!(!level.model().feedback().thrust_cut);
    Ok(())
}

#[test]
fn a_request_the_allocator_refuses_keeps_the_last_commands() -> Result<(), Failure> {
    let airframe = example()?;
    let lost = Setpoint::Acro {
        rates_rad_s: Vec3::new(f64::NAN, 0.0, 0.0),
        thrust_n: 5.0,
    };
    let mut flown = hovering(&airframe, lost)?;
    let before = flown.model().commands();
    run(&mut flown, 1);
    let flight = flown.model();
    assert!(flight.refused().is_some(), "{:?}", flight.refused());
    let (ours, theirs) = (before, flight.commands());
    let kept: f64 = ours.iter().zip(theirs).map(|(a, b)| (a - b).abs()).sum();
    assert!(kept < 1e-300, "{kept}");
    Ok(())
}

#[test]
fn the_battery_cutoff_is_seen() -> Result<(), Failure> {
    let text = EXAMPLE.replace(
        "cutoff_voltage = { value = 3.3, unit = \"V\", source = \"illustrative\" }",
        "cutoff_voltage = { value = 4.5, unit = \"V\", source = \"illustrative\" }",
    );
    let airframe: Airframe = load_airframe("high-cutoff.toml", &text)?.airframe;
    let mut flown = hovering(&airframe, hold())?;
    assert_eq!(flown.model().cutoff(), None);
    run(&mut flown, 1);
    let event = flown.model().cutoff().ok_or("a cutoff")?;
    assert!(event.cell_voltage_v < 4.5, "{event:?}");
    Ok(())
}

#[test]
fn two_runs_are_the_same_and_a_different_one_is_not() -> Result<(), Failure> {
    let airframe = example()?;
    let mut first = hovering(&airframe, hold())?;
    let mut second = hovering(&airframe, hold())?;
    let away = Setpoint::Position {
        position_m: start() + Vec3::new(1.0, 0.0, 0.0),
        yaw_rad: 0.0,
    };
    let mut third = hovering(&airframe, away)?;
    for flown in [&mut first, &mut second, &mut third] {
        run(flown, 300);
    }
    assert_eq!(first.state_hash(), second.state_hash());
    assert_ne!(first.state_hash(), third.state_hash());
    let (ours, theirs) = (first.model().commands(), third.model().commands());
    let moved: f64 = ours.iter().zip(theirs).map(|(a, b)| (a - b).abs()).sum();
    assert!(moved > 1e-6, "{moved}");
    let mut model_hash = mjk_math::StateHasher::new();
    first.model().hash_state(&mut model_hash);
    let mut other = mjk_math::StateHasher::new();
    third.model().hash_state(&mut other);
    assert_ne!(model_hash.finish(), other.finish());
    Ok(())
}

/// Setpoints as a pilot gives them, all at once: `sticks` are roll, pitch, yaw and throttle, each
/// from −1 to 1.
fn piloted(mode: usize, sticks: [f64; 4], now: &RigidBodyState, weight_n: f64) -> Setpoint {
    let [roll, pitch, yaw, throttle] = sticks;
    let (roll_rad, pitch_rad, yaw_rate_rad_s) = (0.4 * roll, 0.4 * pitch, 2.0 * yaw);
    match mode {
        0 => Setpoint::Angle {
            roll_rad,
            pitch_rad,
            yaw_rate_rad_s,
            thrust_n: weight_n * (1.0 + 0.4 * throttle),
        },
        1 => Setpoint::AltitudeHold {
            roll_rad,
            pitch_rad,
            yaw_rate_rad_s,
            climb_m_s: throttle,
        },
        _ => Setpoint::Velocity {
            velocity_m_s: Vec3::new(8.0 * pitch, 8.0 * roll, -throttle),
            yaw_rad: now.q_wb.to_euler().yaw_rad + 0.5 * yaw,
        },
    }
}

/// How many of 4 flights of `airframe`, each eight random steps and then released sticks, still
/// roll or pitch faster than 0.5 rad/s 2.5 s after the release.
fn rocking(airframe: &Airframe, mode: usize) -> Result<usize, Failure> {
    let weight_n = airframe.mass.mass_kg() * mjk_env::G0_M_S2;
    let mut draws = Xoshiro256StarStar::named(39, "sticks");
    let mut count = 0;
    for _ in 0..4 {
        let mut flown = hovering(airframe, hold())?;
        for step in 0..9 {
            let mut stick = || (draws.next_f64() * 5.0).floor() / 2.0 - 1.0;
            let moved = [stick(), stick(), stick(), stick()];
            let sticks = if step < 8 { moved } else { [0.0; 4] };
            let setpoint = piloted(mode, sticks, &state(&flown)?, weight_n);
            flown.model_mut().set_mode(Mode::Hold(setpoint))?;
            run(&mut flown, 400);
        }
        run(&mut flown, 2100);
        let mut fastest: f64 = 0.0;
        for _ in 0..50 {
            run(&mut flown, 10);
            let rates = state(&flown)?.omega_rad_s;
            fastest = fastest.max(rates.x.abs()).max(rates.y.abs());
        }
        count += usize::from(fastest > 0.5);
    }
    Ok(count)
}

#[test]
fn it_settles_after_large_steps_and_would_not_with_higher_gains() -> Result<(), Failure> {
    let own = example()?;
    let mut quicker = example()?;
    let gains = &mut quicker.controller.as_mut().ok_or("a controller")?.gains;
    for (name, value) in [
        ("roll_rate_p", 240.0),
        ("pitch_rate_p", 240.0),
        ("attitude_p", 12.0),
    ] {
        gains.insert(name.to_owned(), value);
    }
    for (mode, name) in ["angle", "altitude hold", "velocity"].iter().enumerate() {
        assert_eq!(rocking(&own, mode)?, 0, "{name}");
    }
    // Without this the steps could be too small to show anything.
    assert!(rocking(&quicker, 0)? > 0);
    Ok(())
}
