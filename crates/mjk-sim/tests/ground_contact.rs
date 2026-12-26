//! The ground under multirotors and fixed-wing aircraft
//! ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)): vehicles land and rest on what their
//! airframe files say touches it, fly off again, and fly the same as ever above it.

use mjk_control::fixed_wing::{WingPilot, WingPilotCommand};
use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_dynamics::{Rkmk4, World as Simulation};
use mjk_env::G0_M_S2;
use mjk_math::Vec3;
use mjk_sim::analysis::{TrimTarget, design, trim};
use mjk_sim::config::{Airframe, Ground, load_airframe, load_scenario, sea_level};
use mjk_sim::flight::fixed_wing::{FixedWingPlant, PropulsorChoice, WingFlight, WingMode};
use mjk_sim::flight::ground::{CONTACT_CHANNELS, GroundContact};
use mjk_sim::log::ColumnLog;
use mjk_sim::scenario::{Flown, Session, fly};

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");

const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const HZ: u32 = 1000;

const GROUND: &str = "[ground]\nfriction = 0.6\n";

type Failure = Box<dyn std::error::Error>;
type Gliding = Simulation<WingFlight, Rkmk4>;

fn airframe(text: &str) -> Result<Airframe, Failure> {
    Ok(load_airframe("airframe.toml", text)?.airframe)
}

/// A hold of `duration_s` at `height_m`, then `rest`.
fn holding(duration_s: f64, height_m: f64, rest: &str) -> String {
    format!(
        "schema_version = 1\n\
         kind = \"scenario\"\n\
         name = \"hold\"\n\
         airframe = \"quad.toml\"\n\
         rotor_model = \"coefficients\"\n\
         duration_s = {duration_s:?}\n\
         start_m = [0.0, 0.0, -{height_m:?}]\n\
         cruise_m_s = 2.0\n\
         [[mission]]\n\
         hold = {{ duration_s = {duration_s:?} }}\n\
         {rest}"
    )
}

fn session(airframe_text: &str, height_m: f64, rest: &str) -> Result<Session, Failure> {
    let scenario = load_scenario("hold.toml", &holding(20.0, height_m, rest))?;
    Ok(Session::new(&scenario, &airframe(airframe_text)?)?)
}

fn flown(height_m: f64, rest: &str) -> Result<Flown, Failure> {
    let scenario = load_scenario("hold.toml", &holding(2.0, height_m, rest))?;
    Ok(fly(&scenario, &airframe(EXAMPLE)?)?)
}

/// Body rates of zero and the throttle stick at `throttle`.
const fn acro(throttle: f64) -> PilotCommand {
    PilotCommand::Acro {
        rates_rad_s: Vec3::zero(),
        throttle,
    }
}

/// Where the vehicle is, and how fast it moves and turns.
fn motion(session: &Session) -> ([f64; 3], f64) {
    let [_, north, east, down, vn, ve, vd, _, _, _, _, p, q, r, ..] = session.snapshot();
    let fastest = [vn, ve, vd, p, q, r].map(f64::abs);
    ([north, east, down], fastest.into_iter().fold(0.0, f64::max))
}

/// Multirotors that fall 0.5 m with their throttle closed rest on their landing gear, as high as it
/// is drawn, and fly off when it opens.
#[test]
fn quads_stand_on_their_landing_gear_and_fly_off_again() -> Result<(), Failure> {
    for (text, gear_m) in [(EXAMPLE, 0.14), (X500, 0.231), (CRAZYFLIE, 0.0275)] {
        let stands_m = gear_m - airframe(text)?.mass.cg_m().z;
        let mut own = session(text, stands_m + 0.5, GROUND)?;
        own.command(acro(-1.0))?;
        own.step(1500)?;
        let ([north, east, down], fastest) = motion(&own);
        assert!((down + stands_m).abs() < 1e-4, "{stands_m}: {down}");
        assert!(north.abs() + east.abs() < 1e-3, "{north} {east}");
        assert!(fastest < 1e-4, "{fastest}");
        assert_eq!(own.touchdown(), None);
        own.command(acro(1.0))?;
        own.step(1000)?;
        let ([_, _, up], _) = motion(&own);
        assert!(up < -stands_m - 1.0, "{up}");
    }
    Ok(())
}

/// The column of `log` called `name`.
fn column<'a>(log: &'a ColumnLog, name: &str) -> Result<&'a [f64], Failure> {
    let index = CONTACT_CHANNELS.iter().position(|own| own.name == name);
    Ok(index.and_then(|own| log.column(own)).ok_or("a column")?)
}

/// A vehicle on its back falls on its four motors and stays there. The points, passes and residual
/// of each step are logged until it sleeps, with impulses that first stop it and then carry it.
#[test]
fn a_quad_on_its_back_rests_and_logs_its_contacts() -> Result<(), Failure> {
    let over = "[[events]]\nknock = { time_s = 0.0, axis = [1.0, 0.0, 0.0], angle_deg = 180.0 }\n";
    let mut own = session(EXAMPLE, 0.3, &format!("{GROUND}{over}"))?;
    own.command(acro(-1.0))?;
    own.step(4000)?;
    let ([_, _, down], fastest) = motion(&own);
    assert!((down + 0.036).abs() < 0.01 && fastest < 1e-9, "{down}");
    let flown = own.flown();
    let log = flown.contacts.as_ref().ok_or("a log")?;
    let [time_s, points, passes] = ["time", "points", "iterations"].map(|name| column(log, name));
    let (time_s, points, passes) = (time_s?, points?, passes?);
    assert!(time_s.iter().all(|at| (0.1..1.0).contains(at)));
    assert!(points.iter().all(|count| (1.0..=8.0).contains(count)));
    assert!(passes.iter().all(|count| (1.0..=150.0).contains(count)));
    assert!(
        column(log, "residual")?
            .iter()
            .all(|left| (0.0..1e-3).contains(left))
    );
    let mass_kg = airframe(EXAMPLE)?.mass.mass_kg();
    let impulse_n_s = column(log, "impulse")?;
    let whole: f64 = impulse_n_s.iter().sum();
    let last_s = time_s.last().ok_or("a row")?;
    let weight_n_s = mass_kg * G0_M_S2 * last_s;
    // The ground carries the weight, and the idling rotors, which push down here.
    assert!(
        (1.0..1.5).contains(&(whole / weight_n_s)),
        "{whole} {weight_n_s}"
    );
    let carried = impulse_n_s.last().ok_or("a row")? / (mass_kg * G0_M_S2 * 1e-3);
    assert!((1.0..1.5).contains(&carried), "{carried}");
    let hit_m_s = column(log, "approach")?.iter().copied().fold(0.0, f64::max);
    assert!((1.5..3.0).contains(&hit_m_s), "{hit_m_s}");
    Ok(())
}

/// Above the ground a flight is the same to the last bit as without it, and its fingerprint is not:
/// that counts what the ground remembers.
#[test]
fn flight_above_the_ground_is_the_same_as_without_it() -> Result<(), Failure> {
    let (with, without) = (flown(5.0, GROUND)?, flown(5.0, "")?);
    assert_eq!(with.log, without.log);
    assert_eq!(without.contacts, None);
    assert_eq!(with.contacts.as_ref().map(ColumnLog::rows), Some(0));
    assert_ne!(with.final_hash, without.final_hash);
    Ok(())
}

/// `text`'s aircraft over `ground` with its throttle closed, 1 m up in level flight.
fn gliding(text: &str, airspeed_m_s: f64, ground: &Ground) -> Result<Gliding, Failure> {
    let airframe = airframe(text)?;
    let choice = PropulsorChoice::default();
    let plant = FixedWingPlant::from_airframe(&airframe, choice, sea_level(), HZ)?;
    let level = TrimTarget {
        airspeed_m_s,
        climb_rad: 0.0,
        turn_radius_m: None,
    };
    let mut state = trim(&plant, level)?.state;
    state.body.position = Vec3::new(0.0, 0.0, -1.0);
    let gains = design(&plant, airspeed_m_s)?;
    let closed = WingPilotCommand::Stabilized(Sticks {
        throttle: -1.0,
        ..Sticks::default()
    });
    let mode = WingMode::Pilot(WingPilot::new(closed));
    let mut flight = WingFlight::new(plant, gains, mode, HZ).map_err(|e| format!("{e:?}"))?;
    flight.set_ground(GroundContact::new(&airframe, ground)?);
    Ok(Simulation::new(flight, Rkmk4, state, HZ).map_err(|e| format!("{e:?}"))?)
}

/// Fixed-wing aircraft with their throttle closed come down, slide and stop, right side up.
#[test]
fn wings_slide_to_a_stop_on_their_bellies() -> Result<(), Failure> {
    let ground = load_scenario("g.toml", &holding(1.0, 1.0, GROUND))?.ground;
    let ground = ground.ok_or("a ground")?;
    for (text, airspeed_m_s) in [(AEROSONDE, 25.0), (X8, 18.0)] {
        let mut own = gliding(text, airspeed_m_s, &ground)?;
        for _ in 0..20_000 {
            own.step();
        }
        let body = own.current().body.to_state().ok_or("a state")?;
        assert!(body.velocity_m_s.norm() < 1e-3, "{body:?}");
        assert!(body.position_m.x > 5.0, "{body:?}");
        assert!((-0.2..0.0).contains(&body.position_m.z), "{body:?}");
        let up = body.q_wb.rotate(Vec3::new(0.0, 0.0, 1.0));
        assert!(up.z > 0.95, "{up:?}");
        let on = own.model().ground().ok_or("a ground")?;
        assert!(on.touches().count() > 0);
    }
    Ok(())
}

/// Ground needs an airframe that says what of it touches it, and coefficients that make sense.
#[test]
fn a_ground_that_cannot_be_used_is_refused() -> Result<(), Failure> {
    let scenario = load_scenario("hold.toml", &holding(1.0, 1.0, GROUND))?;
    let mut bare = airframe(EXAMPLE)?;
    bare.collision = None;
    let refused = Session::new(&scenario, &bare)
        .map(|_| ())
        .err()
        .ok_or("a refusal")?;
    let said = refused.to_string();
    assert!(said.contains("has no [collision] table"), "{said}");
    for (table, field) in [
        ("[ground]\nfriction = -0.1\n", "ground.friction"),
        ("[ground]\nfriction = 5.1\n", "ground.friction"),
        (
            "[ground]\nfriction = 0.5\nrestitution = 1.1\n",
            "ground.restitution",
        ),
    ] {
        let error = load_scenario("hold.toml", &holding(1.0, 1.0, table)).err();
        let reason = error.ok_or("a refusal")?.to_string();
        assert!(reason.contains(field), "{reason}");
    }
    Ok(())
}

/// Without ground a mission is not a pilot's flight: it does not end when it dips below height 0.
#[test]
fn a_mission_without_ground_goes_on_below_height_zero() -> Result<(), Failure> {
    let down = "[[events]]\npush = { time_s = 0.1, velocity_m_s = [0.0, 0.0, 4.0] }\n";
    let mut own = session(EXAMPLE, 0.3, down)?;
    let mut lowest_m = f64::NEG_INFINITY;
    for _ in 0..1000 {
        assert_eq!(own.step(1)?, 1);
        lowest_m = lowest_m.max(motion(&own).0[2]);
    }
    assert!(lowest_m > 0.1, "{lowest_m}");
    assert_eq!(own.touchdown(), None);
    Ok(())
}
