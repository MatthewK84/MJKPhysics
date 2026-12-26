//! The ground under multirotors and fixed-wing aircraft
//! ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)): vehicles land and rest on what their
//! airframe files say touches it, fly off again, and fly the same as ever above it.

use mjk_control::fixed_wing::{WingPilot, WingPilotCommand};
use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState, Rkmk4, World as Simulation};
use mjk_env::G0_M_S2;
use mjk_math::{Body, Vec3};
use mjk_sim::analysis::{TrimTarget, design, trim};
use mjk_sim::config::{Airframe, Ground, load_airframe, load_scenario, sea_level};
use mjk_sim::flight::contacts::{CONTACT_CHANNELS, Contacts, standing};
use mjk_sim::flight::fixed_wing::{FixedWingPlant, PropulsorChoice, WingFlight, WingMode};
use mjk_sim::log::ColumnLog;
use mjk_sim::scenario::{Flown, Session, fly};

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");

const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const SLOPE: &str = include_str!("../../../scenarios/x500-slope.toml");
const HZ: u32 = 1000;
const DT_S: f64 = 1e-3;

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
        // The legs give way a little under the weight.
        assert!(
            (0.0..1e-3).contains(&(down + stands_m)),
            "{stands_m}: {down}"
        );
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
    flight.set_contacts(Contacts::new(&airframe, Some(ground))?);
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
        let on = own.model().contacts().ok_or("a ground")?;
        assert!(on.touches().count() > 0);
    }
    Ok(())
}

/// A belly slows an aircraft down by Coulomb's μg, once the wings carry next to nothing: the friction
/// is the geometric mean of the skin's and the ground's.
#[test]
fn skids_brake_as_friction_says() -> Result<(), Failure> {
    let ground = load_scenario("g.toml", &holding(1.0, 1.0, GROUND))?.ground;
    let mut own = gliding(X8, 18.0, &ground.ok_or("a ground")?)?;
    let mut marks = Vec::new();
    for tick in 0..20_000_u32 {
        own.step();
        let speed = own.current().body.velocity.norm();
        marks.push((f64::from(tick) * DT_S, speed));
    }
    let time_below = |limit: f64| marks.iter().find(|mark| mark.1 < limit).copied();
    let (fast, slow) = (time_below(2.0), time_below(0.5));
    let ((early_s, fast), (late_s, slow)) = fast.zip(slow).ok_or("a stop")?;
    let braking = (fast - slow) / (late_s - early_s);
    let wanted = G0_M_S2 * (0.5_f64 * 0.6).sqrt();
    assert!((braking / wanted - 1.0).abs() < 0.03, "{braking} {wanted}");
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
        (
            "[ground]\nfriction = 0.5\nslope_deg = 60.1\n",
            "ground.slope_deg",
        ),
        (
            "[ground]\nfriction = 0.5\nslope_deg = -1.0\n",
            "ground.slope_deg",
        ),
        (
            "[ground]\nfriction = 0.5\nuphill_deg = inf\n",
            "ground.uphill_deg",
        ),
        ("[ground]\nfriction = 0.5\nstanding = true\n", "start_m[2]"),
    ] {
        let error = load_scenario("hold.toml", &holding(1.0, 1.0, table)).err();
        let reason = error.ok_or("a refusal")?.to_string();
        assert!(reason.contains(field), "{reason}");
    }
    Ok(())
}

/// A vehicle that starts standing 1 m up a slope of 45° starts 1 m higher.
#[test]
fn a_standing_start_is_on_the_slope() -> Result<(), Failure> {
    let table = "[ground]\nfriction = 0.5\nslope_deg = 45.0\nstanding = true\n";
    let level = holding(1.0, 1.0, table);
    assert!(load_scenario("hold.toml", &level).is_err());
    let uphill = level.replace("start_m = [0.0,", "start_m = [1.0,");
    assert!(load_scenario("hold.toml", &uphill)?.start_m.x > 0.0);
    Ok(())
}

/// Ground with the friction `friction` that rises by `slope_deg` toward the heading `uphill_deg`.
fn slope(friction: f64, slope_deg: f64, uphill_deg: f64) -> Result<Ground, Failure> {
    let table = format!(
        "[ground]\nfriction = {friction:?}\nslope_deg = {slope_deg:?}\nuphill_deg = {uphill_deg:?}\n"
    );
    let ground = load_scenario("g.toml", &holding(1.0, 1.0, &table))?.ground;
    Ok(ground.ok_or("a ground")?)
}

#[test]
fn a_slope_rises_uphill_and_nowhere_else() -> Result<(), Failure> {
    let ground = slope(0.5, 30.0, 60.0)?;
    let rise = 1.0 / 3.0_f64.sqrt();
    for (north, east, height_m) in [
        (0.5, 0.75_f64.sqrt(), rise),
        (-0.75_f64.sqrt(), 0.5, 0.0),
        (-1.0, -3.0_f64.sqrt(), -2.0 * rise),
    ] {
        let found_m = ground.height_m(Vec3::new(north, east, 7.0));
        assert!((found_m - height_m).abs() < 1e-12, "{found_m}");
    }
    // What stands on it keeps its heading, with its z axis into the ground.
    let into = ground.attitude::<Body>().rotate(Vec3::new(0.0, 0.0, 1.0));
    let normal = Vec3::new(rise * 0.5, rise * 0.75_f64.sqrt(), 1.0);
    assert!((into - normal / normal.norm()).norm() < 1e-12, "{into:?}");
    let ahead = ground.attitude::<Body>().rotate(Vec3::new(1.0, 0.0, 0.0));
    assert!(ahead.y.abs() < 1e-12 && ahead.x > 0.0, "{ahead:?}");
    Ok(())
}

/// Lets `text`'s airframe stand on `ground` with its rotors stopped for `ticks`, and gives where it
/// is after each.
fn stood(text: &str, ground: &Ground, ticks: u32) -> Result<Vec<RigidBodyState>, Failure> {
    let airframe = airframe(text)?;
    let mut contact = Contacts::new(&airframe, Some(ground))?;
    let mut state = standing(&airframe, ground, Vec3::zero())?;
    let mut states = vec![state];
    for _ in 0..ticks {
        contact.begin(&RigidBodyCoordinates::from(state));
        let velocity_m_s = state.velocity_m_s + Vec3::new(0.0, 0.0, G0_M_S2 * DT_S);
        let free = RigidBodyState {
            position_m: state.position_m + velocity_m_s * DT_S,
            velocity_m_s,
            q_wb: state.q_wb.plus(state.omega_rad_s * DT_S),
            ..state
        };
        let mut end = RigidBodyCoordinates::from(free);
        contact.finish(&mut end, DT_S);
        state = end.to_state().ok_or("a state")?;
        states.push(state);
    }
    Ok(states)
}

/// On a slope less steep than its friction angle a landed vehicle rests, and on a steeper one it
/// slides, as fast as Coulomb's law says.
#[test]
fn landed_vehicles_rest_below_the_friction_angle_and_slide_above_it() -> Result<(), Failure> {
    for text in [EXAMPLE, X500, CRAZYFLIE] {
        let own = airframe(text)?.collision.ok_or("a [collision] table")?;
        let friction = (own.material.friction * 0.2).sqrt();
        let angle_deg = libm::atan(friction).to_degrees();
        for uphill_deg in [0.0, 90.0, 215.0] {
            let gentle = stood(text, &slope(0.2, 0.95 * angle_deg, uphill_deg)?, 3000)?;
            let [first, .., last] = gentle.as_slice() else {
                return Err("no states".into());
            };
            let moved_m = (last.position_m - first.position_m).norm();
            assert!(
                moved_m < 3e-3 && last.velocity_m_s.norm() < 1e-9,
                "{moved_m}"
            );

            let steep_deg: f64 = 1.05 * angle_deg;
            let steep = stood(text, &slope(0.2, steep_deg, uphill_deg)?, 2000)?;
            let speeds =
                [1000, 2000].map(|tick| steep.get(tick).map(|state| state.velocity_m_s.norm()));
            let [Some(before_m_s), Some(after_m_s)] = speeds else {
                return Err("no states".into());
            };
            let (sine, cosine) = libm::sincos(steep_deg.to_radians());
            let coulomb_m_s2 = G0_M_S2 * (sine - friction * cosine);
            let found_m_s2 = after_m_s - before_m_s;
            assert!(
                (found_m_s2 / coulomb_m_s2 - 1.0).abs() < 0.02,
                "{found_m_s2} {coulomb_m_s2}"
            );
        }
    }
    Ok(())
}

/// The X500 sinks onto the springs of its legs until they carry its weight.
#[test]
fn a_standing_vehicle_sits_on_its_springs() -> Result<(), Failure> {
    let own = airframe(X500)?;
    let collision = own.collision.as_ref().ok_or("a [collision] table")?;
    let springs = collision.parts.iter().filter_map(|part| part.spring);
    // Each skid touches the ground at both of its ends.
    let stiffness_n_m: f64 = springs.map(|spring| 2.0 * spring.stiffness_n_m).sum();
    let states = stood(X500, &slope(0.2, 0.0, 0.0)?, 3000)?;
    let [first, .., last] = states.as_slice() else {
        return Err("no states".into());
    };
    let sunk_m = last.position_m.z - first.position_m.z;
    let expected_m = own.mass.mass_kg() * G0_M_S2 / stiffness_n_m;
    assert!(
        (sunk_m / expected_m - 1.0).abs() < 0.05,
        "{sunk_m} {expected_m}"
    );
    Ok(())
}

/// A vehicle that stands touches the ground with its lowest part, and with nothing below it.
#[test]
fn a_standing_vehicle_just_touches_the_slope() -> Result<(), Failure> {
    let ground = slope(0.5, 20.0, 130.0)?;
    let at_m = Vec3::new(3.0, -2.0, -ground.height_m(Vec3::new(3.0, -2.0, 0.0)));
    let normal_z = libm::cos(20.0_f64.to_radians());
    for (text, gear_m) in [(EXAMPLE, 0.14), (X500, 0.231), (CRAZYFLIE, 0.0275)] {
        let own = airframe(text)?;
        let body = standing(&own, &ground, at_m)?;
        let up_m = (gear_m - own.mass.cg_m().z) / normal_z;
        let expected_m = at_m - Vec3::new(0.0, 0.0, up_m);
        assert!(
            (body.position_m - expected_m).norm() < 1e-9,
            "{body:?} {expected_m:?}"
        );
    }
    Ok(())
}

/// The X500's flight from a standing start on a slope to a landing on it.
fn there_and_back() -> Result<Session, Failure> {
    let scenario = load_scenario("slope.toml", SLOPE)?;
    Ok(Session::new(&scenario, &airframe(X500)?)?)
}

/// The rotors' speeds, rad/s.
fn rotor_speeds(session: &Session) -> Result<Vec<f64>, Failure> {
    let state = session.snapshot();
    Ok(state.get(14..18).ok_or("four rotors")?.to_vec())
}

#[test]
fn motors_start_from_rest_and_stop_after_the_landing() -> Result<(), Failure> {
    let mut own = there_and_back()?;
    assert!(rotor_speeds(&own)?.iter().all(|speed| speed.abs() < 1e-12));
    own.step(12_000)?;
    let ([_, _, down], _) = motion(&own);
    assert!(down < -1.5, "{down}");
    assert!(rotor_speeds(&own)?.iter().all(|speed| *speed > 100.0));
    own.step(18_000)?;
    let (_, fastest) = motion(&own);
    assert!(fastest < 1e-9, "{fastest}");
    assert!(rotor_speeds(&own)?.iter().all(|speed| speed.abs() < 1e-12));
    Ok(())
}

#[test]
fn a_pilot_keeps_the_motors_after_a_landing() -> Result<(), Failure> {
    let mut own = there_and_back()?;
    own.step(20_000)?;
    assert!(rotor_speeds(&own)?.iter().all(|speed| speed.abs() < 1e-12));
    own.command(acro(-0.5))?;
    own.step(1000)?;
    assert!(rotor_speeds(&own)?.iter().all(|speed| *speed > 10.0));
    Ok(())
}

/// Without a landing at its end a mission keeps the motors turning on the ground.
#[test]
fn motors_keep_turning_when_the_mission_does_not_land() -> Result<(), Failure> {
    let table = format!("{GROUND}standing = true\n");
    let mut own = session(X500, 0.0, &table)?;
    own.step(3000)?;
    assert!(rotor_speeds(&own)?.iter().all(|speed| *speed > 10.0));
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
