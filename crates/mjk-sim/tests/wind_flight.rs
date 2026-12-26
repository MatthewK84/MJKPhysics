//! Multirotors in wind (#54): every rotor and the drag meet the air at their own point, a vehicle
//! that holds its position leans into the wind by the tilt at which its drag is balanced, and the
//! wind is a scenario's, repeats with its seed and counts in the fingerprint.

use mjk_aero::rotor::RotorTier;
use mjk_dynamics::RigidBodyState;
use mjk_env::G0_M_S2;
use mjk_env::wind::{Gust, GustShape, Profile, SteadyWind, WindField, WindSample};
use mjk_math::{Body, EulerAngles, Rotation, Vec3, World};
use mjk_sim::config::{Airframe, load_airframe, load_scenario, rotor_span_m, sea_level};
use mjk_sim::log::Channel;
use mjk_sim::scenario::{Flown, Session, fly};
use mjk_sim::snapshot::fields;
use mjk_sim::telemetry::TELEMETRY_FIELDS;
use mjk_sim::vehicle::{Multirotor, VehicleLoads};

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");
const WINDY: &str = include_str!("../../../scenarios/windy-hover.toml");

/// Rotor speeds that differ, so that no rotor can stand in for another, rad/s.
const SPEEDS_RAD_S: [f64; 4] = [540.0, 560.0, 580.0, 600.0];

type Failure = Box<dyn std::error::Error>;

fn airframe(text: &str) -> Result<Airframe, Failure> {
    Ok(load_airframe("airframe.toml", text)?.airframe)
}

/// A hold of `duration_s`, 10 m up, then `rest`.
fn holding(duration_s: f64, rest: &str) -> String {
    format!(
        "schema_version = 1\n\
         kind = \"scenario\"\n\
         name = \"hold\"\n\
         airframe = \"quad.toml\"\n\
         rotor_model = \"coefficients\"\n\
         duration_s = {duration_s:?}\n\
         start_m = [0.0, 0.0, -10.0]\n\
         cruise_m_s = 2.0\n\
         [[mission]]\n\
         hold = {{ duration_s = {duration_s:?} }}\n\
         {rest}"
    )
}

fn session(airframe_text: &str, duration_s: f64, rest: &str) -> Result<Session, Failure> {
    let scenario = load_scenario("hold.toml", &holding(duration_s, rest))?;
    Ok(Session::new(&scenario, &airframe(airframe_text)?)?)
}

fn flown(rest: &str) -> Result<Flown, Failure> {
    let scenario = load_scenario("hold.toml", &holding(1.0, rest))?;
    Ok(fly(&scenario, &airframe(EXAMPLE)?)?)
}

/// The number called `name` among `channels` and their `values`; NaN, which no test accepts, if
/// there is none.
fn called(name: &str, channels: impl Iterator<Item = Channel>, values: &[f64]) -> f64 {
    let mut named = channels.zip(values);
    let found = named.find(|(channel, _)| channel.name == name);
    found.map_or(f64::NAN, |(_, value)| *value)
}

fn shown(session: &Session, name: &str) -> f64 {
    called(name, TELEMETRY_FIELDS.into_iter(), &session.telemetry())
}

fn state(session: &Session, name: &str) -> f64 {
    called(name, fields(), &session.snapshot())
}

/// A vehicle 100 m up, turned about every axis and turning, moving at `velocity_m_s`.
fn turned(velocity_m_s: Vec3<World>) -> RigidBodyState {
    RigidBodyState {
        position_m: Vec3::new(3.0, -2.0, -100.0),
        velocity_m_s,
        q_wb: Rotation::from_euler(EulerAngles {
            yaw_rad: 1.1,
            pitch_rad: -0.2,
            roll_rad: 0.3,
        }),
        omega_rad_s: Vec3::new(0.4, -0.3, 0.2),
    }
}

/// The largest difference between two vehicles' loads, N and N·m.
fn apart(a: &VehicleLoads, b: &VehicleLoads) -> f64 {
    let force = (a.loads.force_w - b.loads.force_w).norm();
    let moment = (a.loads.moment_b - b.loads.moment_b).norm();
    let drag = (a.drag_b - b.drag_b).norm();
    let rotors = a.rotors.iter().zip(&b.rotors);
    let shares = rotors.map(|(one, other)| (one.force_b - other.force_b).norm());
    shares.fold(force.max(moment).max(drag), f64::max)
}

/// A steady wind of `speed_m_s` from the west at every height.
fn westerly(speed_m_s: f64) -> Result<WindSample, Failure> {
    let from_rad = 270.0_f64.to_radians();
    let steady = SteadyWind::new(speed_m_s, from_rad, 10.0, Profile::Uniform)?;
    Ok(WindSample::steady(steady, 100.0))
}

/// Only the motion through the air counts: standing in a wind and flying against still air at the
/// wind's speed give the same loads, for every tier.
#[test]
fn a_wind_loads_the_vehicle_as_flying_through_still_air_does() -> Result<(), Failure> {
    let quad = airframe(EXAMPLE)?;
    let wind = westerly(7.0)?;
    let ground_m_s = Vec3::new(2.0, 1.0, -0.5);
    let relative_m_s = ground_m_s - Vec3::new(0.0, 7.0, 0.0);
    for tier in RotorTier::ALL {
        let vehicle = Multirotor::from_airframe(&quad, Some(tier))?;
        let air = sea_level();
        let blown = vehicle.loads_in(&turned(ground_m_s), &SPEEDS_RAD_S, &[], &air, Some(&wind))?;
        let flying = vehicle.loads(&turned(relative_m_s), &SPEEDS_RAD_S, &air)?;
        assert!(apart(&blown, &flying) < 1e-12, "{tier:?}");
        let calm = vehicle.loads(&turned(ground_m_s), &SPEEDS_RAD_S, &air)?;
        assert!(apart(&blown, &calm) > 0.1, "{tier:?}");
    }
    Ok(())
}

/// Air that turns about the center of mass with the vehicle leaves only the vehicle's own speed at
/// every hub, and none at the drag's center.
#[test]
fn every_rotor_meets_the_air_at_its_own_hub() -> Result<(), Failure> {
    let vehicle = Multirotor::from_airframe(&airframe(EXAMPLE)?, Some(RotorTier::BemtOblique))?;
    let turning = turned(Vec3::new(4.0, 0.0, 1.0));
    let mut wind = WindSample::calm();
    wind.rotation_rad_s = turning.q_wb.rotate(turning.omega_rad_s);
    let air = sea_level();
    let with_air = vehicle.loads_in(&turning, &SPEEDS_RAD_S, &[], &air, Some(&wind))?;
    let mut straight = turning;
    straight.omega_rad_s = Vec3::zero();
    let plain = vehicle.loads(&straight, &SPEEDS_RAD_S, &air)?;
    for (one, other) in with_air.rotors.iter().zip(&plain.rotors) {
        assert!((one.force_b - other.force_b).norm() < 1e-9);
    }
    // The drag does not feel the vehicle's own turning, but the air's at its center it does.
    let drag = vehicle.drag().ok_or("the example has drag")?;
    let to_body = turning.q_wb.inverse();
    let turns = turning.omega_rad_s.cross(drag.lever_m());
    let through_b: Vec3<Body> = to_body.rotate(turning.velocity_m_s) - turns;
    let wanted = drag.force_b(through_b, air.density_kg_m3);
    assert!((with_air.drag_b - wanted).norm() < 1e-12);
    assert!((plain.drag_b - wanted).norm() > 1e-4);
    Ok(())
}

/// The drag along the body axis across the wind is ½ρ·A·W²·cos θ, and the weight's part along it
/// m·g·sin θ, so tan θ = ½ρ·A·W²/(m·g), Eq. (VEH-10): tier 0's rotors push along their axes only.
#[test]
fn holding_a_position_in_a_steady_wind_takes_the_tilt_that_balances_the_drag() -> Result<(), Failure>
{
    let quad = airframe(EXAMPLE)?;
    let vehicle = Multirotor::from_airframe(&quad, None)?;
    let area_m2 = vehicle.drag().ok_or("the example has drag")?.area_m2()[1];
    let weight_n = quad.mass.mass_kg() * G0_M_S2;
    for speed_m_s in [5.0, 10.0, 15.0] {
        let wind = format!("[wind]\nspeed_m_s = {speed_m_s:?}\nfrom_deg = 270.0\n");
        let mut session = session(EXAMPLE, 40.0, &wind)?;
        assert_eq!(session.step(40_000)?, 40_000);
        let pressure_pa = 0.5 * sea_level().density_kg_m3 * speed_m_s * speed_m_s;
        let wanted_rad = libm::atan2(pressure_pa * area_m2, weight_n);
        let (roll_rad, pitch_rad) = (shown(&session, "roll"), shown(&session, "pitch"));
        // Nose north and the wind from the west: it leans left, into the wind.
        let error = (roll_rad + wanted_rad).abs() / wanted_rad;
        assert!(
            error < 1e-3,
            "{speed_m_s} m/s: {roll_rad} rad for −{wanted_rad}"
        );
        assert!(pitch_rad.abs() < 1e-3 * wanted_rad, "{pitch_rad}");
        let away = state(&session, "east").abs() + state(&session, "north").abs();
        assert!(away < 0.01, "{speed_m_s} m/s: {away} m");
        assert!((shown(&session, "airspeed") - speed_m_s).abs() < 1e-3);
        assert!(shown(&session, "ground_speed") < 1e-3);
    }
    Ok(())
}

/// The vehicle starts in still air's hover: its own speed is nothing, and the air's is the wind's
/// at its height before the first tick.
#[test]
fn the_wind_is_there_from_the_start() -> Result<(), Failure> {
    let table = "[wind]\nspeed_m_s = 8.0\nfrom_deg = 0.0\nreference_height_m = 5.0\n\
                 profile = { power = { exponent = 0.5 } }\n";
    let mut session = session(EXAMPLE, 1.0, table)?;
    let wanted = 8.0 * 2.0_f64.sqrt();
    assert!((shown(&session, "airspeed") - wanted).abs() < 1e-9);
    assert!(shown(&session, "ground_speed") < 1e-12);
    // And it stays that of its height once the flight goes on.
    assert_eq!(session.step(10)?, 10);
    assert!((shown(&session, "airspeed") - wanted).abs() < 0.05);
    Ok(())
}

/// 2 m/s of air rising from 0.2 s on: the airspeed follows the gust and the vehicle is lifted.
#[test]
fn a_gust_is_met_at_its_time() -> Result<(), Failure> {
    let table = "[wind]\nspeed_m_s = 0.0\nfrom_deg = 0.0\n\
                 [[wind.gusts]]\n\
                 step = { time_s = 0.2, velocity_m_s = [0.0, 0.0, -2.0], length_m = 0.01 }\n";
    let mut session = session(EXAMPLE, 1.0, table)?;
    assert_eq!(session.step(200)?, 200);
    assert!(shown(&session, "airspeed") < 1e-3);
    assert_eq!(session.step(100)?, 100);
    assert!((shown(&session, "airspeed") - 2.0).abs() < 0.1);
    // Carried up with the air, it meets that much less of it.
    let climb_m_s = -state(&session, "velocity_down");
    assert!(climb_m_s > 0.004, "{climb_m_s} m/s");
    let met_m_s = shown(&session, "airspeed") + climb_m_s;
    assert!((met_m_s - 2.0).abs() < 1e-3, "{met_m_s} m/s");
    Ok(())
}

/// With a dead calm asked for, the flight is still air's to the last bit. Turbulence of no strength
/// does not move the vehicle either, but its filters run and are part of the fingerprint.
#[test]
fn a_calm_flies_as_still_air_and_turbulence_counts_in_the_fingerprint() -> Result<(), Failure> {
    let still = flown("")?;
    let calm = "[wind]\nspeed_m_s = 0.0\nfrom_deg = 0.0\n";
    assert_eq!(still, flown(calm)?);
    let faint = flown(&format!(
        "{calm}turbulence = {{ spectrum = \"dryden\", w20_m_s = 0.0 }}\n"
    ))?;
    assert_eq!(still.log, faint.log);
    assert_ne!(still.final_hash, faint.final_hash);
    Ok(())
}

#[test]
fn turbulence_repeats_with_its_seed() -> Result<(), Failure> {
    let table = "[wind]\nspeed_m_s = 8.0\nfrom_deg = 90.0\n\
                 turbulence = { spectrum = \"von-karman\" }\n";
    let once = flown(table)?;
    assert_eq!(once, flown(table)?);
    let scenario = load_scenario("hold.toml", &format!("seed = 3\n{}", holding(1.0, table)))?;
    let other = fly(&scenario, &airframe(EXAMPLE)?)?;
    assert_ne!(once.log, other.log);
    Ok(())
}

/// The span of the air a multirotor averages over reaches from tip to tip across its center.
#[test]
fn a_multirotor_spans_its_blade_tips() -> Result<(), Failure> {
    let quad = airframe(EXAMPLE)?;
    let cg_m = quad.mass.cg_m();
    let hub_m: Vec3<Body> = Vec3::new(0.1591, 0.1591, -0.035);
    let wanted = 2.0 * (hub_m - cg_m).norm() + 0.254;
    assert!((rotor_span_m(&quad) - wanted).abs() < 1e-12);
    let small = rotor_span_m(&airframe(CRAZYFLIE)?);
    assert!((0.13..0.15).contains(&small), "{small} m");
    Ok(())
}

/// Turbulence is filtered over a span of at least 0.1 m; a smaller vehicle is refused, not flown.
#[test]
fn a_vehicle_too_small_for_the_turbulence_is_refused() -> Result<(), Failure> {
    let mut tiny = airframe(EXAMPLE)?;
    let cg_m = tiny.mass.cg_m();
    for rotor in &mut tiny.rotors {
        rotor.position_m = cg_m + (rotor.position_m - cg_m) * 0.1;
    }
    for propeller in tiny.propellers.values_mut() {
        propeller.diameter_m = 0.05;
    }
    let table = "[wind]\nspeed_m_s = 8.0\nfrom_deg = 90.0\n\
                 turbulence = { spectrum = \"dryden\" }\n";
    let scenario = load_scenario("hold.toml", &holding(1.0, table))?;
    let wind = scenario.wind.as_ref().ok_or("the scenario has wind")?;
    assert!(wind.field(rotor_span_m(&tiny), scenario.seed).is_err());
    assert!(
        wind.field(rotor_span_m(&airframe(EXAMPLE)?), scenario.seed)
            .is_ok()
    );
    let error = Session::new(&scenario, &tiny).err().ok_or("refused")?;
    let reason = error.to_string();
    let expected = "the airframe cannot fly in this wind: ";
    assert!(reason.starts_with(expected), "{reason}");
    Ok(())
}

#[test]
fn the_windy_example_passes_its_assertions() -> Result<(), Failure> {
    let scenario = load_scenario("windy-hover.toml", WINDY)?;
    let run = fly(&scenario, &airframe(EXAMPLE)?)?;
    assert_eq!(run.verdicts.len(), 2);
    for verdict in &run.verdicts {
        assert!(verdict.passed(), "{verdict}");
    }
    Ok(())
}

/// The wind a scenario's table gives is the one the models make from the same numbers.
#[test]
fn a_scenarios_wind_is_the_models() -> Result<(), Failure> {
    let table = "[wind]\nspeed_m_s = 6.0\nfrom_deg = 45.0\n\
                 profile = { log = { roughness_m = 0.1 } }\n\
                 [[wind.gusts]]\n\
                 pulse = { time_s = 0.0, velocity_m_s = [1.0, 2.0, 3.0], length_m = 4.0 }\n";
    let scenario = load_scenario("hold.toml", &holding(1.0, table))?;
    let mut found = scenario.wind.ok_or("wind")?.field(0.5, scenario.seed)?;
    let profile = Profile::Log { roughness_m: 0.1 };
    let steady = SteadyWind::new(6.0, 45.0_f64.to_radians(), 10.0, profile)?;
    let gust = Gust::new(0.0, Vec3::new(1.0, 2.0, 3.0), 4.0, GustShape::Pulse)?;
    let mut wanted = WindField::new(steady, None, vec![gust], 1e-3);
    for tick in 0..500_u32 {
        let time_s = f64::from(tick) * 1e-3;
        let velocity = Vec3::new(1.0, 0.0, 0.0);
        let one = found.step(time_s, 12.0, velocity);
        assert_eq!(one, wanted.step(time_s, 12.0, velocity), "{time_s} s");
    }
    Ok(())
}
