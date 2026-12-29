//! The magnetometer and the rangefinder in flight
//! ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)): against the attitude, the battery's
//! current and the ground and obstacles under the aircraft.

use mjk_math::{Body, Quat, Rotation, UnitQuat, Vec3, World};
use mjk_sensors::gauge::GaugeData;
use mjk_sensors::gnss::Geodetic;
use mjk_sensors::magnetic::{MagnetometerData, field_t};
use mjk_sensors::rangefinder::RangefinderData;
use mjk_sim::config::{Airframe, load_airframe};
use mjk_sim::flight::sensing::Readings;
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::snapshot::fields;

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const CROSSWIND: &str = include_str!("../../../scenarios/fixed-wing/x8-crosswind.toml");

/// The X500 in hover 5 m up, pushed north and east on the way.
const HOVER: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"hover\"\n\
    sensors = true\n\
    airframe = \"x500.toml\"\n\
    rotor_model = \"coefficients\"\n\
    duration_s = 10.0\n\
    start_m = [0.0, 0.0, -5.0]\n\
    cruise_m_s = 2.0\n\
    mission = []\n\
    [[events]]\n\
    push = { time_s = 0.1, velocity_m_s = [1.0, 2.0, 0.0] }\n";

/// What a current of one ampere adds, T/A.
const EFFECT_T_A: Vec3<Body> = Vec3::new(1e-7, -2e-7, 3e-7);

type Failure = Box<dyn std::error::Error>;

/// `text` with a perfect compass near a wire, and a perfect rangefinder ahead of the center.
fn clean(text: &str) -> Result<Airframe, Failure> {
    let mut airframe = load_airframe("own.toml", text)?.airframe;
    let own = load_airframe("x500.toml", X500)?.airframe.sensors;
    let mut sensors = own.ok_or("the X500 has sensors")?;
    sensors.magnetometer = Some(MagnetometerData {
        rate_hz: 1000,
        noise_t: 0.0,
        drift_t: 0.0,
        hard_iron_t: 0.0,
        soft_iron: 0.0,
        current_effect_t_a: EFFECT_T_A,
        range_t: 1.0,
        resolution_t: 0.0,
    });
    sensors.rangefinder = Some(RangefinderData {
        gauge: GaugeData {
            rate_hz: 1000,
            noise: 0.0,
            drift: 0.0,
            turn_on_bias: 0.0,
            scale_error: 0.0,
            resolution: 0.0,
        },
        least_m: 0.1,
        most_m: 12.0,
        offset_m: Vec3::new(0.3, -0.2, 0.1),
    });
    airframe.sensors = Some(sensors);
    Ok(airframe)
}

fn session(text: &str, airframe: &Airframe) -> Result<AnySession, Failure> {
    let flyable = Flyable::load("flight.toml", text)?;
    AnySession::new(&flyable, airframe).map_err(|error| error.to_string().into())
}

fn step(session: &mut AnySession, ticks: u32) -> Result<Readings, Failure> {
    let flown = session.step(ticks).map_err(|error| error.to_string())?;
    assert_eq!(flown, ticks);
    Ok(*session.readings().ok_or("the sensors run")?)
}

fn of(session: &AnySession, name: &str) -> Result<f64, Failure> {
    let row = session.snapshot();
    let mut found = fields().zip(row);
    let (_, value) = found
        .find(|(channel, _)| channel.name == name)
        .ok_or(name)?;
    Ok(value)
}

/// The position, m, and the attitude now.
fn pose(session: &AnySession) -> Result<(Vec3<World>, Rotation<World, Body>), Failure> {
    let own = |name: &str| of(session, name);
    let turned = Quat::new(
        own("attitude_w")?,
        own("attitude_x")?,
        own("attitude_y")?,
        own("attitude_z")?,
    );
    Ok((
        Vec3::new(own("north")?, own("east")?, own("down")?),
        Rotation::from_unit_quat(UnitQuat::new(turned).ok_or("an attitude")?),
    ))
}

fn near(found: f64, expected: f64, within: f64) {
    assert!(
        (found - expected).abs() <= within,
        "{found} is not within {within} of {expected}"
    );
}

/// The field in Zurich in `year`, where a flight without a `[home]` is, T.
fn zurich_t(year: f64) -> Result<Vec3<World>, Failure> {
    let place = Geodetic {
        latitude_rad: 47.397_742_f64.to_radians(),
        longitude_rad: 8.545_594_f64.to_radians(),
        altitude_m: 0.0,
    };
    Ok(field_t(&place, year)?)
}

/// Holds the compass of `flight` against the attitude, the current and `earth_t`.
fn check_compass(
    flight: &AnySession,
    read: &Readings,
    earth_t: Vec3<World>,
) -> Result<(), Failure> {
    let (_, attitude) = pose(flight)?;
    let current_a = of(flight, "battery_current")?;
    assert!(current_a > 1.0, "{current_a}");
    let expected = attitude.inverse().rotate(earth_t) + EFFECT_T_A * current_a;
    let off_t = read.magnetic_t.ok_or("a compass")? - expected;
    near(off_t.norm(), 0.0, 1e-15);
    Ok(())
}

#[test]
fn a_compass_turns_with_the_vehicle() -> Result<(), Failure> {
    let mut flight = session(HOVER, &clean(X500)?)?;
    let mut leaned: f64 = 0.0;
    for _ in 0..10 {
        let read = step(&mut flight, 50)?;
        check_compass(&flight, &read, zurich_t(2027.5)?)?;
        let down = pose(&flight)?.1.rotate(Vec3::new(0.0, 0.0, 1.0));
        leaned = leaned.max(libm::hypot(down.x, down.y));
    }
    assert!(leaned > 0.1, "{leaned}");
    let dated = format!(
        "{HOVER}[home]\nlatitude_deg = 47.397742\nlongitude_deg = 8.545594\nyear = 2025.25\n"
    );
    let mut earlier = session(&dated, &clean(X500)?)?;
    let read = step(&mut earlier, 50)?;
    check_compass(&earlier, &read, zurich_t(2025.25)?)?;
    Ok(())
}

#[test]
fn a_compass_turns_with_an_airplane() -> Result<(), Failure> {
    let text = CROSSWIND.replacen("airframe =", "sensors = true\nairframe =", 1);
    let mut flight = session(&text, &clean(X8)?)?;
    for _ in 0..5 {
        let read = step(&mut flight, 1000)?;
        check_compass(&flight, &read, zurich_t(2027.5)?)?;
    }
    Ok(())
}

#[test]
fn a_rangefinder_sees_a_slope_along_the_body() -> Result<(), Failure> {
    let airframe = clean(X500)?;
    let slope = "[ground]\nfriction = 0.6\nslope_deg = 10.0\nuphill_deg = 90.0\n";
    let mut flight = session(&format!("{HOVER}{slope}"), &airframe)?;
    let offset_m = Vec3::new(0.3, -0.2, 0.1) - airframe.mass.cg_m();
    let rise = libm::tan(10.0_f64.to_radians());
    for _ in 0..10 {
        let read = step(&mut flight, 50)?;
        let (place_m, attitude) = pose(&flight)?;
        let from_m = place_m + attitude.rotate(offset_m);
        let along = attitude.rotate(Vec3::new(0.0, 0.0, 1.0));
        // The ground is where z = −rise · y.
        let expected_m = -(from_m.z + rise * from_m.y) / (along.z + rise * along.y);
        near(read.range_m.ok_or("ground")?, expected_m, 1e-9);
    }
    Ok(())
}

#[test]
fn a_rangefinder_sees_a_roof_before_the_ground() -> Result<(), Failure> {
    let airframe = clean(X500)?;
    let ground = "[ground]\nfriction = 0.6\n";
    let shed = "[[obstacles]]\nbuilding = { name = \"shed\", foot_m = [0.0, 0.0, 0.0], \
                size_m = [4.0, 4.0, 3.0], yaw_deg = 0.0 }\n";
    // Its beam starts 0.1 m under the airframe's reference point.
    let low_m = 0.1 - airframe.mass.cg_m().z;
    let cases = [
        (ground.to_owned(), Some(5.0)),
        (format!("{ground}{shed}"), Some(2.0)),
        (shed.to_owned(), Some(2.0)),
        (String::new(), None),
    ];
    for (around, height_m) in cases {
        let mut flight = session(&format!("{HOVER}{around}"), &airframe)?;
        let read = step(&mut flight, 1)?;
        assert_eq!(read.range_m.is_some(), height_m.is_some(), "{around}");
        for (found_m, expected_m) in read.range_m.into_iter().zip(height_m) {
            near(found_m, expected_m - low_m, 1e-4);
        }
    }
    // Too high.
    let high = HOVER.replacen("-5.0", "-13.0", 1);
    let mut flight = session(&format!("{high}{ground}"), &airframe)?;
    assert_eq!(step(&mut flight, 1)?.range_m, None);
    Ok(())
}

#[test]
fn the_fingerprint_holds_both_sensors() -> Result<(), Failure> {
    let both = clean(X500)?;
    let mut compass = both.clone();
    let mut finder = both.clone();
    compass.sensors.as_mut().ok_or("sensors")?.rangefinder = None;
    finder.sensors.as_mut().ok_or("sensors")?.magnetometer = None;
    let mut hashes = Vec::new();
    for airframe in [&both, &compass, &finder] {
        let mut flight = session(HOVER, airframe)?;
        step(&mut flight, 5)?;
        hashes.push(flight.state_hash());
    }
    hashes.sort_unstable();
    hashes.dedup();
    assert_eq!(hashes.len(), 3);
    Ok(())
}
