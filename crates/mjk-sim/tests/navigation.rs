//! The satellite navigation receiver, the barometer and the airspeed sensor in flight
//! ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)): against the state they read, the
//! latency, `[home]`, and the tables of an airframe file.

use core::f64::consts::PI;

use mjk_core::EngineError;
use mjk_env::G0_M_S2;
use mjk_env::atmosphere::Atmosphere;
use mjk_math::{Vec3, World};
use mjk_sensors::air::{AirspeedData, BarometerData};
use mjk_sensors::gauge::GaugeData;
use mjk_sensors::gnss::GnssData;
use mjk_sim::config::{Airframe, Sensors, load_airframe};
use mjk_sim::flight::sensing::{Readings, Samples};
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::log::Channel;
use mjk_sim::snapshot::fields;
use mjk_sim::telemetry::TELEMETRY_FIELDS;

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const CROSSWIND: &str = include_str!("../../../scenarios/fixed-wing/x8-crosswind.toml");

/// The X500 in hover 5 m up for ten seconds, pushed east on the way.
const HOVER: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"hover\"\n\
    sensors = true\n\
    airframe = \"x500.toml\"\n\
    rotor_model = \"coefficients\"\n\
    duration_s = 10.0\n\
    start_m = [30.0, -40.0, -5.0]\n\
    cruise_m_s = 2.0\n\
    mission = []\n\
    [[events]]\n\
    push = { time_s = 1.0, velocity_m_s = [0.0, 2.0, -1.0] }\n";

const CLEAN: GaugeData = GaugeData {
    rate_hz: 1000,
    noise: 0.0,
    drift: 0.0,
    turn_on_bias: 0.0,
    scale_error: 0.0,
    resolution: 0.0,
};

type Failure = Box<dyn std::error::Error>;

/// `airframe` with sensors that make no errors, on top of the X500's inertial ones.
fn clean(text: &str) -> Result<Airframe, Failure> {
    let mut airframe = load_airframe("own.toml", text)?.airframe;
    let own = load_airframe("x500.toml", X500)?.airframe.sensors;
    airframe.sensors = Some(Sensors {
        gnss: Some(GnssData {
            rate_hz: 10,
            latency_s: 0.12,
            horizontal_m: 0.0,
            vertical_m: 0.0,
            correlation_s: 1.0,
            velocity_m_s: 0.0,
            dropout_share: 0.0,
            dropout_s: 0.1,
        }),
        barometer: Some(BarometerData {
            gauge: CLEAN,
            airflow_error: 0.0,
            downwash_error: 0.0,
        }),
        airspeed: Some(AirspeedData {
            gauge: CLEAN,
            position_error: 0.0,
            range_pa: 1e4,
        }),
        ..own.ok_or("the X500 has sensors")?
    });
    Ok(airframe)
}

fn session(text: &str, airframe: &Airframe) -> Result<AnySession, Failure> {
    let flyable = Flyable::load("flight.toml", text)?;
    AnySession::new(&flyable, airframe).map_err(|error| error.to_string().into())
}

fn step(session: &mut AnySession, ticks: u32) -> Result<(), Failure> {
    let flown = session.step(ticks).map_err(|error| error.to_string())?;
    assert_eq!(flown, ticks);
    Ok(())
}

fn readings(session: &AnySession) -> Result<Readings, Failure> {
    Ok(*session.readings().ok_or("the sensors run")?)
}

/// The value of the channel called `name`.
fn pick(channels: impl Iterator<Item = Channel>, row: &[f64], name: &str) -> Result<f64, Failure> {
    channels
        .zip(row)
        .find(|(channel, _)| channel.name == name)
        .map(|(_, value)| *value)
        .ok_or_else(|| name.into())
}

/// The position, m, and velocity, m/s, now.
fn place(session: &AnySession) -> Result<(Vec3<World>, Vec3<World>), Failure> {
    let row = session.snapshot();
    let of = |name: &str| pick(fields(), &row, name);
    Ok((
        Vec3::new(of("north")?, of("east")?, of("down")?),
        Vec3::new(
            of("velocity_north")?,
            of("velocity_east")?,
            of("velocity_down")?,
        ),
    ))
}

fn near(found: f64, expected: f64, within: f64) {
    assert!(
        (found - expected).abs() <= within,
        "{found} is not within {within} of {expected}"
    );
}

fn still_pa(altitude_m: f64) -> Result<f64, Failure> {
    let air = Atmosphere::standard().at(altitude_m);
    Ok(air.map_err(|error| error.to_string())?.pressure_pa)
}

#[test]
fn a_fix_is_where_the_vehicle_was() -> Result<(), Failure> {
    let mut flight = session(HOVER, &clean(X500)?)?;
    // The state after each tick from 1 on, through the push.
    let mut track = Vec::new();
    for _ in 0..1600 {
        step(&mut flight, 1)?;
        track.push(place(&flight)?);
    }
    let read = readings(&flight)?.gnss.ok_or("a receiver")?;
    // The first fix is for tick 100, and that for tick 1400 came out at tick 1520.
    assert_eq!((read.fixes, read.lost), (14, false));
    near(read.fix.time_s, 1.4, 1e-12);
    let (then_m, then_m_s) = *track.get(1399).ok_or("tick 1400")?;
    near((read.fix.position_m - then_m).norm(), 0.0, 1e-12);
    near((read.fix.velocity_m_s - then_m_s).norm(), 0.0, 1e-12);
    let (now_m, _) = *track.last().ok_or("now")?;
    assert!((read.fix.position_m - now_m).norm() > 0.05);
    Ok(())
}

#[test]
fn a_fix_is_at_home() -> Result<(), Failure> {
    // Without a [home], the origin is PX4's.
    let mut plain = session(HOVER, &clean(X500)?)?;
    step(&mut plain, 300)?;
    let default = readings(&plain)?.gnss.ok_or("a receiver")?.fix.place;
    // 30 m north and 40 m west of it, 5 m up.
    near(
        default.latitude_rad.to_degrees(),
        47.397_742 + 30.0 / 111_179.0,
        1e-7,
    );
    near(
        default.longitude_rad.to_degrees(),
        8.545_594 - 40.0 / 75_486.0,
        1e-7,
    );
    near(default.altitude_m, 5.0, 0.01);
    let away =
        format!("{HOVER}[home]\nlatitude_deg = -33.9\nlongitude_deg = 151.2\naltitude_m = 600.0\n");
    let mut flight = session(&away, &clean(X500)?)?;
    step(&mut flight, 300)?;
    let found = readings(&flight)?.gnss.ok_or("a receiver")?.fix.place;
    near(found.latitude_rad.to_degrees(), -33.9, 1e-3);
    near(found.longitude_rad.to_degrees(), 151.2, 1e-3);
    near(found.altitude_m, 605.0, 0.01);
    Ok(())
}

#[test]
fn a_barometer_reads_the_standard_atmosphere() -> Result<(), Failure> {
    let mut low = session(HOVER, &clean(X500)?)?;
    step(&mut low, 900)?;
    let height_m = -place(&low)?.0.z;
    let pressure_pa = readings(&low)?.pressure_pa.ok_or("a barometer")?;
    near(pressure_pa, still_pa(height_m)?, 1e-9);
    let up = format!("{HOVER}[home]\nlatitude_deg = 0\nlongitude_deg = 0\naltitude_m = 1500\n");
    let mut high = session(&up, &clean(X500)?)?;
    step(&mut high, 900)?;
    near(
        readings(&high)?.pressure_pa.ok_or("a barometer")?,
        still_pa(1500.0 + height_m)?,
        1e-6,
    );
    Ok(())
}

/// How far the barometer's reading is off the pressure of the air at rest, Pa.
fn off_pa(flight: &AnySession) -> Result<f64, Failure> {
    let read = readings(flight)?.pressure_pa.ok_or("a barometer")?;
    Ok(read - still_pa(-place(flight)?.0.z)?)
}

/// The X500 with clean sensors, but a barometer that feels the wind of flight and the downwash.
fn exposed(airflow_error: f64, downwash_error: f64) -> Result<Airframe, Failure> {
    let mut airframe = clean(X500)?;
    let sensors = airframe.sensors.as_mut().ok_or("sensors")?;
    sensors.barometer = Some(BarometerData {
        gauge: CLEAN,
        airflow_error,
        downwash_error,
    });
    Ok(airframe)
}

#[test]
fn a_barometer_feels_the_downwash() -> Result<(), Failure> {
    let airframe = exposed(0.0, -1.0)?;
    // With the blades that the speed in hover is calibrated with.
    let text = HOVER.replacen("rotor_model = \"coefficients\"\n", "", 1);
    let mut flight = session(&text, &airframe)?;
    step(&mut flight, 100)?;
    // The weight over four times the four disks.
    let propeller = airframe.propellers.get("t1045").ok_or("a propeller")?;
    let disks_m2 = PI * propeller.diameter_m * propeller.diameter_m;
    let induced_pa = airframe.mass.mass_kg() * G0_M_S2 / (4.0 * disks_m2);
    near(off_pa(&flight)? / -induced_pa, 1.0, 0.01);
    Ok(())
}

#[test]
fn a_barometer_feels_the_wind_of_flight() -> Result<(), Failure> {
    let mut flight = session(HOVER, &exposed(-0.5, 0.0)?)?;
    step(&mut flight, 1001)?;
    let speed_m_s = place(&flight)?.1.norm();
    assert!(speed_m_s > 2.1, "{speed_m_s}");
    near(
        off_pa(&flight)?,
        -0.25 * 1.225 * speed_m_s * speed_m_s,
        1e-3,
    );
    Ok(())
}

#[test]
fn a_barometer_feels_the_wind_on_a_hovering_vehicle() -> Result<(), Failure> {
    let wind = "[wind]\nspeed_m_s = 6.0\nfrom_deg = 90.0\n";
    let mut flight = session(&format!("{HOVER}{wind}"), &exposed(-0.5, 0.0)?)?;
    // Pushed east, into the wind.
    step(&mut flight, 1001)?;
    let telemetry = flight.telemetry();
    let airspeed_m_s = pick(TELEMETRY_FIELDS.into_iter(), &telemetry, "airspeed")?;
    assert!(airspeed_m_s > 6.5, "{airspeed_m_s}");
    let expected_pa = -0.25 * 1.225 * airspeed_m_s * airspeed_m_s;
    near(off_pa(&flight)? / expected_pa, 1.0, 0.01);
    Ok(())
}

#[test]
fn a_pitot_tube_reads_the_airspeed_in_wind() -> Result<(), Failure> {
    let text = CROSSWIND.replacen("airframe =", "sensors = true\nairframe =", 1);
    let mut flight = session(&text, &clean(X8)?)?;
    let mut most: f64 = 0.0;
    for _ in 0..20 {
        step(&mut flight, 500)?;
        let read = readings(&flight)?.airspeed.ok_or("a pitot tube")?;
        let telemetry = flight.telemetry();
        let airspeed_m_s = pick(TELEMETRY_FIELDS.into_iter(), &telemetry, "airspeed")?;
        // A few degrees of angle of attack and slip take a little off.
        assert!(read.indicated_m_s <= airspeed_m_s + 0.05);
        near(read.indicated_m_s / airspeed_m_s, 1.0, 0.02);
        let ground_m_s = place(&flight)?.1.norm();
        most = most.max((ground_m_s - airspeed_m_s).abs());
    }
    // The wind sets it apart from the speed over the ground.
    assert!(most > 1.0, "{most}");
    Ok(())
}

#[test]
fn sensors_change_no_flight_and_follow_the_seed() -> Result<(), Failure> {
    let airframe = load_airframe("x500.toml", X500)?.airframe;
    let mut plain = session(&HOVER.replacen("sensors = true\n", "", 1), &airframe)?;
    let mut one = session(HOVER, &airframe)?;
    let mut same = session(HOVER, &airframe)?;
    let other = HOVER.replacen("airframe =", "seed = 15\nairframe =", 1);
    let mut reseeded = session(&other, &airframe)?;
    for flight in [&mut plain, &mut one, &mut same, &mut reseeded] {
        step(flight, 2000)?;
    }
    let bits = |own: &AnySession| own.snapshot().map(f64::to_bits);
    assert_eq!(bits(&plain), bits(&one));
    assert_eq!(bits(&one), bits(&reseeded));
    assert_eq!(one.state_hash(), same.state_hash());
    assert_eq!(readings(&one)?, readings(&same)?);
    let (first, second) = (readings(&one)?, readings(&reseeded)?);
    assert_ne!(first.gnss, second.gnss);
    assert_ne!(first.pressure_pa, second.pressure_pa);
    // The X500 has no pitot tube.
    assert!(first.airspeed.is_none());
    Ok(())
}

#[test]
fn the_x500s_receiver_and_barometer_load_in_si() -> Result<(), Failure> {
    let sensors = load_airframe("x500.toml", X500)?.airframe.sensors;
    let sensors = sensors.ok_or("sensors")?;
    let gnss = sensors.gnss.ok_or("a receiver")?;
    assert_eq!(gnss.rate_hz, 10);
    near(gnss.latency_s, 0.1, 1e-12);
    // Half of a round normal distribution is within √(2 ln 2) standard deviations.
    near(
        gnss.horizontal_m * libm::sqrt(2.0 * libm::log(2.0)),
        1.5,
        0.01,
    );
    near(gnss.dropout_share, 0.0, 0.0);
    // One fix long.
    near(gnss.dropout_s, 0.1, 0.0);
    let barometer = sensors.barometer.ok_or("a barometer")?;
    assert_eq!(barometer.gauge.rate_hz, 50);
    near(barometer.gauge.noise, 1.2, 1e-12);
    near(barometer.gauge.turn_on_bias, 67.0, 1e-9);
    near(barometer.gauge.resolution, 1.0, 1e-12);
    near(barometer.airflow_error, -0.1, 0.0);
    near(barometer.downwash_error, -0.2, 0.0);
    Ok(())
}

/// An airspeed sensor, a rangefinder and a receiver that drops out, for the end of a `[sensors]` table.
const MORE: &str = "\
    dropout_share = { value = 0.05, unit = \"1\", source = \"estimates\" }\n\
    dropout_length = { value = 2, unit = \"s\", source = \"estimates\" }\n\n\
    [sensors.airspeed]\n\
    rate = { value = 100, unit = \"Hz\", source = \"estimates\" }\n\
    noise = { value = 1, unit = \"Pa\", source = \"estimates\" }\n\
    drift = { value = 0.1, unit = \"Pa\", source = \"estimates\" }\n\
    turn_on_bias = { value = 3, unit = \"Pa\", source = \"estimates\" }\n\
    scale_error = { value = 0.02, unit = \"1\", source = \"estimates\" }\n\
    resolution = { value = 0.1, unit = \"Pa\", source = \"estimates\" }\n\
    range = { value = 1000, unit = \"N/m^2\", source = \"estimates\" }\n\
    position_error = { value = 0.05, unit = \"1\", source = \"estimates\" }\n\n\
    [sensors.rangefinder]\n\
    rate = { value = 20, unit = \"Hz\", source = \"estimates\" }\n\
    noise = { value = 3, unit = \"cm\", source = \"estimates\" }\n\
    drift = { value = 1, unit = \"mm\", source = \"estimates\" }\n\
    turn_on_bias = { value = 2, unit = \"cm\", source = \"estimates\" }\n\
    scale_error = { value = 0.01, unit = \"1\", source = \"estimates\" }\n\
    resolution = { value = 5, unit = \"mm\", source = \"estimates\" }\n\
    shortest_range = { value = 0.2, unit = \"m\", source = \"estimates\" }\n\
    longest_range = { value = 14, unit = \"m\", source = \"estimates\" }\n\
    position_x = { value = 60, unit = \"mm\", source = \"estimates\" }\n\
    position_z = { value = 15, unit = \"mm\", source = \"estimates\" }\n\n\
    # The autopilot's MS5611.\n";

/// The X500's file with [`MORE`].
fn equipped() -> String {
    X500.replacen("\n# The autopilot's MS5611.\n", MORE, 1)
}

/// The field and the reason of the error that loading `text` gives.
fn refusal(text: &str) -> Result<(String, String), Failure> {
    match load_airframe("x500.toml", text) {
        Err(EngineError::Config { path, reason, .. }) => Ok((path.to_string(), reason)),
        Err(other) => Err(other.to_string().into()),
        Ok(_) => Err("it loads".into()),
    }
}

#[test]
fn an_airspeed_sensor_and_dropouts_load_in_si() -> Result<(), Failure> {
    let sensors = load_airframe("x500.toml", &equipped())?.airframe.sensors;
    let sensors = sensors.ok_or("sensors")?;
    let gnss = sensors.gnss.ok_or("a receiver")?;
    near(gnss.dropout_share, 0.05, 1e-15);
    near(gnss.dropout_s, 2.0, 0.0);
    let airspeed = sensors.airspeed.ok_or("an airspeed sensor")?;
    let expected = AirspeedData {
        gauge: GaugeData {
            rate_hz: 100,
            noise: 1.0,
            drift: 0.1,
            turn_on_bias: 3.0,
            scale_error: 0.02,
            resolution: 0.1,
        },
        position_error: 0.05,
        range_pa: 1000.0,
    };
    assert_eq!(airspeed, expected);
    Ok(())
}

#[test]
fn a_compass_and_a_rangefinder_load_in_si() -> Result<(), Failure> {
    let sensors = load_airframe("x500.toml", &equipped())?.airframe.sensors;
    let sensors = sensors.ok_or("sensors")?;
    let compass = sensors.magnetometer.ok_or("a compass")?;
    assert_eq!(compass.rate_hz, 100);
    near(compass.noise_t, 2e-7, 1e-20);
    near(compass.drift_t, 5e-9, 1e-20);
    near(compass.hard_iron_t, 3e-6, 1e-18);
    near(compass.soft_iron, 0.02, 0.0);
    near(compass.range_t, 1.6e-3, 1e-15);
    near(compass.resolution_t, 3e-7, 1e-18);
    let wire = compass.current_effect_t_a - Vec3::new(0.0, 0.0, 1e-7);
    near(wire.norm(), 0.0, 1e-18);
    let finder = sensors.rangefinder.ok_or("a rangefinder")?;
    assert_eq!(finder.gauge.rate_hz, 20);
    near(finder.gauge.noise, 0.03, 1e-15);
    near(finder.gauge.drift, 0.001, 1e-15);
    near(finder.gauge.turn_on_bias, 0.02, 1e-15);
    near(finder.gauge.scale_error, 0.01, 0.0);
    near(finder.gauge.resolution, 0.005, 1e-15);
    near(finder.least_m, 0.2, 0.0);
    near(finder.most_m, 14.0, 0.0);
    let place = finder.offset_m - Vec3::new(0.06, 0.0, 0.015);
    near(place.norm(), 0.0, 1e-15);
    Ok(())
}

#[test]
fn bad_sensors_are_refused_by_name() -> Result<(), Failure> {
    let text = equipped();
    let cases = [
        ("gnss.rate", "10", "7"),
        ("gnss.rate", "10", "2.5"),
        ("gnss.rate", "10", "0"),
        ("gnss.latency", "100", "2100"),
        ("gnss.vertical_error", "2.5", "-1"),
        ("gnss.correlation_time", "200", "0"),
        ("gnss.dropout_share", "0.05", "0.6"),
        ("gnss.dropout_length", "2", "0.01"),
        ("barometer.noise", "0.012", "-1"),
        ("barometer.airflow_error", "-0.1", "3"),
        ("airspeed.range", "1000", "0"),
        ("airspeed.position_error", "0.05", "3"),
        ("magnetometer.soft_iron", "0.02", "0.2"),
        ("magnetometer.hard_iron", "3", "-3"),
        ("rangefinder.shortest_range", "0.2", "-1"),
        ("rangefinder.longest_range", "14", "0.1"),
    ];
    for (at, given, wrong) in cases {
        let (_, field) = at.split_once('.').ok_or("a field")?;
        let line = format!("{field} = {{ value = {given},");
        assert!(text.contains(&line), "{line}");
        let edited = text.replacen(&line, &format!("{field} = {{ value = {wrong},"), 1);
        let (path, reason) = refusal(&edited)?;
        assert_eq!(path, format!("sensors.{at}.value"), "{reason}");
    }
    let (path, reason) = refusal(&text.replacen("unit = \"N/m^2\"", "unit = \"V\"", 1))?;
    assert_eq!(path, "sensors.airspeed.range.unit");
    assert!(reason.contains("a pressure"), "{reason}");
    Ok(())
}

#[test]
fn a_home_off_the_map_is_refused_by_name() -> Result<(), Failure> {
    let cases = [
        (
            "latitude_deg = 90.0\nlongitude_deg = 0.0",
            "home.latitude_deg",
        ),
        (
            "latitude_deg = 0.0\nlongitude_deg = 200.0",
            "home.longitude_deg",
        ),
        (
            "latitude_deg = 0.0\nlongitude_deg = 0.0\naltitude_m = 2e4",
            "home.altitude_m",
        ),
        (
            "latitude_deg = 0.0\nlongitude_deg = 0.0\nyear = 2031.0",
            "home.year",
        ),
    ];
    // The table is checked whether or not the sensors run.
    for text in [HOVER.to_owned(), HOVER.replacen("sensors = true\n", "", 1)] {
        for (home, at) in cases {
            match Flyable::load("flight.toml", &format!("{text}[home]\n{home}\n")) {
                Err(EngineError::Config { path, .. }) => assert_eq!(path.to_string(), at),
                other => return Err(format!("{other:?}").into()),
            }
        }
    }
    Ok(())
}

#[test]
fn a_flight_counts_what_each_sensor_reads() -> Result<(), Failure> {
    let counts = |own: Samples| {
        [
            own.barometer,
            own.airspeed,
            own.magnetometer,
            own.rangefinder,
        ]
    };
    let all = load_airframe("x500.toml", &equipped())?.airframe;
    let mut flight = session(HOVER, &all)?;
    step(&mut flight, 9)?;
    assert_eq!(counts(readings(&flight)?.samples), [0; 4]);
    step(&mut flight, 991)?;
    assert_eq!(counts(readings(&flight)?.samples), [50, 100, 100, 20]);
    let own = load_airframe("x500.toml", X500)?.airframe;
    let mut plain = session(HOVER, &own)?;
    step(&mut plain, 1000)?;
    assert_eq!(counts(readings(&plain)?.samples), [50, 0, 100, 0]);
    Ok(())
}
