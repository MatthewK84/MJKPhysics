//! Sensors that fail in flight ([#76](https://github.com/MatthewK84/MJKPhysics/issues/76)), against
//! the same flight with good ones, and a propeller that falls off.

use mjk_math::{Body, Vec3};
use mjk_sensors::air::AirspeedData;
use mjk_sensors::gauge::GaugeData;
use mjk_sensors::gnss::{GnssReading, Home};
use mjk_sensors::rangefinder::RangefinderData;
use mjk_sim::config::{
    Action, Airframe, Failing, Fault, SENSORS, Sensor, SensorFault, load_airframe, load_scenario,
};
use mjk_sim::flight::sensing::Readings;
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::run_log::{ScenarioSource, record_scenario};
use mjk_sim::scenario::FlyError;

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const LOST: &str = include_str!("../../../scenarios/x500-lost-propeller.toml");

/// The X500 in hover 3 m above the ground.
const HOVER: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"hover\"\n\
    airframe = \"x500.toml\"\n\
    rotor_model = \"coefficients\"\n\
    duration_s = 3.0\n\
    start_m = [0.0, 0.0, -3.0]\n\
    cruise_m_s = 2.0\n\
    sensors = true\n\
    mission = []\n\
    [ground]\n\
    friction = 0.6\n";

/// The sensors whose readings are counted.
const COUNTED: [Sensor; 6] = [
    Sensor::Accelerometer,
    Sensor::Gyro,
    Sensor::Barometer,
    Sensor::Airspeed,
    Sensor::Magnetometer,
    Sensor::Rangefinder,
];

type Failure = Box<dyn std::error::Error>;

/// The X500 with an airspeed sensor and a rangefinder besides its own sensors.
fn laden() -> Result<Airframe, Failure> {
    let mut airframe = load_airframe("x500.toml", X500)?.airframe;
    let sensors = airframe.sensors.as_mut().ok_or("the X500 has sensors")?;
    let gauge = GaugeData {
        rate_hz: 40,
        noise: 0.02,
        drift: 0.0,
        turn_on_bias: 0.0,
        scale_error: 0.0,
        resolution: 0.0,
    };
    sensors.airspeed = Some(AirspeedData {
        gauge,
        position_error: 0.0,
        range_pa: 5000.0,
    });
    sensors.rangefinder = Some(RangefinderData {
        gauge,
        least_m: 0.1,
        most_m: 12.0,
        offset_m: Vec3::zero(),
    });
    Ok(airframe)
}

/// The hover with the sensor fault of `fields`, or without one, after `ticks`.
fn hover(fields: &str, ticks: u32) -> Result<AnySession, Failure> {
    let flyable = Flyable::load("flight.toml", &text(fields))?;
    let started = AnySession::new(&flyable, &laden()?);
    let mut session = started.map_err(|error| error.to_string())?;
    step(&mut session, ticks)?;
    Ok(session)
}

fn text(fields: &str) -> String {
    if fields.is_empty() {
        return HOVER.to_owned();
    }
    format!("{HOVER}[[events]]\nsensor_fault = {{ {fields} }}\n")
}

/// The readings after `ticks` more.
fn step(session: &mut AnySession, ticks: u32) -> Result<Readings, Failure> {
    let flown = session.step(ticks).map_err(|error| error.to_string())?;
    assert_eq!(flown, ticks);
    Ok(*session.readings().ok_or("the sensors run")?)
}

/// The name of `sensor` in a scenario.
fn name(sensor: Sensor) -> &'static str {
    match sensor {
        Sensor::Accelerometer => "accelerometer",
        Sensor::Gyro => "gyro",
        Sensor::Gnss => "gnss",
        Sensor::Barometer => "barometer",
        Sensor::Airspeed => "airspeed",
        Sensor::Magnetometer => "magnetometer",
        Sensor::Rangefinder => "rangefinder",
    }
}

/// How many readings a counted sensor has given out, and the last of them.
fn look(all: &Readings, sensor: Sensor) -> Result<(u64, [f64; 3]), Failure> {
    let one = |read: Option<f64>| read.map(|own| [own, 0.0, 0.0]);
    let (count, read) = match sensor {
        Sensor::Accelerometer => {
            let own = all.imu.accelerometer.value.to_array();
            (all.samples.accelerometer, Some(own))
        }
        Sensor::Gyro => (all.samples.gyro, Some(all.imu.gyro.value.to_array())),
        Sensor::Gnss => return Err("a receiver counts its fixes".into()),
        Sensor::Barometer => (all.samples.barometer, one(all.pressure_pa)),
        Sensor::Airspeed => {
            let own = all.airspeed.map(|read| read.differential_pa);
            (all.samples.airspeed, one(own))
        }
        Sensor::Magnetometer => (all.samples.magnetometer, all.magnetic_t.map(Vec3::to_array)),
        Sensor::Rangefinder => (all.samples.rangefinder, one(all.range_m)),
    };
    // Before its first reading a sensor has nothing to say.
    Ok((count, read.unwrap_or([-1.0; 3])))
}

fn bits((count, read): (u64, [f64; 3])) -> (u64, [u64; 3]) {
    (count, read.map(f64::to_bits))
}

/// The readings of a flight without a fault, after each tick.
fn whole() -> Result<Vec<Readings>, Failure> {
    let mut session = hover("", 0)?;
    (0..1500).map(|_| step(&mut session, 1)).collect()
}

/// The readings of the flight with the fault of `fields`, after each tick.
fn failing(fields: &str) -> Result<Vec<Readings>, Failure> {
    let mut session = hover(fields, 0)?;
    (0..1500).map(|_| step(&mut session, 1)).collect()
}

/// Eq. (FLT-5): nothing new comes out in 250 steps, and nothing is off before or after.
#[test]
fn a_sensor_that_drops_out_gives_nothing_new() -> Result<(), Failure> {
    let good = whole()?;
    for sensor in COUNTED {
        let own = name(sensor);
        let bad = failing(&format!(
            "time_s = 1.0, sensor = \"{own}\", mode = \"dropout\", duration_s = 0.25"
        ))?;
        let of = |all: &[Readings], tick: usize| look(&all[tick - 1], sensor).map(bits);
        let last = of(&good, 1000)?;
        let (end, _) = of(&good, 1250)?;
        assert!(end >= last.0 + 10, "{own}");
        for tick in 1..=1500 {
            let (count, read) = of(&good, tick)?;
            let expected = match tick {
                ..=1000 => (count, read),
                1001..=1250 => last,
                // Until its next reading a sensor holds the last that it gave out.
                _ if count == end => last,
                _ => (count - (end - last.0), read),
            };
            assert_eq!(of(&bad, tick)?, expected, "{own} at {tick}");
        }
    }
    Ok(())
}

#[test]
fn a_sensor_that_is_stuck_repeats_its_last_reading() -> Result<(), Failure> {
    let good = whole()?;
    for sensor in COUNTED {
        let own = name(sensor);
        let bad = failing(&format!(
            "time_s = 1.0, sensor = \"{own}\", mode = \"stuck\", duration_s = 0.25"
        ))?;
        let of = |all: &[Readings], tick: usize| look(&all[tick - 1], sensor).map(bits);
        let (_, held) = of(&good, 1000)?;
        let (end, _) = of(&good, 1250)?;
        for tick in 1..=1500 {
            let (count, read) = of(&good, tick)?;
            let is_held = tick > 1000 && count <= end;
            let expected = (count, if is_held { held } else { read });
            assert_eq!(of(&bad, tick)?, expected, "{own} at {tick}");
        }
    }
    Ok(())
}

/// A sensor that is stuck from the start says the same forever, but it says something.
#[test]
fn a_sensor_stuck_from_the_start_repeats_its_first_reading() -> Result<(), Failure> {
    let good = whole()?;
    let bad = failing("time_s = 0.0, sensor = \"barometer\", mode = \"stuck\"")?;
    let first = look(&good[19], Sensor::Barometer)?;
    assert_eq!(first.0, 1);
    for (now, whole) in bad.iter().zip(&good).skip(19) {
        let (count, _) = look(whole, Sensor::Barometer)?;
        let expected = bits((count, first.1));
        assert_eq!(bits(look(now, Sensor::Barometer)?), expected);
    }
    Ok(())
}

/// One that has had no fix yet has none to repeat: it says where it is once, and stays there.
#[test]
fn a_receiver_stuck_from_the_start_repeats_its_first_fix() -> Result<(), Failure> {
    let good = whole()?;
    let bad = failing("time_s = 0.0, sensor = \"gnss\", mode = \"stuck\"")?;
    let fixes = |all: &[Readings], count: u64| {
        let mut found = all.iter().filter_map(|own| own.gnss);
        found.find(|own| own.fixes == count).ok_or("no fix")
    };
    let first = fixes(&good, 1)?;
    assert_eq!(fixes(&bad, 1)?, first);
    let second = fixes(&bad, 2)?;
    assert_eq!(second.fix.place, first.fix.place);
    assert_ne!(fixes(&good, 2)?.fix.place, first.fix.place);
    Ok(())
}

/// Before its first fix it has no place to be off from.
#[test]
fn a_biased_receiver_says_nothing_before_its_first_fix() -> Result<(), Failure> {
    let good = whole()?;
    let bad =
        failing("time_s = 0.0, sensor = \"gnss\", mode = \"bias\", bias = [100.0, -50.0, 5.0]")?;
    let early = |own: &&Readings| own.gnss.is_some_and(|read| read.fixes == 0);
    assert!(good.iter().filter(early).count() > 0);
    for (now, whole) in bad.iter().zip(&good) {
        let (now, whole) = (now.gnss.ok_or("no fix")?, whole.gnss.ok_or("no fix")?);
        assert_eq!(now.fix == whole.fix, whole.fixes == 0);
    }
    Ok(())
}

/// Eq. (FLT-6).
#[test]
fn a_biased_sensor_is_off_by_as_much_as_it_says() -> Result<(), Failure> {
    let good = whole()?;
    for sensor in COUNTED {
        let own = name(sensor);
        let triads = [Sensor::Accelerometer, Sensor::Gyro, Sensor::Magnetometer];
        let has_three = triads.contains(&sensor);
        let by = if has_three {
            [0.5, -0.25, 2.0]
        } else {
            [0.5, 0.0, 0.0]
        };
        let list = if has_three { "0.5, -0.25, 2.0" } else { "0.5" };
        let bad = failing(&format!(
            "time_s = 1.0, sensor = \"{own}\", mode = \"bias\", bias = [{list}], duration_s = 0.25"
        ))?;
        let (begin, _) = look(&good[999], sensor)?;
        let (end, _) = look(&good[1249], sensor)?;
        for (now, whole) in bad.iter().zip(&good) {
            let ((count, read), (expected, right)) = (look(now, sensor)?, look(whole, sensor)?);
            assert_eq!(count, expected);
            let share = f64::from(u8::from(count > begin && count <= end));
            let expected_read = Vec3::<Body>::from_array(right) + Vec3::from_array(by) * share;
            let off = (Vec3::from_array(read) - expected_read).norm();
            assert!(off <= 1e-10, "{own} at {count}: {off:e}");
        }
    }
    Ok(())
}

#[test]
fn a_biased_airspeed_sensor_indicates_the_airspeed_of_its_pressure() -> Result<(), Failure> {
    let fault = "time_s = 0.5, sensor = \"airspeed\", mode = \"bias\", bias = [61.25]";
    let read = step(&mut hover(fault, 1000)?, 1)?.airspeed.ok_or("one")?;
    // 61.25 Pa stops 10 m/s at sea level.
    assert!((read.indicated_m_s - 10.0).abs() < 0.02, "{read:?}");
    Ok(())
}

fn navigated(session: &mut AnySession, ticks: u32) -> Result<GnssReading, Failure> {
    let all = step(session, ticks)?;
    all.gnss.ok_or_else(|| "a receiver".into())
}

/// The X500's receiver takes ten fixes a second, and gives each out 100 ms later.
#[test]
fn a_receiver_that_is_denied_has_no_fix_for_that_time() -> Result<(), Failure> {
    let fault = "time_s = 0.95, sensor = \"gnss\", mode = \"dropout\", duration_s = 0.3";
    let (mut good, mut bad) = (hover("", 0)?, hover(fault, 0)?);
    let (mut fixes, mut since) = (0, 0);
    for tick in 1..=1500_u32 {
        let (right, found) = (navigated(&mut good, 1)?, navigated(&mut bad, 1)?);
        // The fixes for 1.0, 1.1 and 1.2 s are missing. They would come out 0.1 s later.
        let is_lost = (1100..1400).contains(&tick);
        assert_eq!(found.lost, is_lost, "{tick}");
        if right.fixes > since && !is_lost {
            fixes += 1;
            assert_eq!(found.fix, right.fix, "{tick}");
        }
        since = right.fixes;
        assert_eq!(found.fixes, fixes, "{tick}");
    }
    assert_eq!((since, fixes), (14, 11));
    Ok(())
}

#[test]
fn a_receiver_can_be_stuck_or_off() -> Result<(), Failure> {
    let stuck = "time_s = 0.95, sensor = \"gnss\", mode = \"stuck\"";
    let biased = "time_s = 0.95, sensor = \"gnss\", mode = \"bias\", bias = [100.0, -50.0, 5.0]";
    let sessions = [hover("", 950)?, hover(stuck, 950)?, hover(biased, 950)?];
    let mut before = sessions;
    let held = navigated(&mut before[0], 0)?;
    // Until the next fix, nothing has changed.
    for own in &mut before {
        assert_eq!(navigated(own, 49)?, held);
    }
    let mut read = before
        .iter_mut()
        .map(|own| navigated(own, 1))
        .collect::<Result<Vec<_>, _>>()?;
    let (off, same) = (read.pop().ok_or("three")?, read.pop().ok_or("three")?);
    let good = read.pop().ok_or("three")?;
    assert_eq!((off.fixes, same.fixes), (good.fixes, good.fixes));
    assert!(good.fix.time_s > held.fix.time_s && good.fix.position_m != held.fix.position_m);
    // A stuck receiver has the right time and an old place.
    assert_eq!(same.fix.time_s.to_bits(), good.fix.time_s.to_bits());
    assert_eq!(same.fix.place, held.fix.place);
    assert_eq!(same.fix.position_m, held.fix.position_m);
    assert_eq!(same.fix.velocity_m_s, held.fix.velocity_m_s);
    let moved = good.fix.position_m + Vec3::new(100.0, -50.0, 5.0);
    assert_eq!(off.fix.position_m, moved);
    let scenario = load_scenario("flight.toml", HOVER)?;
    let home: Home = scenario.sensors.ok_or("a home")?;
    assert_eq!(off.fix.place, home.geodetic(moved));
    assert_eq!(off.fix.velocity_m_s, good.fix.velocity_m_s);
    Ok(())
}

/// The controllers fly by the true state.
#[test]
fn a_sensor_that_fails_does_not_change_the_flight() -> Result<(), Failure> {
    let good = hover("", 1000)?.snapshot().map(f64::to_bits);
    for sensor in COUNTED.into_iter().chain([Sensor::Gnss]) {
        let own = name(sensor);
        let fault = format!("time_s = 0.1, sensor = \"{own}\", mode = \"stuck\"");
        assert_eq!(hover(&fault, 1000)?.snapshot().map(f64::to_bits), good);
    }
    Ok(())
}

#[test]
fn a_later_fault_replaces_the_one_before() -> Result<(), Failure> {
    let event = |time_s: f64, rest: &str| {
        format!("[[events]]\nsensor_fault = {{ time_s = {time_s}, sensor = \"gyro\", {rest} }}\n")
    };
    let both = format!(
        "{HOVER}{}{}",
        event(0.1, "mode = \"dropout\""),
        event(
            0.2,
            "mode = \"bias\", bias = [1.0, 0.0, 0.0], duration_s = 0.1"
        )
    );
    let flyable = Flyable::load("flight.toml", &both)?;
    let started = AnySession::new(&flyable, &laden()?);
    let mut session = started.map_err(|error| error.to_string())?;
    let mut good = hover("", 0)?;
    for (ticks, count, off) in [
        (200, 100, None),
        (50, 150, Some(1.0)),
        (100, 250, Some(0.0)),
    ] {
        let (found, right) = (step(&mut session, ticks)?, step(&mut good, ticks)?);
        assert_eq!(found.samples.gyro, count);
        let by = found.imu.gyro.value.x - right.imu.gyro.value.x;
        assert!(off.is_none_or(|own: f64| (by - own).abs() < 1e-12), "{by}");
    }
    Ok(())
}

/// Check that a fault of `fields` reads as `how` a sensor fails, and that people are told of it as `told`.
fn reads_as(
    (fields, sensor, how, ticks): (&str, Sensor, Failing, Option<u64>),
    told: &str,
) -> Result<(), Failure> {
    let scenario = load_scenario("flight.toml", &text(fields))?;
    let found = scenario.events.first().ok_or("an event")?;
    let expected = SensorFault { sensor, how, ticks };
    assert_eq!(found.action, Action::Fail(Fault::Sensor(expected)));
    assert_eq!(found.action.to_string(), told);
    Ok(())
}

#[test]
fn events_read_as_the_sensor_faults_they_describe() -> Result<(), Failure> {
    let out = "time_s = 1.0, sensor = \"gnss\", mode = \"dropout\", duration_s = 1.5";
    reads_as(
        (out, Sensor::Gnss, Failing::Dropout, Some(1500)),
        "the satellite navigation receiver drops out for 1500 ms",
    )?;
    let off = "time_s = 1.0, sensor = \"barometer\", mode = \"bias\", bias = [-120.0]";
    reads_as(
        (
            off,
            Sensor::Barometer,
            Failing::Bias([-120.0, 0.0, 0.0]),
            None,
        ),
        "the barometer is off by -120 Pa",
    )?;
    let tilted = "time_s = 1.0, sensor = \"gyro\", mode = \"bias\", bias = [0.1, 0, 0.2]";
    reads_as(
        (tilted, Sensor::Gyro, Failing::Bias([0.1, 0.0, 0.2]), None),
        "the gyro is off by 0.1, 0 and 0.2 rad/s",
    )?;
    let stuck = [
        (Sensor::Accelerometer, "the accelerometer is stuck"),
        (Sensor::Airspeed, "the airspeed sensor is stuck"),
        (Sensor::Magnetometer, "the magnetometer is stuck"),
        (Sensor::Rangefinder, "the rangefinder is stuck"),
    ];
    for (sensor, told) in stuck {
        let own = name(sensor);
        let fields = format!("time_s = 1.0, sensor = \"{own}\", mode = \"stuck\"");
        reads_as((&fields, sensor, Failing::Stuck, None), told)?;
    }
    Ok(())
}

#[test]
fn unusable_sensor_faults_are_refused_at_their_field() {
    let cases = [
        (
            "time_s = 9.0, sensor = \"gyro\", mode = \"stuck\"",
            "events[0].sensor_fault.time_s",
        ),
        (
            "time_s = 1.0, sensor = \"gyro\", mode = \"stuck\", duration_s = 0.0",
            "events[0].sensor_fault.duration_s: must be positive; found 0",
        ),
        (
            "time_s = 1.0, sensor = \"gyro\", mode = \"stuck\", bias = [1.0, 0.0, 0.0]",
            "events[0].sensor_fault.bias: is only for `mode = \"bias\"`",
        ),
        (
            "time_s = 1.0, sensor = \"gyro\", mode = \"bias\"",
            "bias: the gyro takes a list of 3 finite numbers, in rad/s",
        ),
        (
            "time_s = 1.0, sensor = \"accelerometer\", mode = \"bias\", bias = [1.0]",
            "bias: the accelerometer takes a list of 3 finite numbers, in m/s²",
        ),
        (
            "time_s = 1.0, sensor = \"rangefinder\", mode = \"bias\", bias = [inf]",
            "bias: the rangefinder takes a list of 1 finite numbers, in m",
        ),
        (
            "time_s = 1.0, sensor = \"magnetometer\", mode = \"bias\", bias = [1.0]",
            "bias: the magnetometer takes a list of 3 finite numbers, in T",
        ),
        (
            "time_s = 1.0, sensor = \"sonar\", mode = \"stuck\"",
            "sonar",
        ),
    ];
    for (fields, expected) in cases {
        let error = load_scenario("flight.toml", &text(fields)).expect_err(fields);
        let error = error.to_string();
        assert!(error.contains(expected), "{error} for {fields}");
    }
}

#[test]
fn a_sensor_the_aircraft_does_not_have_cannot_fail() -> Result<(), Failure> {
    let fault = "time_s = 1.0, sensor = \"airspeed\", mode = \"stuck\"";
    let flyable = Flyable::load("flight.toml", &text(fault))?;
    let bare = load_airframe("x500.toml", X500)?.airframe;
    let refused = |text: &str, airframe: &Airframe| -> Result<String, Failure> {
        match AnySession::new(&Flyable::load("flight.toml", text)?, airframe) {
            Err(FlyError::Fault(error)) => Ok(error.to_string()),
            _ => Err("it flies".into()),
        }
    };
    assert_eq!(
        refused(&text(fault), &bare)?,
        "there is no airspeed sensor to fail: the airframe needs one, and the scenario `sensors = true`"
    );
    assert!(AnySession::new(&flyable, &laden()?).is_ok());
    // Without its sensors running, an aircraft has none.
    let blind = text(&fault.replace("airspeed", "gyro")).replace("sensors = true\n", "");
    assert!(refused(&blind, &laden()?)?.contains("there is no gyro"));
    Ok(())
}

/// The scenario of [#76](https://github.com/MatthewK84/MJKPhysics/issues/76).
#[test]
fn a_lost_propeller_falls_off_and_takes_the_aircraft_down() -> Result<(), Failure> {
    let source = ScenarioSource {
        scenario_file: "x500-lost-propeller.toml".to_owned(),
        scenario_text: LOST.to_owned(),
        airframe_file: "holybro-x500-v2.toml".to_owned(),
        airframe_text: X500.to_owned(),
        design_text: None,
        terrain: None,
    };
    let record = record_scenario(&source, None).map_err(|error| error.to_string())?;
    let mut told = record.log.crashes.iter();
    let first = told.next().ok_or("a loss")?;
    assert_eq!(first.part, "propeller 1 front right");
    assert!((first.time_s - 2.001).abs() < 1e-9);
    assert!(first.energy_j.abs() <= 0.0, "nothing struck it");
    let hit = told.next().ok_or("an impact")?;
    // Falling 8 m freely takes 1.28 s.
    assert!((3.28..3.6).contains(&hit.time_s), "{hit:?}");
    Ok(())
}

/// Several sensors can be out at once, each in a place of its own.
#[test]
fn each_sensor_has_its_place() {
    let sensors = [
        Sensor::Accelerometer,
        Sensor::Gyro,
        Sensor::Gnss,
        Sensor::Barometer,
        Sensor::Airspeed,
        Sensor::Magnetometer,
        Sensor::Rangefinder,
    ];
    let places: Vec<usize> = sensors.iter().map(|own| own.place()).collect();
    assert_eq!(places, (0..SENSORS).collect::<Vec<usize>>());
}
