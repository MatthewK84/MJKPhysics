//! Sensors in flight ([#72](https://github.com/MatthewK84/MJKPhysics/issues/72)): what they read
//! in hover, standing and turning, against dead reckoning and against the propellers' imbalance;
//! that they never change a flight; and the `[sensors]` table.

use mjk_core::EngineError;
use mjk_dynamics::RigidBodyState;
use mjk_env::G0_M_S2;
use mjk_math::{Body, Quat, Rotation, UnitQuat, Vec3, World};
use mjk_sensors::inertial::{ImuReading, TriadData};
use mjk_sensors::noise::NoiseData;
use mjk_sim::config::{Airframe, load_airframe};
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::snapshot::{Snapshot, fields};

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const LANDING: &str = include_str!("../../../scenarios/x500-landing.toml");
const RECTANGLE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");

/// The X500 in hover for ten seconds, turning a corner on the way.
const HOVER: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"hover\"\n\
    airframe = \"x500.toml\"\n\
    rotor_model = \"coefficients\"\n\
    duration_s = 10.0\n\
    start_m = [0.0, 0.0, -5.0]\n\
    cruise_m_s = 2.0\n\
    mission = []\n";

/// A push and a knock in that hover.
const NUDGES: &str = "[[events]]\n\
    push = { time_s = 1.0, velocity_m_s = [0.0, 1.0, 0.0] }\n\
    [[events]]\n\
    knock = { time_s = 2.0, axis = [1.0, 0.0, 0.0], angle_deg = 20.0 }\n";

const TICK_S: f64 = 0.001;

type Failure = Box<dyn std::error::Error>;

/// The X500, whose sensors come with every error of the file.
fn x500() -> Result<Airframe, Failure> {
    Ok(load_airframe("x500.toml", X500)?.airframe)
}

/// A sensor without errors that passes every sample as it is.
const CLEAN: TriadData = TriadData {
    noise: NoiseData {
        random_walk: 0.0,
        bias_instability: 0.0,
        rate_random_walk: 0.0,
    },
    turn_on_bias: 0.0,
    scale_error: 0.0,
    misalignment_rad: 0.0,
    range: 1e6,
    resolution: 0.0,
    bandwidth_hz: 499.999_9,
};

/// `airframe` with clean sensors at its center of mass and balanced propellers.
fn clean(mut airframe: Airframe) -> Result<Airframe, Failure> {
    let mut sensors = x500()?.sensors.ok_or("the X500 has sensors")?;
    sensors.imu.accelerometer = CLEAN;
    sensors.imu.gyro = CLEAN;
    sensors.imu.offset_m = airframe.mass.cg_m();
    airframe.sensors = Some(sensors);
    for propeller in airframe.propellers.values_mut() {
        propeller.imbalance_kg_m = None;
    }
    Ok(airframe)
}

/// The flight that `text` describes, with its sensors running.
fn sensed(text: &str, airframe: &Airframe) -> Result<AnySession, Failure> {
    let text = text.replacen("airframe =", "sensors = true\nairframe =", 1);
    session(&text, airframe)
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

fn reading(session: &AnySession) -> Result<ImuReading, Failure> {
    Ok(session.readings().ok_or("the sensors run")?.imu)
}

/// The value of the field called `name`.
fn field(row: &Snapshot, name: &str) -> Result<f64, Failure> {
    fields()
        .zip(row)
        .find(|(channel, _)| channel.name == name)
        .map(|(_, value)| *value)
        .ok_or_else(|| name.into())
}

/// The body's state in a snapshot, without its angular rate.
fn body(row: &Snapshot) -> Result<RigidBodyState, Failure> {
    let of = |name: &str| field(row, name);
    let turned = UnitQuat::new(Quat::new(
        of("attitude_w")?,
        of("attitude_x")?,
        of("attitude_y")?,
        of("attitude_z")?,
    ));
    Ok(RigidBodyState {
        position_m: Vec3::new(of("north")?, of("east")?, of("down")?),
        velocity_m_s: Vec3::new(
            of("velocity_north")?,
            of("velocity_east")?,
            of("velocity_down")?,
        ),
        q_wb: Rotation::from_unit_quat(turned.ok_or("a unit quaternion")?),
        omega_rad_s: Vec3::zero(),
    })
}

fn near(found: Vec3<Body>, expected: Vec3<Body>, within: f64) {
    let off = (found - expected).norm();
    assert!(off <= within, "{found:?} is {off:e} from {expected:?}");
}

#[test]
fn hover_and_standing_read_one_g_up() -> Result<(), Failure> {
    let airframe = clean(x500()?)?;
    let up = Vec3::new(0.0, 0.0, -G0_M_S2);
    let mut hovering = sensed(HOVER, &airframe)?;
    step(&mut hovering, 100)?;
    let read = reading(&hovering)?;
    // The battery sags, so the thrust falls a little.
    near(read.accelerometer.value, up, 1e-3);
    near(read.gyro.value, Vec3::zero(), 1e-6);
    // The ground holds the vehicle up, and its motors have stopped.
    let mut standing = sensed(LANDING, &airframe)?;
    step(&mut standing, 15_000)?;
    assert!(field(&standing.snapshot(), "rotor_speed_0")? < 1.0);
    near(reading(&standing)?.accelerometer.value, up, 1e-3);
    Ok(())
}

/// Dead reckoning: the readings alone, added up from the state at `from` ticks, for `ticks`.
/// Returns how far the position, m, and the velocity, m/s, end up from the flight's.
fn dead_reckoning(session: &mut AnySession, from: u32, ticks: u32) -> Result<(f64, f64), Failure> {
    step(session, from)?;
    let start = body(&session.snapshot())?;
    let (mut place, mut velocity, mut attitude) =
        (start.position_m, start.velocity_m_s, start.q_wb);
    let mut rate = reading(session)?.gyro.value;
    let gravity: Vec3<World> = Vec3::new(0.0, 0.0, G0_M_S2);
    for _ in 0..ticks {
        step(session, 1)?;
        let read = reading(session)?;
        let turned = attitude.plus((rate + read.gyro.value) * (0.5 * TICK_S));
        let force = read.accelerometer.value;
        let felt = (attitude.rotate(force) + turned.rotate(force)) * 0.5;
        let next = velocity + (felt + gravity) * TICK_S;
        place += (velocity + next) * (0.5 * TICK_S);
        (velocity, attitude, rate) = (next, turned, read.gyro.value);
    }
    let end = body(&session.snapshot())?;
    Ok((
        (place - end.position_m).norm(),
        (velocity - end.velocity_m_s).norm(),
    ))
}

#[test]
fn the_readings_alone_give_the_flight() -> Result<(), Failure> {
    // Two seconds that begin with a tilt of 20 degrees, which the vehicle rights.
    let mut knocked = sensed(&format!("{HOVER}{NUDGES}"), &clean(x500()?)?)?;
    let (place_m, velocity_m_s) = dead_reckoning(&mut knocked, 2001, 2000)?;
    assert!(place_m < 2e-3, "{place_m} m");
    assert!(velocity_m_s < 2e-3, "{velocity_m_s} m/s");
    // The X8 turning a corner.
    let x8 = load_airframe("x8.toml", X8)?.airframe;
    let mut turning = sensed(RECTANGLE, &clean(x8)?)?;
    let (off_m, off_m_s) = dead_reckoning(&mut turning, 9000, 5000)?;
    assert!(off_m < 2e-2, "{off_m} m");
    assert!(off_m_s < 1e-2, "{off_m_s} m/s");
    Ok(())
}

#[test]
fn a_sensor_off_the_center_feels_the_body_turn() -> Result<(), Failure> {
    let centered = clean(x500()?)?;
    let arm_m = Vec3::new(0.2, -0.1, 0.05);
    let mut aside = centered.clone();
    if let Some(sensors) = &mut aside.sensors {
        sensors.imu.offset_m += arm_m;
    }
    // The vehicle rights itself from a tilt of 20 degrees.
    let text = format!("{HOVER}{NUDGES}");
    let (mut middle, mut edge) = (sensed(&text, &centered)?, sensed(&text, &aside)?);
    step(&mut middle, 2001)?;
    step(&mut edge, 2001)?;
    let mut before = reading(&middle)?.gyro.value;
    let mut largest: f64 = 0.0;
    for _ in 0..500 {
        step(&mut middle, 1)?;
        step(&mut edge, 1)?;
        let (here, there) = (reading(&middle)?, reading(&edge)?);
        let rate = here.gyro.value;
        let turning = ((rate - before) / TICK_S).cross(arm_m);
        let circling = rate.cross(rate.cross(arm_m));
        let felt = there.accelerometer.value - here.accelerometer.value;
        near(felt, turning + circling, 1e-6);
        largest = largest.max(turning.norm());
        before = rate;
    }
    assert!(largest > 1.0, "{largest}");
    Ok(())
}

/// What an axis across a turning force reads: its cosine and sine parts at `rate_rad_s`.
fn parts(samples: &[f64], rate_rad_s: f64) -> (f64, f64) {
    let mut sums = (0.0, 0.0);
    let mut time_s = 0.0;
    for sample in samples {
        sums.0 += sample * libm::cos(rate_rad_s * time_s);
        sums.1 += sample * libm::sin(rate_rad_s * time_s);
        time_s += TICK_S;
    }
    let half = 0.5 * time_s / TICK_S;
    (sums.0 / half, sums.1 / half)
}

/// One rotor of the X500 with a propeller that is out of balance by `imbalance_kg_m`, and a clean
/// sensor.
fn worn(index: usize, imbalance_kg_m: f64) -> Result<Airframe, Failure> {
    let mut airframe = clean(x500()?)?;
    let rotor = airframe.rotors.get_mut(index).ok_or("a rotor")?;
    let mut propeller = airframe
        .propellers
        .get(&rotor.propeller)
        .ok_or("a propeller")?
        .clone();
    propeller.imbalance_kg_m = Some(imbalance_kg_m);
    "worn".clone_into(&mut rotor.propeller);
    airframe.propellers.insert("worn".to_owned(), propeller);
    Ok(airframe)
}

/// Two seconds of readings in hover, from its first tenth of a second on, and the speed of the
/// first rotor there.
fn hovering(airframe: &Airframe) -> Result<(Vec<ImuReading>, f64), Failure> {
    let mut session = sensed(HOVER, airframe)?;
    step(&mut session, 100)?;
    let speed_rad_s = field(&session.snapshot(), "rotor_speed_0")?;
    let mut reads = Vec::new();
    for _ in 0..2000 {
        step(&mut session, 1)?;
        reads.push(reading(&session)?);
    }
    Ok((reads, speed_rad_s))
}

/// The [`parts`] of what `of` picks from each reading.
fn parts_of(reads: &[ImuReading], speed: f64, of: fn(&ImuReading) -> f64) -> (f64, f64) {
    parts(&reads.iter().map(of).collect::<Vec<_>>(), speed)
}

/// That `found` is within 1 % of `expected`.
fn matches(found: f64, expected: f64) {
    let share = found / expected;
    assert!((share - 1.0).abs() < 0.01, "{found} against {expected}");
}

#[test]
fn an_unbalanced_propeller_pulls_around_its_axis() -> Result<(), Failure> {
    let imbalance_kg_m = 2e-6;
    // Rotor 0 turns counterclockwise and rotor 2 clockwise, seen from above.
    for (index, sense) in [(0, -1.0), (2, 1.0)] {
        let airframe = worn(index, imbalance_kg_m)?;
        let (reads, speed) = hovering(&airframe)?;
        // A force of U times the square of the speed goes around the body's z axis.
        let forward = parts_of(&reads, speed, |read| read.accelerometer.value.x);
        let right = parts_of(&reads, speed, |read| read.accelerometer.value.y);
        let expected = imbalance_kg_m * speed * speed / airframe.mass.mass_kg();
        for (cos, sin) in [forward, right] {
            matches(libm::hypot(cos, sin), expected);
        }
        // Clockwise, seen from above, x comes a quarter turn before y.
        let ahead = (forward.0 * right.1 - forward.1 * right.0) / (expected * expected);
        assert!((ahead - sense).abs() < 0.02, "{ahead}");
    }
    Ok(())
}

#[test]
fn its_moment_turns_the_body_back_and_forth() -> Result<(), Failure> {
    let imbalance_kg_m = 2e-6;
    for index in [0, 2] {
        let airframe = worn(index, imbalance_kg_m)?;
        let (reads, speed) = hovering(&airframe)?;
        let forward = parts_of(&reads, speed, |read| read.accelerometer.value.x);
        let right = parts_of(&reads, speed, |read| read.accelerometer.value.y);
        let roll = parts_of(&reads, speed, |read| read.gyro.value.x);
        let pitch = parts_of(&reads, speed, |read| read.gyro.value.y);
        let hub = airframe.rotors.get(index).ok_or("a rotor")?.position_m - airframe.mass.cg_m();
        let [[about_x, _, _], [_, about_y, _], _] = airframe.mass.inertia_kg_m2().rows();
        // The hub is above, so a push to the right rolls the body right, and one forward pitches
        // it down, each a quarter turn after the force.
        let force = imbalance_kg_m * speed * speed / airframe.mass.mass_kg();
        for (push, rate, inertia, sense) in
            [(right, roll, about_x, 1.0), (forward, pitch, about_y, -1.0)]
        {
            let rocks = imbalance_kg_m * speed * hub.z.abs() / inertia;
            matches(libm::hypot(rate.0, rate.1), rocks);
            let late = (push.0 * rate.1 - push.1 * rate.0) / (force * rocks);
            assert!((late - sense).abs() < 0.03, "{late}");
        }
    }
    Ok(())
}

#[test]
fn a_shaken_sensor_off_the_center_feels_the_body_rock() -> Result<(), Failure> {
    let imbalance_kg_m = 2e-6;
    let mut airframe = worn(0, imbalance_kg_m)?;
    let arm_m = 0.1;
    if let Some(sensors) = &mut airframe.sensors {
        sensors.imu.offset_m += Vec3::new(0.0, arm_m, 0.0);
    }
    let (reads, speed) = hovering(&airframe)?;
    let lift = parts_of(&reads, speed, |read| read.accelerometer.value.z + G0_M_S2);
    let right = parts_of(&reads, speed, |read| read.accelerometer.value.y);
    let hub = airframe.rotors.first().ok_or("a rotor")?.position_m - airframe.mass.cg_m();
    let [[inertia, _, _], ..] = airframe.mass.inertia_kg_m2().rows();
    let pull = imbalance_kg_m * speed * speed;
    let rocks = pull * hub.z.abs() / inertia * arm_m;
    matches(libm::hypot(lift.0, lift.1), rocks);
    // A push to the right rolls the right side, where the sensor is, down as it comes.
    let along = (right.0 * lift.0 + right.1 * lift.1) * airframe.mass.mass_kg() / (pull * rocks);
    assert!((along - 1.0).abs() < 0.03, "{along}");
    Ok(())
}

/// The state now, bit for bit.
fn bits(session: &AnySession) -> Vec<u64> {
    session.snapshot().iter().map(|x| x.to_bits()).collect()
}

#[test]
fn sensors_change_no_flight_and_follow_the_seed() -> Result<(), Failure> {
    let airframe = x500()?;
    let nudged = format!("{HOVER}{NUDGES}");
    let mut plain = session(&nudged, &airframe)?;
    let mut one = sensed(&nudged, &airframe)?;
    let mut same = sensed(&nudged, &airframe)?;
    let mut other = sensed(
        &nudged.replacen("airframe =", "seed = 15\nairframe =", 1),
        &airframe,
    )?;
    for flight in [&mut plain, &mut one, &mut same, &mut other] {
        step(flight, 3000)?;
    }
    assert!(plain.readings().is_none());
    assert_eq!(bits(&plain), bits(&one));
    assert_ne!(plain.state_hash(), one.state_hash());
    assert_eq!(one.state_hash(), same.state_hash());
    assert_eq!(reading(&one)?, reading(&same)?);
    assert_eq!(bits(&one), bits(&other));
    assert_ne!(reading(&one)?, reading(&other)?);
    Ok(())
}

#[test]
fn an_aircrafts_fingerprint_holds_its_sensors() -> Result<(), Failure> {
    let x8 = clean(load_airframe("x8.toml", X8)?.airframe)?;
    let mut plain = session(RECTANGLE, &x8)?;
    let mut one = sensed(RECTANGLE, &x8)?;
    let mut same = sensed(RECTANGLE, &x8)?;
    for flight in [&mut plain, &mut one, &mut same] {
        step(flight, 100)?;
    }
    assert_eq!(bits(&plain), bits(&one));
    assert_ne!(plain.state_hash(), one.state_hash());
    assert_eq!(one.state_hash(), same.state_hash());
    Ok(())
}

#[test]
fn the_x500s_sensors_load_in_si() -> Result<(), Failure> {
    let airframe = x500()?;
    let imu = airframe.sensors.ok_or("sensors")?.imu;
    let close = |found: f64, expected: f64| {
        assert!(
            (found / expected - 1.0).abs() < 2e-3,
            "{found} against {expected}"
        );
    };
    let degree = core::f64::consts::PI / 180.0;
    // TDK's densities over the positive frequencies, and its full scales in 16 bits.
    let root = 2.0_f64.sqrt();
    close(imu.accelerometer.noise.random_walk, 70e-6 * G0_M_S2 / root);
    close(imu.accelerometer.range, 16.0 * G0_M_S2);
    close(imu.accelerometer.resolution, 16.0 * G0_M_S2 / 32_768.0);
    close(imu.accelerometer.bandwidth_hz, 200.0);
    close(imu.gyro.noise.random_walk, 2.8e-3 * degree / root);
    close(imu.gyro.turn_on_bias, 0.5 * degree);
    close(imu.gyro.scale_error, 0.005);
    close(imu.gyro.misalignment_rad, 0.5 * degree);
    close(imu.gyro.range, 2000.0 * degree);
    close(imu.gyro.resolution, 2000.0 * degree / 32_768.0);
    close(imu.offset_m.z, -0.025);
    let propeller = airframe.propellers.get("t1045").ok_or("a propeller")?;
    let hover_rad_s = {
        let mut hovering = session(HOVER, &airframe)?;
        step(&mut hovering, 1)?;
        field(&hovering.snapshot(), "rotor_speed_0")?
    };
    let graded = propeller.mass_kg.ok_or("a mass")? * 6.3e-3 / hover_rad_s;
    close(propeller.imbalance_kg_m.ok_or("an imbalance")?, graded);
    Ok(())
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
fn bad_sensors_are_refused_by_name() -> Result<(), Failure> {
    let cases = [
        (
            "random_walk = { value = 4.85e-4",
            "accelerometer.random_walk",
        ),
        (
            "bias_instability = { value = 4e-4",
            "accelerometer.bias_instability",
        ),
        (
            "rate_random_walk = { value = 4e-5",
            "accelerometer.rate_random_walk",
        ),
        ("turn_on_bias = { value = 0.5", "gyro.turn_on_bias"),
        ("range = { value = 2000", "gyro.range"),
        ("resolution = { value = 0.0610352", "gyro.resolution"),
    ];
    for (given, at) in cases {
        let (name, _) = given.split_once(" =").ok_or("a field")?;
        let (path, reason) = refusal(&X500.replacen(given, &format!("{name} = {{ value = -1"), 1))?;
        assert_eq!(path, format!("sensors.{at}.value"), "{reason}");
    }
    let edits = [
        (
            "value = 200, unit = \"Hz\"",
            "value = 500, unit = \"Hz\"",
            "sensors.accelerometer.bandwidth.value",
        ),
        (
            "misalignment = { value = 0.5",
            "misalignment = { value = 10",
            "sensors.accelerometer.misalignment.value",
        ),
        (
            "unit = \"g mm\"",
            "unit = \"g\"",
            "propellers.t1045.imbalance.unit",
        ),
        ("turn_on_bias", "bias", "sensors.accelerometer.bias"),
    ];
    for (given, wrong, at) in edits {
        let (path, reason) = refusal(&X500.replacen(given, wrong, 1))?;
        assert_eq!(path, at, "{reason}");
    }
    Ok(())
}

#[test]
fn a_missing_number_of_a_sensor_is_named() -> Result<(), Failure> {
    let line = X500.lines().find(|line| line.starts_with("range ="));
    let (path, reason) = refusal(&X500.replacen(line.ok_or("a range")?, "", 1))?;
    assert_eq!(path, "sensors.accelerometer");
    assert_eq!(reason, "missing field `range`");
    Ok(())
}

#[test]
fn old_files_and_airframes_without_sensors_say_what_they_need() -> Result<(), Failure> {
    let old = X500.replacen("schema_version = 2", "schema_version = 1", 1);
    let cut = |from: &str, to: &str| -> Result<String, Failure> {
        let (before, rest) = old.split_once(from).ok_or("the start of the cut")?;
        let (_, after) = rest.split_once(to).ok_or("the end of the cut")?;
        Ok(format!("{before}{to}{after}"))
    };
    let without = [
        ("[sensors]\n", "sensors"),
        ("[visual]\n", "propellers.t1045.imbalance"),
    ];
    for (to, at) in without {
        let (path, reason) = refusal(&cut("[collision]\n", to)?)?;
        assert_eq!(path, at);
        assert_eq!(reason, "needs `schema_version = 2`");
    }
    let mut airframe = x500()?;
    airframe.sensors = None;
    let refused = sensed(HOVER, &airframe).err().ok_or("it flies")?;
    assert!(refused.to_string().contains("no [sensors]"), "{refused}");
    Ok(())
}
