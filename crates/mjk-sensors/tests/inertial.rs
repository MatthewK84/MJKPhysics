//! The accelerometer and the gyro (#72): what they feel in free fall, at rest and away from the
//! center of mass; each error against its configured size; the filter against Butterworth's
//! response; and what is refused.

use core::f64::consts::{PI, TAU};

use mjk_math::{Body, EulerAngles, Rotation, Vec3, World, state_hash};
use mjk_sensors::SensorError;
use mjk_sensors::inertial::{Imu, ImuData, ImuReading, Motion, Triad, TriadData, specific_force};
use mjk_sensors::noise::NoiseData;

const PHYSICS_HZ: u32 = 1000;
const G: f64 = 9.81;

/// A sensor without errors.
const PERFECT: TriadData = TriadData {
    noise: NoiseData {
        random_walk: 0.0,
        bias_instability: 0.0,
        rate_random_walk: 0.0,
    },
    turn_on_bias: 0.0,
    scale_error: 0.0,
    misalignment_rad: 0.0,
    range: 1000.0,
    resolution: 0.0,
    bandwidth_hz: 100.0,
};

fn imu(accelerometer: TriadData, gyro: TriadData, seed: u64) -> Result<Imu, SensorError> {
    let data = ImuData {
        accelerometer,
        gyro,
        offset_m: Vec3::zero(),
    };
    Imu::new(&data, PHYSICS_HZ, seed)
}

fn feeling(force: [f64; 3], rate: [f64; 3]) -> Motion {
    Motion {
        specific_force_m_s2: Vec3::from_array(force),
        rate_rad_s: Vec3::from_array(rate),
        acceleration_rad_s2: Vec3::zero(),
    }
}

/// What a sensor with `accelerometer` first reads of `force`: the filter starts at rest.
fn first(accelerometer: TriadData, force: [f64; 3], seed: u64) -> Result<ImuReading, SensorError> {
    let mut subject = imu(accelerometer, PERFECT, seed)?;
    subject.step(&feeling(force, [0.0; 3]));
    Ok(subject.reading())
}

fn assert_close(found: Vec3<Body>, wanted: [f64; 3], tolerance: f64) {
    let gap = (found - Vec3::from_array(wanted)).norm();
    assert!(gap <= tolerance, "{found:?} is not {wanted:?}");
}

#[test]
fn free_fall_reads_zero_and_rest_reads_one_g_up() -> Result<(), SensorError> {
    let gravity: Vec3<World> = Vec3::new(0.0, 0.0, G);
    let attitude: Rotation<World, Body> = Rotation::from_euler(EulerAngles {
        roll_rad: 0.0,
        pitch_rad: 0.5,
        yaw_rad: 1.0,
    });
    let falling = specific_force(attitude, gravity, gravity);
    assert_close(falling, [0.0; 3], 0.0);
    // At rest with the nose 0.5 rad up, the push of the ground is up: forward and up in the body.
    let resting = specific_force(attitude, Vec3::zero(), gravity);
    let expected = [G * libm::sin(0.5), 0.0, -G * libm::cos(0.5)];
    assert_close(resting, expected, 1e-14);
    let mut subject = imu(PERFECT, PERFECT, 1)?;
    assert_eq!(subject.reading(), ImuReading::default());
    subject.step(&feeling(expected, [0.1, 0.2, -0.3]));
    assert_close(subject.reading().accelerometer.value, expected, 1e-14);
    assert_close(subject.reading().gyro.value, [0.1, 0.2, -0.3], 1e-15);
    assert!(!subject.reading().accelerometer.saturated);
    Ok(())
}

#[test]
fn away_from_the_center_it_feels_the_turning() -> Result<(), SensorError> {
    let motion = Motion {
        specific_force_m_s2: Vec3::new(1.0, 2.0, 3.0),
        rate_rad_s: Vec3::new(0.0, 0.0, 2.0),
        acceleration_rad_s2: Vec3::new(0.0, 0.0, 5.0),
    };
    // At 0.1 m ahead: 4 · 0.1 toward the center, and 5 · 0.1 to the right.
    let felt = motion.specific_force_at(Vec3::new(0.1, 0.0, 0.0));
    assert_close(felt, [0.6, 2.5, 3.0], 1e-15);
    let data = ImuData {
        accelerometer: PERFECT,
        gyro: PERFECT,
        offset_m: Vec3::new(0.1, 0.0, 0.0),
    };
    let mut subject = Imu::new(&data, PHYSICS_HZ, 1)?;
    subject.step(&motion);
    assert_close(
        subject.reading().accelerometer.value,
        [0.6, 2.5, 3.0],
        1e-14,
    );
    assert_close(subject.reading().gyro.value, [0.0, 0.0, 2.0], 1e-15);
    Ok(())
}

/// The standard deviations of what `read` gives for many sensors, about `mean`.
fn scatter(
    read: impl Fn(u64) -> Result<[f64; 9], SensorError>,
    mean: [f64; 9],
) -> Result<[f64; 9], SensorError> {
    let seeds = 4000_u32;
    let mut squares = [0.0; 9];
    for seed in 0..seeds {
        for ((square, value), middle) in squares.iter_mut().zip(read(u64::from(seed))?).zip(mean) {
            *square += (value - middle) * (value - middle);
        }
    }
    Ok(squares.map(|square| (square / f64::from(seeds)).sqrt()))
}

/// What the three axes read of a unit force along each axis.
fn columns(data: TriadData, seed: u64) -> Result<[f64; 9], SensorError> {
    let along =
        |force| first(data, force, seed).map(|reading| reading.accelerometer.value.to_array());
    let mut entries = [0.0; 9];
    let units = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for (column, unit) in entries.chunks_exact_mut(3).zip(units) {
        column.copy_from_slice(&along(unit)?);
    }
    Ok(entries)
}

const IDENTITY: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// Each of `found` is within 5 % of `wanted`, over four standard errors for 4000 sensors.
fn assert_scatter(found: [f64; 9], wanted: [f64; 9]) {
    for (one, other) in found.into_iter().zip(wanted) {
        assert!((one - other).abs() <= 0.05 * other + 1e-13, "{found:?}");
    }
}

#[test]
fn each_start_draws_errors_of_the_configured_size() -> Result<(), SensorError> {
    let biased = TriadData {
        turn_on_bias: 0.3,
        ..PERFECT
    };
    let read = |seed| {
        let [x, y, z] = first(biased, [0.0; 3], seed)?
            .accelerometer
            .value
            .to_array();
        Ok([x, y, z, x, y, z, x, y, z])
    };
    assert_scatter(scatter(read, [0.0; 9])?, [0.3; 9]);
    let scaled = TriadData {
        scale_error: 0.02,
        ..PERFECT
    };
    let diagonal = IDENTITY.map(|entry| 0.02 * entry);
    assert_scatter(scatter(|seed| columns(scaled, seed), IDENTITY)?, diagonal);
    let leaning = TriadData {
        misalignment_rad: 0.01,
        ..PERFECT
    };
    let rest = IDENTITY.map(|entry| 0.01 * (1.0 - entry));
    assert_scatter(scatter(|seed| columns(leaning, seed), IDENTITY)?, rest);
    Ok(())
}

#[test]
fn the_nine_errors_of_a_response_are_drawn_apart() -> Result<(), SensorError> {
    let data = TriadData {
        scale_error: 0.01,
        misalignment_rad: 0.01,
        ..PERFECT
    };
    let entries = columns(data, 5)?;
    for (index, one) in entries.iter().enumerate() {
        for (place, other) in entries.iter().enumerate().skip(index + 1) {
            assert!((one - other).abs() > 1e-9, "{index} and {place}");
        }
    }
    Ok(())
}

#[test]
fn the_bias_is_what_a_sensor_at_rest_reads() -> Result<(), SensorError> {
    let data = TriadData {
        noise: NoiseData {
            random_walk: 0.0,
            bias_instability: 0.01,
            rate_random_walk: 0.0,
        },
        turn_on_bias: 0.3,
        bandwidth_hz: 499.0,
        ..PERFECT
    };
    let mut subject = imu(data, data, 9)?;
    subject.step(&Motion::default());
    let reading = subject.reading();
    for (found, triad) in [
        (reading.accelerometer.value, subject.accelerometer()),
        (reading.gyro.value, subject.gyro()),
    ] {
        assert!((found - triad.bias()).norm() < 1e-12);
        assert!(found.norm() > 0.01);
    }
    Ok(())
}

#[test]
fn the_six_axes_have_noises_of_their_own() -> Result<(), SensorError> {
    let noisy = TriadData {
        noise: NoiseData {
            random_walk: 0.01,
            ..PERFECT.noise
        },
        ..PERFECT
    };
    let mut subject = imu(noisy, noisy, 11)?;
    let mut products = [[0.0; 6]; 6];
    let samples = 20_000_u32;
    for _ in 0..samples {
        subject.step(&Motion::default());
        let reading = subject.reading();
        let mut values = [0.0; 6];
        let triads = [reading.accelerometer, reading.gyro];
        for (place, triad) in values.chunks_exact_mut(3).zip(triads) {
            place.copy_from_slice(&triad.value.to_array());
        }
        for (row, one) in products.iter_mut().zip(values) {
            for (sum, other) in row.iter_mut().zip(values) {
                *sum += one * other / f64::from(samples);
            }
        }
    }
    // A second-order Butterworth filter passes noise as an ideal one 1.11 times as wide does.
    let expected = 0.01 * 0.01 * 2.0 * 1.11 * 100.0;
    for (index, row) in products.iter().enumerate() {
        for (place, sum) in row.iter().enumerate() {
            let wanted = if index == place { expected } else { 0.0 };
            assert!((sum - wanted).abs() < 0.08 * expected, "{products:?}");
        }
    }
    Ok(())
}

/// How much of a sine of `frequency_hz` passes a filter of 100 Hz, and what a constant does.
fn passed(frequency_hz: f64) -> Result<f64, SensorError> {
    let mut subject = imu(PERFECT, PERFECT, 1)?;
    let mut largest = 0.0_f64;
    for step in 0..20_000_u32 {
        let time_s = f64::from(step) / f64::from(PHYSICS_HZ);
        let force = libm::sin(TAU * frequency_hz * time_s);
        subject.step(&feeling([force, 5.0, 0.0], [0.0; 3]));
        let [x, y, _] = subject.reading().accelerometer.value.to_array();
        assert!((y - 5.0).abs() < 1e-12, "{y}");
        if step > 1000 {
            largest = largest.max(x.abs());
        }
    }
    Ok(largest)
}

#[test]
fn the_filter_has_butterworths_response() -> Result<(), SensorError> {
    // Frequencies that do not divide the physics rate, so that the samples meet the peaks.
    for frequency_hz in [10.03, 50.03, 100.03, 200.03, 400.03] {
        let ratio = libm::tan(PI * frequency_hz / 1000.0) / libm::tan(PI * 0.1);
        let expected = 1.0 / (1.0 + ratio * ratio * ratio * ratio).sqrt();
        let found = passed(frequency_hz)?;
        assert!(
            (found - expected).abs() < 1e-4,
            "{frequency_hz}: {found} {expected}"
        );
    }
    assert!((passed(100.03)? - 0.5_f64.sqrt()).abs() < 1e-3);
    Ok(())
}

#[test]
fn readings_come_in_steps_and_stop_at_the_range() -> Result<(), SensorError> {
    let data = TriadData {
        range: 10.0,
        resolution: 0.25,
        ..PERFECT
    };
    let stepped = first(data, [1.13, -1.12, 0.12], 1)?.accelerometer;
    assert_close(stepped.value, [1.25, -1.0, 0.0], 1e-15);
    assert!(!stepped.saturated);
    for (force, wanted) in [
        ([12.0, 1.0, 1.0], [10.0, 1.0, 1.0]),
        ([1.0, -12.0, 1.0], [1.0, -10.0, 1.0]),
        ([1.0, 1.0, 10.0], [1.0, 1.0, 10.0]),
    ] {
        let ended = first(data, force, 1)?.accelerometer;
        assert_close(ended.value, wanted, 0.0);
        assert!(ended.saturated);
    }
    // A step that does not divide the range does not lead beyond it.
    let coarse = TriadData {
        range: 10.0,
        resolution: 4.0,
        ..PERFECT
    };
    assert_close(
        first(coarse, [11.0, 5.0, 7.0], 1)?.accelerometer.value,
        [10.0, 4.0, 8.0],
        0.0,
    );
    Ok(())
}

fn refusal(accelerometer: TriadData) -> &'static str {
    let data = ImuData {
        accelerometer,
        gyro: PERFECT,
        offset_m: Vec3::zero(),
    };
    let accepted = Imu::new(&data, PHYSICS_HZ, 1).map(|_| "accepted");
    accepted.unwrap_or_else(|error| error.name)
}

#[test]
fn bad_sensors_are_refused_by_name() {
    let of = |change: fn(&mut TriadData)| {
        let mut data = PERFECT;
        change(&mut data);
        refusal(data)
    };
    assert_eq!(of(|data| data.noise.random_walk = -1.0), "random walk");
    assert_eq!(of(|data| data.turn_on_bias = -1.0), "turn-on bias");
    assert_eq!(of(|data| data.scale_error = 0.11), "scale error");
    assert_eq!(of(|data| data.scale_error = 0.1), "accepted");
    assert_eq!(of(|data| data.misalignment_rad = -0.01), "misalignment");
    assert_eq!(of(|data| data.range = 0.0), "range");
    assert_eq!(of(|data| data.resolution = f64::NAN), "resolution");
    assert_eq!(of(|data| data.bandwidth_hz = 0.0), "bandwidth");
    assert_eq!(of(|data| data.bandwidth_hz = 500.0), "bandwidth");
    assert_eq!(of(|data| data.bandwidth_hz = 499.0), "accepted");
    let offset_m = Vec3::new(f64::NAN, 0.0, 0.0);
    let data = ImuData {
        accelerometer: PERFECT,
        gyro: PERFECT,
        offset_m,
    };
    let error = Imu::new(&data, PHYSICS_HZ, 1).expect_err("must be refused");
    assert_eq!(error.name, "offset");
}

/// A sensor's hash after two steps of `force`.
fn hash_of(data: TriadData, force: f64, triad: fn(&Imu) -> &Triad) -> Result<u64, SensorError> {
    let mut subject = imu(data, data, 1)?;
    subject.step(&feeling([force; 3], [force; 3]));
    Ok(state_hash(triad(&subject)))
}

#[test]
fn the_state_hash_covers_everything_later_readings_depend_on() -> Result<(), SensorError> {
    for triad in [Imu::accelerometer, Imu::gyro] {
        let plain = hash_of(PERFECT, 1.0, triad)?;
        let scale_error = 0.01;
        let turn_on_bias = 0.01;
        let scaled = TriadData {
            scale_error,
            ..PERFECT
        };
        let biased = TriadData {
            turn_on_bias,
            ..PERFECT
        };
        // The filter remembers the force, and with none the response and the bias still differ.
        assert_ne!(plain, hash_of(PERFECT, 2.0, triad)?);
        assert_ne!(hash_of(PERFECT, 0.0, triad)?, hash_of(scaled, 0.0, triad)?);
        assert_ne!(plain, hash_of(biased, 1.0, triad)?);
        assert_eq!(plain, hash_of(PERFECT, 1.0, triad)?);
    }
    let mut subject = imu(PERFECT, PERFECT, 1)?;
    let before = state_hash(&subject);
    subject.step(&Motion::default());
    let resting = state_hash(&subject);
    assert_ne!(before, resting);
    let mut turning = imu(PERFECT, PERFECT, 1)?;
    turning.step(&feeling([0.0; 3], [1.0, 0.0, 0.0]));
    assert_ne!(resting, state_hash(&turning));
    Ok(())
}
