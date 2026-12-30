//! The satellite navigation receiver, the barometer and the airspeed sensor
//! ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)) against what they are configured
//! to be: the size and memory of every error, the latency, the dropouts, and the earth's shape.

use mjk_dynamics::Clock;
use mjk_math::{StateHash, StateHasher, Vec3, Xoshiro256StarStar};
use mjk_sensors::SensorError;
use mjk_sensors::air::{
    Airspeed, AirspeedData, AirspeedReading, Airstream, Barometer, BarometerData,
};
use mjk_sensors::gauge::GaugeData;
use mjk_sensors::gnss::{Fix, Geodetic, Gnss, GnssData, Home};
use mjk_sensors::noise::{Noise, NoiseData};

const PHYSICS_HZ: u32 = 1000;
const SEED: u64 = 14;

/// Reads at every step, without errors.
const CLEAN: GaugeData = GaugeData {
    rate_hz: PHYSICS_HZ,
    noise: 0.0,
    drift: 0.0,
    turn_on_bias: 0.0,
    scale_error: 0.0,
    resolution: 0.0,
};

const BAROMETER: BarometerData = BarometerData {
    gauge: CLEAN,
    airflow_error: 0.0,
    downwash_error: 0.0,
};

const AIRSPEED: AirspeedData = AirspeedData {
    gauge: CLEAN,
    position_error: 0.0,
    range_pa: 1e4,
};

/// Ten fixes a second, at once and without errors.
const GNSS: GnssData = GnssData {
    rate_hz: 10,
    latency_s: 0.0,
    horizontal_m: 0.0,
    vertical_m: 0.0,
    correlation_s: 100.0,
    velocity_m_s: 0.0,
    dropout_share: 0.0,
    dropout_s: 0.1,
};

/// Flying at 20 m/s with a little slip, under rotors.
const AIR: Airstream = Airstream {
    pressure_pa: 101_325.0,
    density_kg_m3: 0.8,
    velocity_m_s: Vec3::new(20.0, 3.0, -4.0),
    induced_pa: 10.0,
};

fn near(found: f64, expected: f64, within: f64) {
    assert!(
        (found - expected).abs() <= within,
        "{found} is not within {within} of {expected}"
    );
}

fn mean(values: &[f64]) -> f64 {
    let count = values.iter().map(|_| 1.0).sum::<f64>();
    values.iter().sum::<f64>() / count
}

/// The standard deviation about zero.
fn size(values: &[f64]) -> f64 {
    let squares: Vec<f64> = values.iter().map(|x| x * x).collect();
    mean(&squares).sqrt()
}

fn home(latitude_deg: f64) -> Result<Home, SensorError> {
    Home::new(Geodetic {
        latitude_rad: latitude_deg.to_radians(),
        longitude_rad: 0.1,
        altitude_m: 0.0,
    })
}

fn clock(tick: u32) -> Result<Clock, String> {
    Clock::at(PHYSICS_HZ, u64::from(tick)).map_err(|error| format!("{error:?}"))
}

#[test]
fn a_barometer_reads_the_pressure_at_its_opening() -> Result<(), SensorError> {
    let mut clean = Barometer::new(&BAROMETER, PHYSICS_HZ, SEED)?;
    near(clean.reading_pa(), 0.0, 0.0);
    clean.step(0, &AIR);
    near(clean.reading_pa(), 101_325.0, 1e-9);
    // ½ · 0.8 · (20² + 3² + 4²) = 170 Pa of wind, and 10 Pa of downwash.
    let placed = BarometerData {
        airflow_error: -0.2,
        downwash_error: 0.5,
        ..BAROMETER
    };
    let mut off = Barometer::new(&placed, PHYSICS_HZ, SEED)?;
    off.step(0, &AIR);
    near(off.reading_pa(), 101_325.0 - 34.0 + 5.0, 1e-9);
    Ok(())
}

/// The errors of the first `readings` of a barometer with `gauge`.
fn errors(gauge: GaugeData, seed: u64, readings: u64) -> Result<Vec<f64>, SensorError> {
    let mut own = Barometer::new(&BarometerData { gauge, ..BAROMETER }, PHYSICS_HZ, seed)?;
    let every = u64::from(PHYSICS_HZ / gauge.rate_hz);
    let read = |index: u64| {
        own.step(index * every, &AIR);
        own.reading_pa() - AIR.pressure_pa
    };
    Ok((0..readings).map(read).collect())
}

#[test]
fn a_gauges_noise_has_its_size() -> Result<(), SensorError> {
    // 20 000 readings, at 50 a second.
    let hissing = GaugeData {
        rate_hz: 50,
        noise: 1.5,
        ..CLEAN
    };
    let found = errors(hissing, SEED, 20_000)?;
    near(size(&found), 1.5, 0.03);
    near(mean(&found), 0.0, 0.04);
    Ok(())
}

#[test]
fn a_gauges_bias_and_scale_have_their_sizes() -> Result<(), SensorError> {
    let made = GaugeData {
        turn_on_bias: 30.0,
        ..CLEAN
    };
    let stretched = GaugeData {
        scale_error: 0.01,
        ..CLEAN
    };
    let walking = GaugeData {
        rate_hz: 10,
        drift: 0.7,
        ..CLEAN
    };
    // 4000 sensors, and how far the bias of each walks in 4 s.
    let (mut biases, mut scales, mut walks) = (Vec::new(), Vec::new(), Vec::new());
    for seed in 0..4000 {
        biases.extend(errors(made, seed, 1)?);
        scales.extend(errors(stretched, seed, 1)?);
        walks.extend(errors(walking, seed, 40)?.last());
    }
    near(size(&biases), 30.0, 1.5);
    near(size(&scales) / AIR.pressure_pa, 0.01, 5e-4);
    near(size(&walks), 0.7 * 2.0, 0.07);
    Ok(())
}

#[test]
fn a_gauges_errors_add_to_its_reading() -> Result<(), SensorError> {
    let gauge = GaugeData {
        rate_hz: 100,
        noise: 2.0,
        drift: 3.0,
        turn_on_bias: 30.0,
        scale_error: 0.01,
        resolution: 0.0,
    };
    let mut making = Xoshiro256StarStar::named(SEED, "barometer/making");
    let bias = 30.0 * making.next_gaussian();
    let scale = 1.0 + 0.01 * making.next_gaussian();
    let own = NoiseData {
        random_walk: 2.0 * 0.1,
        bias_instability: 0.0,
        rate_random_walk: 3.0,
    };
    let mut noise = Noise::new(&own, 0.01, Xoshiro256StarStar::named(SEED, "barometer"))?;
    for found in errors(gauge, SEED, 5)? {
        let read = AIR.pressure_pa * scale + bias + noise.step();
        near(found, read - AIR.pressure_pa, 1e-9);
    }
    Ok(())
}

#[test]
fn a_gauges_fingerprint_holds_its_errors_and_its_reading() -> Result<(), SensorError> {
    let gauge = GaugeData {
        turn_on_bias: 1.0,
        ..CLEAN
    };
    let hash = |sensor: &dyn Fn(&mut StateHasher)| {
        let mut hasher = StateHasher::new();
        sensor(&mut hasher);
        hasher.finish()
    };
    let barometer = |seed: u64, steps: u64| -> Result<u64, SensorError> {
        let mut own = Barometer::new(&BarometerData { gauge, ..BAROMETER }, PHYSICS_HZ, seed)?;
        (0..steps).for_each(|tick| own.step(tick, &AIR));
        Ok(hash(&|hasher| own.hash_state(hasher)))
    };
    let airspeed = |seed: u64, steps: u64| -> Result<u64, SensorError> {
        let mut own = Airspeed::new(&AirspeedData { gauge, ..AIRSPEED }, PHYSICS_HZ, seed)?;
        (0..steps).for_each(|tick| own.step(tick, &AIR));
        Ok(hash(&|hasher| own.hash_state(hasher)))
    };
    let sensors: [&dyn Fn(u64, u64) -> Result<u64, SensorError>; 2] = [&barometer, &airspeed];
    for of in sensors {
        assert_eq!(of(1, 0)?, of(1, 0)?);
        assert_ne!(of(1, 0)?, of(2, 0)?);
        assert_ne!(of(1, 0)?, of(1, 1)?);
    }
    Ok(())
}

#[test]
fn a_gauge_reads_in_whole_steps() -> Result<(), SensorError> {
    let coarse = GaugeData {
        resolution: 25.0,
        noise: 40.0,
        ..CLEAN
    };
    let steps = errors(coarse, SEED, 200)?;
    let whole = |x: &f64| (x / 25.0 - (x / 25.0).round()).abs() < 1e-9;
    assert!(steps.iter().all(whole));
    assert!(steps.iter().any(|x| x.abs() > 1.0));
    Ok(())
}

#[test]
fn a_gauge_reads_at_its_own_rate() -> Result<(), SensorError> {
    let gauge = GaugeData {
        rate_hz: 50,
        noise: 1.0,
        ..CLEAN
    };
    let mut barometer = Barometer::new(&BarometerData { gauge, ..BAROMETER }, PHYSICS_HZ, SEED)?;
    let sensor = AirspeedData { gauge, ..AIRSPEED };
    let mut airspeed = Airspeed::new(&sensor, PHYSICS_HZ, SEED)?;
    let mut seen = (Vec::new(), Vec::new());
    for tick in 0..100 {
        barometer.step(tick, &AIR);
        airspeed.step(tick, &AIR);
        seen.0.push(barometer.reading_pa().to_bits());
        seen.1.push(airspeed.reading().differential_pa.to_bits());
    }
    seen.0.dedup();
    seen.1.dedup();
    assert_eq!((seen.0.len(), seen.1.len()), (5, 5));
    assert_eq!((barometer.samples(), airspeed.samples()), (5, 5));
    Ok(())
}

#[test]
fn a_pitot_tube_reads_the_airspeed_along_the_nose() -> Result<(), SensorError> {
    let reading = |data: &AirspeedData, air: &Airstream| -> Result<_, SensorError> {
        let mut sensor = Airspeed::new(data, PHYSICS_HZ, SEED)?;
        sensor.step(0, air);
        Ok(sensor.reading())
    };
    let clean = reading(&AIRSPEED, &AIR)?;
    near(clean.differential_pa, 160.0, 1e-9);
    // Thin air makes the indicated airspeed fall short of the 20 m/s.
    near(clean.indicated_m_s, 20.0 * (0.8_f64 / 1.225).sqrt(), 1e-9);
    let placed = AirspeedData {
        position_error: 0.05,
        ..AIRSPEED
    };
    near(reading(&placed, &AIR)?.differential_pa, 168.0, 1e-9);
    let short = AirspeedData {
        range_pa: 150.0,
        ..AIRSPEED
    };
    near(reading(&short, &AIR)?.differential_pa, 150.0, 0.0);
    // Flying backward, and a bias that makes the pressure negative, read no speed.
    let backward = Airstream {
        velocity_m_s: Vec3::new(-20.0, 0.0, 0.0),
        ..AIR
    };
    let still = reading(&AIRSPEED, &backward)?;
    near(still.differential_pa, 0.0, 0.0);
    let gauge = GaugeData {
        turn_on_bias: 20.0,
        ..CLEAN
    };
    let biased = AirspeedData { gauge, ..AIRSPEED };
    let mut signs = [0, 0];
    for seed in 0..50 {
        let mut sensor = Airspeed::new(&biased, PHYSICS_HZ, seed)?;
        sensor.step(0, &backward);
        let read = sensor.reading();
        let below = read.differential_pa < 0.0;
        assert_eq!(below, read.indicated_m_s <= 0.0);
        if let Some(sign) = signs.get_mut(usize::from(below)) {
            *sign += 1;
        }
    }
    assert!(signs.iter().all(|count| *count > 10), "{signs:?}");
    Ok(())
}

#[test]
fn a_meter_is_the_ellipsoids_meter() -> Result<(), SensorError> {
    // The length of a degree of latitude and of longitude on WGS-84, m, as tables print them.
    let table = [
        (0.0, 110_574.0, 111_320.0),
        (45.0, 111_132.0, 78_847.0),
        (60.0, 111_412.0, 55_800.0),
    ];
    for (latitude_deg, along_m, across_m) in table {
        let home = home(latitude_deg)?;
        let place = home.geodetic(Vec3::new(1000.0, -2000.0, -30.0));
        let north_deg = (place.latitude_rad - home.place().latitude_rad).to_degrees();
        let east_deg = (place.longitude_rad - home.place().longitude_rad).to_degrees();
        near(1000.0 / north_deg, along_m, 1.0);
        near(-2000.0 / east_deg, across_m, 1.0);
        near(place.altitude_m, 30.0, 1e-9);
    }
    // Higher up, the same turn is longer by the height: 2 km of 6371 km.
    let high = Home::new(Geodetic {
        latitude_rad: 0.0,
        longitude_rad: 0.0,
        altitude_m: 2000.0,
    })?;
    let place = high.geodetic(Vec3::new(1000.0, 1000.0, 5.0));
    near(1000.0 / place.latitude_rad, 6_335_439.0 + 2000.0, 1.0);
    near(1000.0 / place.longitude_rad, 6_378_137.0 + 2000.0, 1.0);
    near(place.altitude_m, 1995.0, 1e-9);
    Ok(())
}

/// The fixes of `data` while it moves north at 3 m/s, for `ticks`, each with the tick at which it
/// came out.
fn fixes(
    data: &GnssData,
    seed: u64,
    ticks: u32,
) -> Result<Vec<(u32, Fix)>, Box<dyn std::error::Error>> {
    let mut gnss = Gnss::new(data, home(47.0)?, PHYSICS_HZ, seed)?;
    let mut found = Vec::new();
    let mut count = 0;
    for tick in 0..ticks {
        let north_m = 3.0 * f64::from(tick) / f64::from(PHYSICS_HZ);
        let velocity = Vec3::new(3.0, 0.0, 0.0);
        gnss.step(&clock(tick)?, Vec3::new(north_m, 7.0, -9.0), velocity);
        if gnss.reading().fixes > count {
            count += 1;
            assert_eq!(gnss.reading().fixes, count);
            found.push((tick, gnss.reading().fix));
        }
    }
    Ok(found)
}

#[test]
fn a_fix_comes_out_after_its_latency() -> Result<(), Box<dyn std::error::Error>> {
    for (latency_s, late) in [(0.0, 0), (0.001, 1), (0.04, 40), (0.25, 250), (2.0, 2000)] {
        let data = GnssData { latency_s, ..GNSS };
        let found = fixes(&data, SEED, 3000)?;
        assert_eq!(found.len(), usize::try_from((3000 - late - 1) / 100 + 1)?);
        for ((tick, fix), taken) in found.iter().zip((0..).step_by(100)) {
            assert_eq!(*tick, taken + late, "{latency_s}");
            let time_s = f64::from(taken) / 1000.0;
            near(fix.time_s, time_s, 1e-12);
            // It is where the receiver was then, not where it is now.
            near(fix.position_m.x, 3.0 * time_s, 1e-12);
            near(fix.velocity_m_s.x, 3.0, 0.0);
            near(fix.place.altitude_m, 9.0, 1e-9);
        }
    }
    Ok(())
}

#[test]
fn the_position_error_has_its_size_and_its_memory() -> Result<(), SensorError> {
    let data = GnssData {
        horizontal_m: 1.2,
        vertical_m: 2.5,
        correlation_s: 5.0,
        velocity_m_s: 0.05,
        ..GNSS
    };
    // Four hours, a fix at a time: about 1400 memories long.
    let mut gnss = Gnss::new(&data, home(47.0)?, PHYSICS_HZ, SEED)?;
    let mut errors = [const { Vec::new() }; 4];
    for index in 0..144_000_u64 {
        let Ok(now) = Clock::at(PHYSICS_HZ, index * 100) else {
            break;
        };
        gnss.step(&now, Vec3::zero(), Vec3::zero());
        let fix = gnss.reading().fix;
        let row = [
            fix.position_m.x,
            fix.position_m.y,
            fix.position_m.z,
            fix.velocity_m_s.y,
        ];
        for (column, value) in errors.iter_mut().zip(row) {
            column.push(value);
        }
    }
    let [north, east, down, velocity] = &errors;
    assert_eq!(north.len(), 144_000);
    near(size(north), 1.2, 0.08);
    near(size(east), 1.2, 0.08);
    near(size(down), 2.5, 0.16);
    near(size(velocity), 0.05, 5e-4);
    // After one memory, 50 fixes, a share of 1/e is left; the velocity has none.
    let kept = |values: &[f64]| {
        let products: Vec<f64> = values
            .iter()
            .zip(values.iter().skip(50))
            .map(|(first, later)| first * later)
            .collect();
        mean(&products) / (size(values) * size(values))
    };
    near(kept(north), libm::exp(-1.0), 0.05);
    near(kept(down), libm::exp(-1.0), 0.05);
    near(kept(velocity), 0.0, 0.01);
    let across: Vec<f64> = north.iter().zip(east).map(|(x, y)| x * y).collect();
    near(mean(&across) / 1.44, 0.0, 0.08);
    Ok(())
}

#[test]
fn a_fixs_errors_add_to_the_truth() -> Result<(), SensorError> {
    // An error that remembers for so long is still the one it began with.
    let data = GnssData {
        horizontal_m: 1.0,
        vertical_m: 2.0,
        correlation_s: 1e12,
        velocity_m_s: 0.5,
        ..GNSS
    };
    let mut stream = Xoshiro256StarStar::named(SEED, "gnss");
    let mut draw = || [(); 3].map(|()| stream.next_gaussian());
    let ([north, east, down], _, [forward, right, fall]) = (draw(), draw(), draw());
    let mut gnss = Gnss::new(&data, home(47.0)?, PHYSICS_HZ, SEED)?;
    let Ok(start) = Clock::at(PHYSICS_HZ, 0) else {
        return Ok(());
    };
    let truth = Vec3::new(10.0, 20.0, -30.0);
    gnss.step(&start, truth, Vec3::new(1.0, 2.0, 3.0));
    let fix = gnss.reading().fix;
    let place = truth + Vec3::new(north, east, 2.0 * down);
    near((fix.position_m - place).norm(), 0.0, 1e-5);
    let speed = Vec3::new(1.0, 2.0, 3.0) + Vec3::new(forward, right, fall) * 0.5;
    near((fix.velocity_m_s - speed).norm(), 0.0, 1e-12);
    Ok(())
}

#[test]
fn dropouts_take_their_share_and_last_their_length() -> Result<(), SensorError> {
    let data = GnssData {
        dropout_share: 0.2,
        dropout_s: 1.5,
        ..GNSS
    };
    let mut gnss = Gnss::new(&data, home(47.0)?, PHYSICS_HZ, SEED)?;
    let (mut lost, mut began) = (0.0, 0.0);
    let mut before = false;
    for index in 0..200_000_u64 {
        let Ok(now) = Clock::at(PHYSICS_HZ, index * 100) else {
            break;
        };
        let fixes = gnss.reading().fixes;
        gnss.step(&now, Vec3::zero(), Vec3::zero());
        let is_lost = gnss.reading().lost;
        assert_eq!(gnss.reading().fixes - fixes, u64::from(!is_lost));
        lost += f64::from(u8::from(is_lost));
        began += f64::from(u8::from(is_lost && !before));
        before = is_lost;
    }
    near(lost / 200_000.0, 0.2, 0.012);
    near(lost / began * 0.1, 1.5, 0.08);
    Ok(())
}

/// A receiver that is denied its signals has no fixes, and afterward the ones it would have had.
#[test]
fn a_denied_receiver_loses_only_the_fixes_of_that_time() -> Result<(), Box<dyn std::error::Error>> {
    let data = GnssData {
        horizontal_m: 1.2,
        velocity_m_s: 0.05,
        ..GNSS
    };
    let mut free = Gnss::new(&data, home(47.0)?, PHYSICS_HZ, SEED)?;
    let mut denied = free.clone();
    for tick in 0..2000 {
        denied.deny((450..1050).contains(&tick));
        for gnss in [&mut free, &mut denied] {
            gnss.step(&clock(tick)?, Vec3::zero(), Vec3::zero());
        }
        // The fixes at ticks 500 to 1000 are missing.
        let out = (500..1100).contains(&tick);
        assert_eq!(denied.reading().lost, out, "{tick}");
        assert_eq!(denied.reading().fix == free.reading().fix, !out, "{tick}");
    }
    assert_eq!((free.reading().fixes, denied.reading().fixes), (20, 14));
    Ok(())
}

#[test]
fn a_pressure_says_an_airspeed() {
    let read = AirspeedReading::of(245.0);
    near(read.differential_pa, 245.0, 0.0);
    near(read.indicated_m_s, 20.0, 1e-9);
    let below = AirspeedReading::of(-5.0);
    near(below.differential_pa, -5.0, 0.0);
    near(below.indicated_m_s, 0.0, 0.0);
}

#[test]
fn a_seed_repeats_and_another_does_not() -> Result<(), SensorError> {
    let data = GnssData {
        horizontal_m: 1.0,
        velocity_m_s: 0.1,
        latency_s: 0.2,
        ..GNSS
    };
    let hash = |seed: u64, ticks: u32, north_m: f64| -> Result<u64, SensorError> {
        let mut gnss = Gnss::new(&data, home(47.0)?, PHYSICS_HZ, seed)?;
        for now in (0..ticks).filter_map(|tick| clock(tick).ok()) {
            gnss.step(&now, Vec3::new(north_m, 0.0, 0.0), Vec3::zero());
        }
        let mut hasher = StateHasher::new();
        gnss.hash_state(&mut hasher);
        Ok(hasher.finish())
    };
    assert_eq!(hash(1, 500, 0.0)?, hash(1, 500, 0.0)?);
    assert_ne!(hash(1, 500, 0.0)?, hash(2, 500, 0.0)?);
    assert_ne!(hash(1, 500, 0.0)?, hash(1, 501, 0.0)?);
    // Where it was counts too, once the fix is on its way and once it has come out.
    assert_ne!(hash(1, 1, 0.0)?, hash(1, 1, 5.0)?);
    assert_ne!(hash(1, 500, 0.0)?, hash(1, 500, 5.0)?);
    Ok(())
}

/// The name of the number that is refused.
fn refused<T>(made: Result<T, SensorError>) -> Option<&'static str> {
    made.err().map(|error| error.name)
}

/// A change to one number of `T`, with the name it is refused by.
type Bad<T> = (fn(&mut T), &'static str);

#[test]
fn a_receiver_that_the_model_does_not_hold_for_is_refused() {
    let table: [Bad<GnssData>; 10] = [
        (|own| own.rate_hz = 100, "rate"),
        (|own| own.rate_hz = 3, "rate"),
        (|own| own.latency_s = 2.1, "latency"),
        (|own| own.latency_s = -0.1, "latency"),
        (|own| own.horizontal_m = -1.0, "horizontal error"),
        (|own| own.vertical_m = f64::NAN, "vertical error"),
        (|own| own.correlation_s = 0.0, "correlation time"),
        (|own| own.velocity_m_s = -1.0, "velocity error"),
        (|own| own.dropout_share = 0.6, "dropout share"),
        (|own| own.dropout_s = 0.09, "dropout length"),
    ];
    for (change, name) in table {
        let mut data = GNSS;
        change(&mut data);
        assert_eq!(refused(data.check(PHYSICS_HZ)), Some(name), "{data:?}");
    }
    let edge = GnssData {
        rate_hz: 50,
        latency_s: 2.0,
        dropout_share: 0.5,
        ..GNSS
    };
    assert_eq!(refused(edge.check(PHYSICS_HZ)), None);
}

#[test]
fn an_origin_off_the_map_is_refused() {
    let place = |latitude_deg: f64, longitude_deg: f64, altitude_m: f64| {
        refused(Home::new(Geodetic {
            latitude_rad: latitude_deg.to_radians(),
            longitude_rad: longitude_deg.to_radians(),
            altitude_m,
        }))
    };
    assert_eq!(place(-88.0, 179.0, 9000.0), None);
    assert_eq!(place(-89.5, 0.0, 0.0), Some("latitude"));
    assert_eq!(place(0.0, 181.0, 0.0), Some("longitude"));
    assert_eq!(place(0.0, 0.0, -1001.0), Some("altitude"));
}

#[test]
fn a_gauge_that_the_model_does_not_hold_for_is_refused() {
    let table: [Bad<GaugeData>; 6] = [
        (|own| own.rate_hz = 7, "rate"),
        (|own| own.noise = -1.0, "noise"),
        (|own| own.drift = -1.0, "drift"),
        (|own| own.turn_on_bias = -1.0, "turn-on bias"),
        (|own| own.scale_error = 0.2, "scale error"),
        (|own| own.resolution = -1.0, "resolution"),
    ];
    for (change, name) in table {
        let mut gauge = CLEAN;
        change(&mut gauge);
        let barometer = BarometerData { gauge, ..BAROMETER };
        assert_eq!(refused(barometer.check(PHYSICS_HZ)), Some(name));
        let airspeed = AirspeedData { gauge, ..AIRSPEED };
        assert_eq!(refused(airspeed.check(PHYSICS_HZ)), Some(name));
    }
}

#[test]
fn an_opening_that_the_model_does_not_hold_for_is_refused() {
    let barometers: [Bad<BarometerData>; 2] = [
        (|own| own.airflow_error = 2.1, "airflow error"),
        (|own| own.downwash_error = -2.1, "downwash error"),
    ];
    for (change, name) in barometers {
        let mut data = BAROMETER;
        change(&mut data);
        assert_eq!(refused(Barometer::new(&data, PHYSICS_HZ, SEED)), Some(name));
    }
    let pitots: [Bad<AirspeedData>; 2] = [
        (|own| own.position_error = 3.0, "position error"),
        (|own| own.range_pa = 0.0, "range"),
    ];
    for (change, name) in pitots {
        let mut data = AIRSPEED;
        change(&mut data);
        assert_eq!(refused(Airspeed::new(&data, PHYSICS_HZ, SEED)), Some(name));
    }
}
