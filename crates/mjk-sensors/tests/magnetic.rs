//! The magnetometer and the rangefinder
//! ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)): the earth's field against NOAA's
//! published values, and every error against what it is configured to be.

use mjk_math::{Body, Mat3, StateHash, StateHasher, Vec3, Xoshiro256StarStar};
use mjk_sensors::SensorError;
use mjk_sensors::gauge::GaugeData;
use mjk_sensors::gnss::{Geodetic, Home};
use mjk_sensors::magnetic::{Magnetometer, MagnetometerData, field_t};
use mjk_sensors::noise::{Noise, NoiseData};
use mjk_sensors::rangefinder::{Rangefinder, RangefinderData};

const PHYSICS_HZ: u32 = 1000;
const SEED: u64 = 73;

/// Every ninth of the 100 test values in NOAA's file `WMM2025_TestValues.txt`: the year, the height
/// above the ellipsoid in km, the latitude and longitude in degrees, and the field north, east and
/// down in nT, to three decimals.
const PUBLISHED: [[f64; 7]; 12] = [
    [2025.0, 28.0, 89.0, -121.0, -255.389, -1482.461, 56194.289],
    [2025.0, 18.0, 0.0, 21.0, 29274.812, 659.8, -14316.723],
    [2025.5, 44.0, 33.0, -118.0, 23235.836, 4558.379, 37727.716],
    [2026.0, 82.0, -64.0, 87.0, 2007.075, -13829.363, -53663.514],
    [2026.5, 12.0, -79.0, 115.0, -9613.65, -8785.714, -58104.307],
    [2027.0, 44.0, -43.0, -111.0, 20471.522, 9245.506, -29347.557],
    [2027.5, 60.0, 27.0, 65.0, 33062.159, 1068.555, 30667.426],
    [2028.0, 86.0, -85.0, -79.0, 12713.115, 11085.481, -46988.258],
    [2028.5, 39.0, -65.0, -88.0, 17946.906, 10131.663, -35982.873],
    [2029.0, 95.0, -70.0, 42.0, 10426.25, -14920.796, -38237.047],
    [2029.5, 31.0, 13.0, -132.0, 27795.621, 4421.061, 17187.984],
    [2029.5, 77.0, -18.0, 138.0, 31751.498, 2472.258, -34817.395],
];

const COMPASS: MagnetometerData = MagnetometerData {
    rate_hz: PHYSICS_HZ,
    noise_t: 0.0,
    drift_t: 0.0,
    hard_iron_t: 0.0,
    soft_iron: 0.0,
    current_effect_t_a: Vec3::zero(),
    range_t: 1.6e-3,
    resolution_t: 0.0,
};

/// A field like that in Switzerland, T.
const FIELD: Vec3<Body> = Vec3::new(2.1e-5, 1.2e-6, 4.3e-5);

const RANGE: RangefinderData = RangefinderData {
    gauge: GaugeData {
        rate_hz: PHYSICS_HZ,
        noise: 0.0,
        drift: 0.0,
        turn_on_bias: 0.0,
        scale_error: 0.0,
        resolution: 0.0,
    },
    least_m: 0.2,
    most_m: 12.0,
    offset_m: Vec3::zero(),
};

fn near(found: f64, expected: f64, within: f64) {
    assert!(
        (found - expected).abs() <= within,
        "{found} is not within {within} of {expected}"
    );
}

fn read(data: &MagnetometerData, seed: u64, current_a: f64) -> Result<Vec3<Body>, SensorError> {
    let mut compass = Magnetometer::new(data, PHYSICS_HZ, seed)?;
    compass.step(0, FIELD, current_a);
    Ok(compass.reading_t())
}

fn hash(own: &impl StateHash) -> u64 {
    let mut hasher = StateHasher::new();
    own.hash_state(&mut hasher);
    hasher.finish()
}

#[test]
fn the_earths_field_is_the_published_one() -> Result<(), SensorError> {
    for [year, height_km, latitude, longitude, north, east, down] in PUBLISHED {
        let place = Geodetic {
            latitude_rad: latitude.to_radians(),
            longitude_rad: longitude.to_radians(),
            altitude_m: height_km * 1000.0,
        };
        let found = field_t(&place, year)? * 1e9;
        for (own, printed) in found.to_array().into_iter().zip([north, east, down]) {
            near(own, printed, 1.5e-3);
        }
    }
    Ok(())
}

#[test]
fn a_year_outside_the_model_is_refused() -> Result<(), SensorError> {
    let home = Home::new(Geodetic::default())?;
    near(home.year(), 2027.5, 0.0);
    for year in [2025.0, 2030.0] {
        near(home.dated(year)?.year(), year, 0.0);
    }
    for year in [2024.99, 2030.01, f64::NAN] {
        assert!(home.dated(year).is_err_and(|error| error.name == "year"));
        assert!(field_t(&home.place(), year).is_err());
    }
    Ok(())
}

#[test]
fn a_perfect_compass_reads_the_field() -> Result<(), SensorError> {
    near((read(&COMPASS, SEED, 30.0)? - FIELD).norm(), 0.0, 0.0);
    // Beyond its range it reads that, and in between whole steps.
    let short = MagnetometerData {
        range_t: 2e-5,
        ..COMPASS
    };
    let cut = Vec3::new(2e-5, FIELD.y, 2e-5);
    near((read(&short, SEED, 0.0)? - cut).norm(), 0.0, 0.0);
    let coarse = MagnetometerData {
        resolution_t: 1e-6,
        ..COMPASS
    };
    let rounded = Vec3::new(2.1e-5, 1e-6, 4.3e-5);
    near((read(&coarse, SEED, 0.0)? - rounded).norm(), 0.0, 1e-18);
    Ok(())
}

#[test]
fn a_current_adds_its_field() -> Result<(), SensorError> {
    let wired = MagnetometerData {
        current_effect_t_a: Vec3::new(1e-7, -2e-7, 3e-7),
        ..COMPASS
    };
    let added = read(&wired, SEED, 20.0)? - FIELD;
    near((added - Vec3::new(2e-6, -4e-6, 6e-6)).norm(), 0.0, 1e-18);
    Ok(())
}

#[test]
fn a_compass_reads_at_its_rate() -> Result<(), SensorError> {
    let slow = MagnetometerData {
        rate_hz: 100,
        ..COMPASS
    };
    let mut compass = Magnetometer::new(&slow, PHYSICS_HZ, SEED)?;
    for tick in 0..30 {
        compass.step(
            tick,
            FIELD * f64::from(u32::try_from(tick).unwrap_or(0)),
            0.0,
        );
        let last = f64::from(u32::try_from(tick / 10 * 10).unwrap_or(0));
        near((compass.reading_t() - FIELD * last).norm(), 0.0, 0.0);
    }
    Ok(())
}

#[test]
fn iron_is_drawn_from_its_streams() -> Result<(), SensorError> {
    let iron = MagnetometerData {
        noise_t: 2e-7,
        drift_t: 1e-7,
        hard_iron_t: 3e-6,
        soft_iron: 0.03,
        ..COMPASS
    };
    let mut making = Xoshiro256StarStar::named(SEED, "magnetometer/making");
    let mut draw = || [(); 3].map(|()| 0.03 * making.next_gaussian());
    let ([x, y, z], [xy, xz, yz]) = (draw(), draw());
    let bent = Mat3::<Body>::from_rows([[1.0 + x, xy, xz], [xy, 1.0 + y, yz], [xz, yz, 1.0 + z]]);
    let noise = NoiseData {
        random_walk: 2e-7 * libm::sqrt(1e-3),
        bias_instability: 0.0,
        rate_random_walk: 1e-7,
    };
    let mut own = [0.0; 3];
    for (value, axis) in own.iter_mut().zip(["x", "y", "z"]) {
        let named =
            |kind: &str| Xoshiro256StarStar::named(SEED, &format!("magnetometer/{axis}{kind}"));
        let hard_t = 3e-6 * named("/making").next_gaussian();
        *value = hard_t + Noise::new(&noise, 1e-3, named(""))?.step();
    }
    let expected = bent * FIELD + Vec3::from_array(own);
    near((read(&iron, SEED, 0.0)? - expected).norm(), 0.0, 1e-18);
    Ok(())
}

/// The root of the mean square of `values`.
fn size(values: &[f64]) -> f64 {
    let count = values.iter().map(|_| 1.0).sum::<f64>();
    let squares: f64 = values.iter().map(|value| value * value).sum();
    libm::sqrt(squares / count)
}

#[test]
fn a_compasss_errors_have_their_size() -> Result<(), SensorError> {
    let noisy = MagnetometerData {
        noise_t: 2e-7,
        ..COMPASS
    };
    let mut compass = Magnetometer::new(&noisy, PHYSICS_HZ, SEED)?;
    let mut off = Vec::new();
    for tick in 0..20_000 {
        compass.step(tick, FIELD, 0.0);
        off.extend((compass.reading_t() - FIELD).to_array());
    }
    near(size(&off) / 2e-7, 1.0, 0.01);
    assert_eq!(compass.samples(), 20_000);
    let hard = MagnetometerData {
        hard_iron_t: 3e-6,
        ..COMPASS
    };
    let soft = MagnetometerData {
        soft_iron: 0.03,
        ..COMPASS
    };
    let mut hards = Vec::new();
    let mut softs = Vec::new();
    for seed in 0..4000 {
        hards.extend((read(&hard, seed, 0.0)? - FIELD).to_array());
        softs.extend((read(&soft, seed, 0.0)? - FIELD).to_array());
    }
    near(size(&hards) / 3e-6, 1.0, 0.02);
    // Each axis takes three numbers, one for each part of the field.
    near(size(&softs) / (0.03 * FIELD.norm()), 1.0, 0.02);
    Ok(())
}

#[test]
fn a_compasss_fingerprint_holds_its_iron_and_its_reading() -> Result<(), SensorError> {
    let hard = MagnetometerData {
        hard_iron_t: 1e-6,
        ..COMPASS
    };
    let soft = MagnetometerData {
        soft_iron: 0.01,
        ..COMPASS
    };
    for data in [hard, soft] {
        let of = |seed: u64| Magnetometer::new(&data, PHYSICS_HZ, seed);
        assert_eq!(hash(&of(1)?), hash(&of(1)?));
        assert_ne!(hash(&of(1)?), hash(&of(2)?));
    }
    let mut compass = Magnetometer::new(&COMPASS, PHYSICS_HZ, SEED)?;
    compass.step(0, FIELD, 0.0);
    let before = hash(&compass);
    compass.step(1, FIELD * 2.0, 0.0);
    assert_ne!(before, hash(&compass));
    Ok(())
}

/// What a rangefinder reads of something `truth_m` away.
fn range(data: &RangefinderData, truth_m: f64) -> Result<Option<f64>, SensorError> {
    let mut finder = Rangefinder::new(data, PHYSICS_HZ, SEED)?;
    finder.step(0, |far_m| Some(truth_m).filter(|at_m| *at_m <= far_m));
    Ok(finder.distance_m())
}

#[test]
fn a_rangefinder_reads_between_its_limits() -> Result<(), SensorError> {
    for truth_m in [0.2, 3.7, 12.0] {
        assert_eq!(range(&RANGE, truth_m)?, Some(truth_m));
    }
    for truth_m in [0.0, 0.19, 12.01] {
        assert_eq!(range(&RANGE, truth_m)?, None);
    }
    Ok(())
}

#[test]
fn a_rangefinder_reads_at_its_rate_and_forgets_what_is_gone() -> Result<(), SensorError> {
    let slow = RangefinderData {
        gauge: GaugeData {
            rate_hz: 50,
            ..RANGE.gauge
        },
        ..RANGE
    };
    let mut finder = Rangefinder::new(&slow, PHYSICS_HZ, SEED)?;
    assert_eq!(finder.distance_m(), None);
    finder.step(0, |_| Some(5.0));
    let near_hash = hash(&finder);
    for tick in 1..20 {
        finder.step(tick, |_| Some(9.0));
        assert_eq!(finder.distance_m(), Some(5.0));
    }
    assert_eq!(finder.samples(), 1);
    finder.step(20, |_| None);
    assert_eq!(finder.distance_m(), None);
    assert_eq!(finder.samples(), 2);
    assert_ne!(near_hash, hash(&finder));
    Ok(())
}

/// Nothing in range is not the same state as any distance, with the same errors to come.
#[test]
fn nothing_in_range_has_a_fingerprint_of_its_own() -> Result<(), SensorError> {
    let after = |truth_m: Option<f64>| -> Result<u64, SensorError> {
        let mut finder = Rangefinder::new(&RANGE, PHYSICS_HZ, SEED)?;
        finder.step(0, |_| truth_m);
        assert_eq!(finder.distance_m(), truth_m);
        Ok(hash(&finder))
    };
    let nothing = after(None)?;
    assert_eq!(after(None)?, nothing);
    assert_ne!(after(Some(1.0))?, nothing);
    Ok(())
}

#[test]
fn a_rangefinders_errors_are_its_gauges() -> Result<(), SensorError> {
    let noisy = RangefinderData {
        gauge: GaugeData {
            noise: 0.02,
            ..RANGE.gauge
        },
        ..RANGE
    };
    let mut finder = Rangefinder::new(&noisy, PHYSICS_HZ, SEED)?;
    let start = hash(&finder);
    let mut off = Vec::new();
    for tick in 0..20_000 {
        // Now and then there is nothing: that does not change the errors after it.
        finder.step(tick, |_| (tick % 7 != 3).then_some(5.0));
        off.extend(finder.distance_m().map(|read_m| read_m - 5.0));
    }
    assert_eq!(off.len(), 17_143);
    near(size(&off) / 0.02, 1.0, 0.02);
    assert_ne!(start, hash(&finder));
    Ok(())
}

/// A change to a sensor's numbers, and the name of the one that is refused.
type Case<T> = (fn(&mut T), &'static str);

#[test]
fn unusable_numbers_of_a_compass_are_refused_by_name() {
    let compass = |edit: fn(&mut MagnetometerData)| {
        let mut data = COMPASS;
        edit(&mut data);
        Magnetometer::new(&data, PHYSICS_HZ, SEED).map_err(|error| error.name)
    };
    let cases: [Case<MagnetometerData>; 8] = [
        (|own| own.rate_hz = 7, "rate"),
        (|own| own.noise_t = -1.0, "noise"),
        (|own| own.hard_iron_t = -1.0, "hard iron"),
        (|own| own.soft_iron = 0.11, "soft iron"),
        (|own| own.soft_iron = -0.01, "soft iron"),
        (|own| own.current_effect_t_a.y = f64::NAN, "current effect"),
        (|own| own.range_t = 0.0, "range"),
        (|own| own.resolution_t = f64::INFINITY, "resolution"),
    ];
    for (edit, name) in cases {
        assert_eq!(compass(edit).err(), Some(name));
    }
}

#[test]
fn unusable_numbers_of_a_rangefinder_are_refused_by_name() {
    let finder = |edit: fn(&mut RangefinderData)| {
        let mut data = RANGE;
        edit(&mut data);
        Rangefinder::new(&data, PHYSICS_HZ, SEED).map_err(|error| error.name)
    };
    let cases: [Case<RangefinderData>; 5] = [
        (|own| own.gauge.rate_hz = 0, "rate"),
        (|own| own.least_m = -0.1, "shortest range"),
        (|own| own.most_m = 0.2, "longest range"),
        (|own| own.most_m = f64::INFINITY, "longest range"),
        (|own| own.offset_m.x = f64::INFINITY, "position"),
    ];
    for (edit, name) in cases {
        assert_eq!(finder(edit).err(), Some(name));
    }
}
