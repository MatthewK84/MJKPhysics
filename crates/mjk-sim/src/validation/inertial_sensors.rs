//! The inertial sensor study of [#72](https://github.com/MatthewK84/MJKPhysics/issues/72): the
//! noise that the Allan deviation shows beside the noise that was configured.
//!
//! Two sensors lie still for a day. The Allan variance of what their three axes read is fitted
//! by Eq. (IMU-8), which gives back the three coefficients. Each kind of noise also has a day of
//! its own, on which its Allan deviation has to rise or fall with the slope that tells it apart.

mod report;

use mjk_math::{Body, Mat3, Vec3, Xoshiro256StarStar};
use mjk_sensors::SensorError;
use mjk_sensors::allan::Record;
use mjk_sensors::noise::{Noise, NoiseData, allan_shares};

use super::determinism::MASTER_SEED;

pub use report::{markdown, svg};

/// The time between samples, s.
const DT_S: f64 = 0.1;

/// The samples in a day.
const SAMPLES: u32 = 864_000;

/// How often the averaging time doubles from [`DT_S`]: to 27 minutes.
const DOUBLINGS: u32 = 14;

/// The coefficients of [`NoiseData`], in order.
const COEFFICIENTS: [&str; 3] = ["random walk N", "bias instability B", "rate random walk K"];

/// The largest relative errors that pass, for each coefficient: at least four times the scatter
/// between runs of other seeds. The last is known from few stretches of a day.
const LIMITS: [f64; 3] = [0.004, 0.05, 0.12];

/// The largest error of a slope that passes, also four times the scatter.
pub const SLOPE_LIMIT: f64 = 0.05;

/// A sensor of the study.
struct Subject {
    name: &'static str,
    /// The unit of its reading, and what N and K have in place of it.
    units: [&'static str; 3],
    noise: NoiseData,
}

/// An accelerometer and a gyro like those of a small autopilot.
const SUBJECTS: [Subject; 2] = [
    Subject {
        name: "Accelerometer",
        units: ["m/s²/√Hz", "m/s²", "m/s²/√s"],
        noise: NoiseData {
            random_walk: 1e-3,
            bias_instability: 3e-4,
            rate_random_walk: 4e-5,
        },
    },
    Subject {
        name: "Gyro",
        units: ["rad/s/√Hz", "rad/s", "rad/s/√s"],
        noise: NoiseData {
            random_walk: 5e-5,
            bias_instability: 2e-5,
            rate_random_walk: 3e-6,
        },
    },
];

/// A coefficient that was recovered.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoefficientRow {
    /// The sensor.
    pub sensor: &'static str,
    /// The coefficient.
    pub name: &'static str,
    /// Its unit.
    pub unit: &'static str,
    /// As configured.
    pub configured: f64,
    /// As the Allan variance gives it back.
    pub recovered: f64,
    /// The largest relative error that passes.
    pub limit: f64,
}

/// The slope of the Allan deviation of one kind of noise.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlopeRow {
    /// The noise.
    pub name: &'static str,
    /// The averaging times between which the slope is measured, s.
    pub between_s: [f64; 2],
    /// The slope it should have, in powers of ten for each power of ten.
    pub wanted: f64,
    /// The slope it has.
    pub found: f64,
}

/// A point of an Allan variance plot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    /// The averaging time, s.
    pub averaging_s: f64,
    /// The Allan variance.
    pub variance: f64,
    /// How many stretches the record has beyond the first.
    pub stretches: f64,
}

/// The Allan variance of a sensor.
#[derive(Clone, Debug, PartialEq)]
pub struct Curve {
    /// The sensor.
    pub sensor: &'static str,
    /// The noise it was given.
    pub noise: NoiseData,
    /// The mean of its three axes.
    pub points: Vec<Point>,
}

/// What the study found.
#[derive(Clone, Debug, PartialEq)]
pub struct InertialStudy {
    /// The Allan variance of both sensors.
    pub curves: Vec<Curve>,
    /// Every coefficient of both sensors.
    pub coefficients: Vec<CoefficientRow>,
    /// The slope of each kind of noise.
    pub slopes: Vec<SlopeRow>,
}

impl CoefficientRow {
    /// True if the coefficient was recovered within its limit.
    #[must_use]
    pub fn passed(&self) -> bool {
        (self.recovered / self.configured - 1.0).abs() <= self.limit
    }
}

impl SlopeRow {
    /// True if the slope is the one that the noise should have.
    #[must_use]
    pub fn passed(&self) -> bool {
        (self.found - self.wanted).abs() <= SLOPE_LIMIT
    }
}

/// The day of one axis with `noise`, from the random numbers called `name`.
fn day(noise: &NoiseData, seed: u64, name: &str) -> Result<Record, SensorError> {
    let mut source = Noise::new(noise, DT_S, Xoshiro256StarStar::named(seed, name))?;
    Ok(Record::new((0..SAMPLES).map(|_| source.step()), DT_S))
}

/// The mean Allan variance of `records` at each averaging time.
fn plot(records: &[Record]) -> Vec<Point> {
    let axes = records.iter().map(|_| 1.0).sum::<f64>();
    (0..=DOUBLINGS)
        .map(|doubling| {
            let averaged = 1_u32 << doubling;
            let variances = records
                .iter()
                .filter_map(|record| record.variance(averaged));
            Point {
                averaging_s: f64::from(averaged) * DT_S,
                variance: variances.sum::<f64>() / axes,
                stretches: f64::from(SAMPLES) / f64::from(averaged) - 1.0,
            }
        })
        .collect()
}

/// The coefficients that fit `points`, by least squares on the relative error of the variance.
/// `about` sets the scale of each, so that the equations are well balanced.
fn fitted(points: &[Point], about: &NoiseData) -> [f64; 3] {
    let scales = [
        about.random_walk,
        about.bias_instability,
        about.rate_random_walk,
    ];
    let mut normal = Mat3::<Body>::zero();
    let mut wanted = Vec3::<Body>::zero();
    for point in points {
        let shares = allan_shares(point.averaging_s);
        let [n, b, k]: [f64; 3] = core::array::from_fn(|index| {
            let share = shares.get(index).copied().unwrap_or_default();
            let scale = scales.get(index).copied().unwrap_or_default();
            share * scale * scale / point.variance
        });
        let row = Vec3::new(n, b, k);
        normal = normal + Mat3::outer(row, row) * point.stretches;
        wanted += row * point.stretches;
    }
    let squares = normal.inverse().unwrap_or(Mat3::zero()) * wanted;
    let [n, b, k] = squares.to_array().map(|square| libm::sqrt(square.max(0.0)));
    let [by_n, by_b, by_k] = scales;
    [n * by_n, b * by_b, k * by_k]
}

/// The Allan variance of a day of `subject`.
fn curve(subject: &Subject, seed: u64) -> Result<Curve, SensorError> {
    let day_of = |axis: &str| day(&subject.noise, seed, &format!("{}/{axis}", subject.name));
    Ok(Curve {
        sensor: subject.name,
        noise: subject.noise,
        points: plot(&[day_of("x")?, day_of("y")?, day_of("z")?]),
    })
}

/// The coefficients of `subject` that its `curve` gives back.
fn recovered(subject: &Subject, curve: &Curve) -> Vec<CoefficientRow> {
    let noise = &subject.noise;
    let configured = [
        noise.random_walk,
        noise.bias_instability,
        noise.rate_random_walk,
    ];
    COEFFICIENTS
        .into_iter()
        .zip(subject.units)
        .zip(configured)
        .zip(fitted(&curve.points, noise))
        .zip(LIMITS)
        .map(|((((name, unit), given), found), limit)| CoefficientRow {
            sensor: subject.name,
            name,
            unit,
            configured: given,
            recovered: found,
            limit,
        })
        .collect()
}

/// The slope of the Allan deviation between two averaging times: a straight line through the
/// logarithms.
fn slope(points: &[Point], [from_s, to_s]: [f64; 2]) -> f64 {
    let plotted: Vec<(f64, f64)> = points
        .iter()
        .filter(|point| (from_s..=to_s).contains(&point.averaging_s))
        .map(|point| {
            let deviation = 0.5 * libm::log(point.variance);
            (libm::log(point.averaging_s), deviation)
        })
        .collect();
    let count: f64 = plotted.iter().map(|_| 1.0).sum();
    let middle = plotted.iter().map(|(x, _)| x).sum::<f64>() / count;
    let (rise, run) = plotted.iter().fold((0.0, 0.0), |(rise, run), (x, y)| {
        // The offsets from the middle add up to nothing, so one is enough in each product.
        (rise + (x - middle) * y, run + (x - middle) * x)
    });
    rise / run
}

/// The slope of each kind of noise on its own.
fn slopes(seed: u64) -> Result<Vec<SlopeRow>, SensorError> {
    let none = NoiseData::default();
    let kinds = [
        (
            "White noise",
            NoiseData {
                random_walk: 1.0,
                ..none
            },
            [0.1, 100.0],
            -0.5,
        ),
        (
            "Bias instability",
            NoiseData {
                bias_instability: 1.0,
                ..none
            },
            [1.0, 1000.0],
            0.0,
        ),
        (
            "Rate random walk",
            NoiseData {
                rate_random_walk: 1.0,
                ..none
            },
            [1.0, 1000.0],
            0.5,
        ),
    ];
    kinds
        .into_iter()
        .map(|(name, noise, between_s, wanted)| {
            let points = plot(&[day(&noise, seed, name)?]);
            Ok(SlopeRow {
                name,
                between_s,
                wanted,
                found: slope(&points, between_s),
            })
        })
        .collect()
}

/// True if every coefficient and every slope is within its limit.
#[must_use]
pub fn passed(study: &InertialStudy) -> bool {
    study.coefficients.iter().all(CoefficientRow::passed)
        && study.slopes.iter().all(SlopeRow::passed)
}

/// The study with the random numbers of `seed`.
///
/// # Errors
///
/// Only if the sensors refused the study's own numbers, which a test rules out.
pub fn study_with(seed: u64) -> Result<InertialStudy, SensorError> {
    let mut curves = Vec::new();
    let mut coefficients = Vec::new();
    for subject in &SUBJECTS {
        let found = curve(subject, seed)?;
        coefficients.extend(recovered(subject, &found));
        curves.push(found);
    }
    Ok(InertialStudy {
        curves,
        coefficients,
        slopes: slopes(seed)?,
    })
}

/// The study that the book has.
///
/// # Errors
///
/// As [`study_with`].
pub fn inertial_study() -> Result<InertialStudy, SensorError> {
    study_with(MASTER_SEED)
}
