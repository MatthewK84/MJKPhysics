//! A rangefinder that looks down
//! ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)), Eq. (SNS-16).

use mjk_math::{Body, StateHash, StateHasher, Vec3};

use crate::error::{SensorError, check, check_size};
use crate::gauge::{Gauge, GaugeData};

/// A rangefinder.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RangefinderData {
    /// Its errors, in m.
    pub gauge: GaugeData,
    /// The shortest distance it reads, m.
    pub least_m: f64,
    /// The longest distance it reads, m.
    pub most_m: f64,
    /// Where it is, in the axes of the airframe file, m.
    pub offset_m: Vec3<Body>,
}

impl RangefinderData {
    /// Refuses what the model does not hold for at `physics_hz` steps a second.
    ///
    /// # Errors
    ///
    /// As [`GaugeData::check`], and for a longest distance that is not beyond the shortest.
    pub fn check(&self, physics_hz: u32) -> Result<(), SensorError> {
        self.gauge.check(physics_hz)?;
        check_size("shortest range", self.least_m)?;
        let beyond = self.most_m > self.least_m;
        check("longest range", self.most_m, beyond, "beyond the shortest")?;
        check("position", self.offset_m.norm(), true, "finite")
    }
}

/// A rangefinder.
#[derive(Clone, Debug, PartialEq)]
pub struct Rangefinder {
    gauge: Gauge,
    least_m: f64,
    most_m: f64,
    distance_m: Option<f64>,
}

impl Rangefinder {
    /// A rangefinder for `physics_hz` steps a second, with the random numbers of `seed`.
    ///
    /// # Errors
    ///
    /// As [`RangefinderData::check`].
    pub fn new(data: &RangefinderData, physics_hz: u32, seed: u64) -> Result<Self, SensorError> {
        data.check(physics_hz)?;
        Ok(Self {
            gauge: Gauge::new(&data.gauge, "rangefinder", physics_hz, seed)?,
            least_m: data.least_m,
            most_m: data.most_m,
            distance_m: None,
        })
    }

    /// Reads, if a reading is due at `tick`, the distance that `look` finds along its beam as far
    /// as it is told, Eq. (SNS-16).
    pub fn step(&mut self, tick: u64, look: impl FnOnce(f64) -> Option<f64>) {
        if !self.gauge.is_due(tick) {
            return;
        }
        let truth_m = look(self.most_m);
        let read_m = self.gauge.read(truth_m.unwrap_or_default());
        let readable = self.least_m..=self.most_m;
        self.distance_m = truth_m
            .map(|_| read_m)
            .filter(|read_m| readable.contains(read_m));
    }

    /// The last distance read, m; none if there was nothing in range, and before the first.
    #[must_use]
    pub const fn distance_m(&self) -> Option<f64> {
        self.distance_m
    }

    /// The readings so far.
    #[must_use]
    pub const fn samples(&self) -> u64 {
        self.gauge.samples()
    }
}

impl StateHash for Rangefinder {
    /// The errors that a later reading depends on, and the last reading.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.gauge.hash_state(hasher);
        self.distance_m.unwrap_or(-1.0).hash_state(hasher);
    }
}
