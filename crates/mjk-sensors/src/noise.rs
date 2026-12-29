//! The errors of an inertial sensor that change with time, Eqs. (IMU-4) to (IMU-8): white noise,
//! bias instability and rate random walk.
//!
//! Each is given by the coefficient that a plot of the Allan deviation shows, and
//! [`NoiseData::allan_deviation`] is that plot.

use core::f64::consts::{LN_2, LN_10, PI};

use mjk_math::{StateHash, StateHasher, Xoshiro256StarStar};

use crate::error::{SensorError, check, check_size};

/// How many processes add up to the bias instability.
const PROCESSES: usize = 6;

/// How long each process remembers, s: one for each factor of ten, Eq. (IMU-7). Together their
/// Allan deviation is level within 3 % from 1 s to 3000 s.
const MEMORIES_S: [f64; PROCESSES] = [0.1, 1.0, 10.0, 100.0, 1e3, 1e4];

/// How strong each noise is. The unit U is that of the sensor's reading: m/s² or rad/s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NoiseData {
    /// The angle or velocity random walk N, U/√Hz: the Allan deviation that white noise has at
    /// 1 s. A datasheet's noise density counts positive frequencies only and is √2 times this.
    pub random_walk: f64,
    /// The bias instability B, U: the level part of the Allan deviation is at 0.664 B.
    pub bias_instability: f64,
    /// The rate random walk K, U/√s: the Allan deviation it has at 3 s.
    pub rate_random_walk: f64,
}

impl NoiseData {
    /// The Allan deviation when averaging for `averaging_s`, Eq. (IMU-8), with a level part that
    /// has no ends.
    #[must_use]
    pub fn allan_deviation(&self, averaging_s: f64) -> f64 {
        let shares = allan_shares(averaging_s);
        let sizes = [
            self.random_walk,
            self.bias_instability,
            self.rate_random_walk,
        ];
        let sum = |total: f64, (share, size): (f64, f64)| total + share * size * size;
        libm::sqrt(shares.into_iter().zip(sizes).fold(0.0, sum))
    }

    /// Refuses a coefficient that is negative or not finite.
    pub(crate) fn check(&self) -> Result<(), SensorError> {
        check_size("random walk", self.random_walk)?;
        check_size("bias instability", self.bias_instability)?;
        check_size("rate random walk", self.rate_random_walk)
    }
}

/// What N², B² and K² are multiplied by in the Allan variance at `averaging_s`, Eq. (IMU-8).
#[must_use]
pub fn allan_shares(averaging_s: f64) -> [f64; 3] {
    [1.0 / averaging_s, 2.0 * LN_2 / PI, averaging_s / 3.0]
}

/// A first-order Gauss–Markov process, Eq. (IMU-6), stepped exactly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Process {
    value: f64,
    kept: f64,
    added: f64,
}

impl Process {
    /// A process of standard deviation `sigma` that remembers for `memory_s`, started from
    /// `draw` as if it had always been there.
    pub(crate) fn started(sigma: f64, memory_s: f64, dt_s: f64, draw: f64) -> Self {
        Self {
            value: sigma * draw,
            kept: libm::exp(-dt_s / memory_s),
            // `expm1` keeps the digits that 1 − e^(−2Δt/T) loses for a long memory.
            added: sigma * libm::sqrt(-libm::expm1(-2.0 * dt_s / memory_s)),
        }
    }

    pub(crate) fn step(&mut self, draw: f64) {
        self.value = self.kept * self.value + self.added * draw;
    }

    pub(crate) const fn value(&self) -> f64 {
        self.value
    }
}

/// The noise of one axis.
#[derive(Clone, Debug, PartialEq)]
pub struct Noise {
    stream: Xoshiro256StarStar,
    white: f64,
    flicker: [Process; PROCESSES],
    walk_step: f64,
    walk: f64,
}

impl Noise {
    /// The noise of `data`, sampled every `dt_s`, from the random numbers of `stream`. The bias
    /// instability starts as if it had always been there, and the random walk at zero.
    ///
    /// # Errors
    ///
    /// A [`SensorError`] for a coefficient that is negative or not finite, or a time between
    /// samples that is not positive.
    pub fn new(
        data: &NoiseData,
        dt_s: f64,
        mut stream: Xoshiro256StarStar,
    ) -> Result<Self, SensorError> {
        data.check()?;
        check("time between samples", dt_s, dt_s > 0.0, "positive")?;
        // Eq. (IMU-7).
        let sigma = data.bias_instability * libm::sqrt(LN_10 / PI);
        let started = |memory_s| Process::started(sigma, memory_s, dt_s, stream.next_gaussian());
        Ok(Self {
            flicker: MEMORIES_S.map(started),
            stream,
            white: data.random_walk / libm::sqrt(dt_s),
            walk_step: data.rate_random_walk * libm::sqrt(dt_s),
            walk: 0.0,
        })
    }

    /// The part of the noise that changes slowly: the bias instability and the random walk.
    #[must_use]
    pub fn drift(&self) -> f64 {
        let sum = |total: f64, process: &Process| total + process.value;
        self.flicker.iter().fold(self.walk, sum)
    }

    /// The noise of the next sample.
    pub fn step(&mut self) -> f64 {
        // Eqs. (IMU-4) to (IMU-6).
        let white = self.white * self.stream.next_gaussian();
        for process in &mut self.flicker {
            process.step(self.stream.next_gaussian());
        }
        self.walk += self.walk_step * self.stream.next_gaussian();
        white + self.drift()
    }
}

impl StateHash for Noise {
    /// The random stream and what drifts.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.stream.hash_state(hasher);
        for process in &self.flicker {
            process.value.hash_state(hasher);
        }
        self.walk.hash_state(hasher);
    }
}
