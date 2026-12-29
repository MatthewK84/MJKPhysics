//! A sensor of one number, read at a rate of its own: what the barometer, the airspeed sensor and
//! the rangefinder have in common ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)).

use mjk_dynamics::Rate;
use mjk_math::{StateHash, StateHasher, Xoshiro256StarStar};

use crate::error::{SensorError, check, check_size};
use crate::inertial::{MAX_SMALL, quantized};
use crate::noise::{Noise, NoiseData};

/// The errors of a sensor of one number, whose unit is U.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GaugeData {
    /// Readings a second, which must divide the physics rate.
    pub rate_hz: u32,
    /// The standard deviation of a reading's own error, U.
    pub noise: f64,
    /// The standard deviation of how far the bias walks in a second, U/√s.
    pub drift: f64,
    /// The standard deviation of the bias drawn at each start, U.
    pub turn_on_bias: f64,
    /// The standard deviation of the scale error drawn at each start.
    pub scale_error: f64,
    /// The step between two readings, U; none if zero.
    pub resolution: f64,
}

impl GaugeData {
    /// Refuses what the model does not hold for at `physics_hz` steps a second.
    ///
    /// # Errors
    ///
    /// A [`SensorError`] for a number that is not finite or outside what the model accepts.
    pub fn check(&self, physics_hz: u32) -> Result<(), SensorError> {
        rate(physics_hz, self.rate_hz)?;
        check_size("noise", self.noise)?;
        check_size("drift", self.drift)?;
        check_size("turn-on bias", self.turn_on_bias)?;
        check(
            "scale error",
            self.scale_error,
            (0.0..=MAX_SMALL).contains(&self.scale_error),
            "from 0 to 0.1",
        )?;
        check_size("resolution", self.resolution)
    }
}

/// `rate_hz` within physics at `physics_hz`.
pub(crate) fn rate(physics_hz: u32, rate_hz: u32) -> Result<Rate, SensorError> {
    Rate::new(physics_hz, rate_hz).map_err(|_| SensorError {
        name: "rate",
        value: f64::from(rate_hz),
        need: "a whole divisor of the physics rate",
    })
}

/// A sensor of one number.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Gauge {
    rate: Rate,
    noise: Noise,
    bias: f64,
    scale: f64,
    resolution: f64,
    samples: u64,
}

impl Gauge {
    /// The sensor `name`, whose random numbers come from streams of `seed` with that name.
    pub(crate) fn new(
        data: &GaugeData,
        name: &str,
        physics_hz: u32,
        seed: u64,
    ) -> Result<Self, SensorError> {
        data.check(physics_hz)?;
        let dt_s = 1.0 / f64::from(data.rate_hz);
        let mut making = Xoshiro256StarStar::named(seed, &format!("{name}/making"));
        let noise = NoiseData {
            random_walk: data.noise * libm::sqrt(dt_s),
            bias_instability: 0.0,
            rate_random_walk: data.drift,
        };
        Ok(Self {
            rate: rate(physics_hz, data.rate_hz)?,
            noise: Noise::new(&noise, dt_s, Xoshiro256StarStar::named(seed, name))?,
            bias: data.turn_on_bias * making.next_gaussian(),
            scale: 1.0 + data.scale_error * making.next_gaussian(),
            resolution: data.resolution,
            samples: 0,
        })
    }

    /// True on the ticks with a new reading.
    pub(crate) fn is_due(&self, tick: u64) -> bool {
        self.rate.is_due(tick)
    }

    /// The next reading of `truth`, Eq. (SNS-5).
    pub(crate) fn read(&mut self, truth: f64) -> f64 {
        self.samples += 1;
        let value = self.scale * truth + self.bias + self.noise.step();
        quantized(value, self.resolution)
    }

    /// The readings so far.
    pub(crate) const fn samples(&self) -> u64 {
        self.samples
    }
}

impl StateHash for Gauge {
    /// Everything a later reading depends on.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.noise.hash_state(hasher);
        self.bias.hash_state(hasher);
        self.scale.hash_state(hasher);
    }
}
