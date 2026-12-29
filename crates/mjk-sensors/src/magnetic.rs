//! A magnetometer in the earth's field
//! ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)), Eqs. (SNS-10) to (SNS-15).

mod coefficients;
mod earth;

use mjk_math::{Body, Mat3, StateHash, StateHasher, Vec3, Xoshiro256StarStar};

use crate::error::{SensorError, check, check_size};
use crate::gauge::{Gauge, GaugeData};
use crate::inertial::MAX_SMALL;

pub(crate) use earth::check_year;
pub use earth::field_t;

/// A magnetometer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagnetometerData {
    /// Readings a second, which must divide the physics rate.
    pub rate_hz: u32,
    /// The standard deviation of a reading's own error along each axis, T.
    pub noise_t: f64,
    /// The standard deviation of how far each axis's bias walks in a second, T/√s.
    pub drift_t: f64,
    /// The standard deviation along each axis of the field that the aircraft's own magnetized
    /// parts add, drawn at each start, T.
    pub hard_iron_t: f64,
    /// The standard deviation of each number by which its soft iron bends the field, drawn at
    /// each start.
    pub soft_iron: f64,
    /// The field that a current of one ampere from the battery adds, body axes, T/A.
    pub current_effect_t_a: Vec3<Body>,
    /// The largest field that it reads along an axis, T.
    pub range_t: f64,
    /// The step between two readings, T; none if zero.
    pub resolution_t: f64,
}

impl MagnetometerData {
    /// One of its axes, whose errors do not depend on the field.
    const fn axis(&self) -> GaugeData {
        GaugeData {
            rate_hz: self.rate_hz,
            noise: self.noise_t,
            drift: self.drift_t,
            turn_on_bias: self.hard_iron_t,
            scale_error: 0.0,
            resolution: self.resolution_t,
        }
    }

    /// Refuses what the model does not hold for at `physics_hz` steps a second.
    ///
    /// # Errors
    ///
    /// A [`SensorError`] for a number that is not finite or outside what the model accepts.
    pub fn check(&self, physics_hz: u32) -> Result<(), SensorError> {
        check_size("hard iron", self.hard_iron_t)?;
        self.axis().check(physics_hz)?;
        let small = (0.0..=MAX_SMALL).contains(&self.soft_iron);
        check("soft iron", self.soft_iron, small, "from 0 to 0.1")?;
        let effect = self.current_effect_t_a.norm();
        check("current effect", effect, true, "finite")?;
        check("range", self.range_t, self.range_t > 0.0, "positive")
    }
}

/// A magnetometer along the body's axes.
#[derive(Clone, Debug, PartialEq)]
pub struct Magnetometer {
    axes: [Gauge; 3],
    /// How the aircraft's soft iron bends the field.
    bent: Mat3<Body>,
    current_effect_t_a: Vec3<Body>,
    range_t: f64,
    reading_t: Vec3<Body>,
}

/// The matrix of Eq. (SNS-15), its six numbers of the standard deviation `size`.
fn bent(size: f64, making: &mut Xoshiro256StarStar) -> Mat3<Body> {
    let mut draw = || [(); 3].map(|()| size * making.next_gaussian());
    let ([x, y, z], [xy, xz, yz]) = (draw(), draw());
    Mat3::from_rows([[1.0 + x, xy, xz], [xy, 1.0 + y, yz], [xz, yz, 1.0 + z]])
}

impl Magnetometer {
    /// A magnetometer for `physics_hz` steps a second, with the random numbers of `seed`.
    ///
    /// # Errors
    ///
    /// As [`MagnetometerData::check`].
    pub fn new(data: &MagnetometerData, physics_hz: u32, seed: u64) -> Result<Self, SensorError> {
        data.check(physics_hz)?;
        let axis = |name: &str| Gauge::new(&data.axis(), name, physics_hz, seed);
        let mut making = Xoshiro256StarStar::named(seed, "magnetometer/making");
        Ok(Self {
            axes: [
                axis("magnetometer/x")?,
                axis("magnetometer/y")?,
                axis("magnetometer/z")?,
            ],
            bent: bent(data.soft_iron, &mut making),
            current_effect_t_a: data.current_effect_t_a,
            range_t: data.range_t,
            reading_t: Vec3::zero(),
        })
    }

    /// Reads the earth's `field_t`, body axes, if a reading is due at `tick`, while the battery
    /// gives `current_a`, Eq. (SNS-15).
    pub fn step(&mut self, tick: u64, field_t: Vec3<Body>, current_a: f64) {
        let there_t = self.bent * field_t + self.current_effect_t_a * current_a;
        let mut reading_t = self.reading_t.to_array();
        let axes = self.axes.iter_mut().zip(there_t.to_array());
        for (own, (axis, truth_t)) in reading_t.iter_mut().zip(axes) {
            if axis.is_due(tick) {
                *own = axis.read(truth_t).clamp(-self.range_t, self.range_t);
            }
        }
        self.reading_t = Vec3::from_array(reading_t);
    }

    /// The last reading, body axes, T; zero before the first.
    #[must_use]
    pub const fn reading_t(&self) -> Vec3<Body> {
        self.reading_t
    }

    /// The readings so far.
    #[must_use]
    pub const fn samples(&self) -> u64 {
        let [axis, ..] = &self.axes;
        axis.samples()
    }
}

impl StateHash for Magnetometer {
    /// The errors that a later reading depends on, and the last reading.
    fn hash_state(&self, hasher: &mut StateHasher) {
        for axis in &self.axes {
            axis.hash_state(hasher);
        }
        for row in self.bent.rows() {
            Vec3::<Body>::from_array(row).hash_state(hasher);
        }
        self.reading_t.hash_state(hasher);
    }
}
