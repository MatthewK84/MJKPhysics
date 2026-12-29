//! The accelerometer and the gyro, Eqs. (IMU-1) to (IMU-3) and (IMU-10) to (IMU-11).
//!
//! An accelerometer measures specific force: what pushes the vehicle other than gravity, for each
//! kilogram. It reads zero in free fall and 1 g upward at rest on the ground.

use mjk_math::{Body, Mat3, Rotation, StateHash, StateHasher, Vec3, World, Xoshiro256StarStar};

use crate::error::{SensorError, check, check_size};
use crate::filter::LowPass;
use crate::noise::{Noise, NoiseData};

/// The largest standard deviation of a scale error that is accepted, and of a misalignment in
/// radians. Eq. (IMU-3) holds for small angles.
pub const MAX_SMALL: f64 = 0.1;

/// The specific force at a point that accelerates by `acceleration_w` where gravity is
/// `gravity_w`, m/s², Eq. (IMU-1).
#[must_use]
pub fn specific_force(
    attitude: Rotation<World, Body>,
    acceleration_w: Vec3<World>,
    gravity_w: Vec3<World>,
) -> Vec3<Body> {
    attitude.inverse().rotate(acceleration_w - gravity_w)
}

/// What an inertial sensor feels of the vehicle's motion.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Motion {
    /// The specific force at the center of mass, m/s².
    pub specific_force_m_s2: Vec3<Body>,
    /// The angular rate, rad/s.
    pub rate_rad_s: Vec3<Body>,
    /// The angular acceleration, rad/s².
    pub acceleration_rad_s2: Vec3<Body>,
}

impl Motion {
    /// The specific force `offset_m` from the center of mass, m/s², Eq. (IMU-2).
    #[must_use]
    pub fn specific_force_at(&self, offset_m: Vec3<Body>) -> Vec3<Body> {
        let inward = self.rate_rad_s.cross(self.rate_rad_s.cross(offset_m));
        self.specific_force_m_s2 + self.acceleration_rad_s2.cross(offset_m) + inward
    }
}

/// What is wrong with a sensor of three axes. The unit U is that of its reading: m/s² or rad/s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TriadData {
    /// The errors that change with time.
    pub noise: NoiseData,
    /// The standard deviation of the bias that each start of the sensor draws anew, U.
    pub turn_on_bias: f64,
    /// The standard deviation of each axis's scale error, as a share of the reading.
    pub scale_error: f64,
    /// The standard deviation of the angle by which each axis leans to each other one, rad.
    pub misalignment_rad: f64,
    /// The largest reading, U.
    pub range: f64,
    /// The step between two readings, U; zero for none.
    pub resolution: f64,
    /// Where the filter ahead of the sampling has lost half the power, Hz.
    pub bandwidth_hz: f64,
}

impl TriadData {
    /// Refuses what the model does not hold for at `rate_hz` physics steps a second.
    ///
    /// # Errors
    ///
    /// A [`SensorError`] for a number that is not finite or outside what the model accepts.
    pub fn check(&self, rate_hz: f64) -> Result<(), SensorError> {
        let small = "from 0 to 0.1";
        let is_small = |value: f64| (0.0..=MAX_SMALL).contains(&value);
        self.noise.check()?;
        check_size("turn-on bias", self.turn_on_bias)?;
        check(
            "scale error",
            self.scale_error,
            is_small(self.scale_error),
            small,
        )?;
        let angle = self.misalignment_rad;
        check("misalignment", angle, is_small(angle), small)?;
        check("range", self.range, self.range > 0.0, "positive")?;
        check_size("resolution", self.resolution)?;
        let bandwidth = self.bandwidth_hz;
        let passes = bandwidth > 0.0 && 2.0 * bandwidth < rate_hz;
        check(
            "bandwidth",
            bandwidth,
            passes,
            "positive, and below half the physics rate",
        )
    }
}

/// A reading of three axes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TriadReading {
    /// The reading, U.
    pub value: Vec3<Body>,
    /// True if an axis is at the end of its range: the reading is then not to be trusted.
    pub saturated: bool,
}

/// The names of a triad's random streams.
struct Streams {
    making: &'static str,
    axes: [&'static str; 3],
}

/// A sensor of three axes.
#[derive(Clone, Debug, PartialEq)]
pub struct Triad {
    /// Scale and misalignment, Eq. (IMU-3).
    response: Mat3<Body>,
    bias: Vec3<Body>,
    noise: [Noise; 3],
    filters: [LowPass; 3],
    range: f64,
    resolution: f64,
    reading: TriadReading,
}

impl Triad {
    fn new(
        data: &TriadData,
        streams: &Streams,
        physics_hz: u32,
        seed: u64,
    ) -> Result<Self, SensorError> {
        let rate_hz = f64::from(physics_hz);
        data.check(rate_hz)?;
        let mut making = Xoshiro256StarStar::named(seed, streams.making);
        let mut drawn = |sigma: f64| sigma * making.next_gaussian();
        let bias = Vec3::from_array([data.turn_on_bias; 3].map(&mut drawn));
        let [x, y, z] = [data.scale_error; 3]
            .map(&mut drawn)
            .map(|error| 1.0 + error);
        let [xy, xz, yx, yz, zx, zy] = [data.misalignment_rad; 6].map(&mut drawn);
        let of = |name| {
            Noise::new(
                &data.noise,
                1.0 / rate_hz,
                Xoshiro256StarStar::named(seed, name),
            )
        };
        let [first, second, third] = streams.axes;
        Ok(Self {
            response: Mat3::from_rows([[x, xy, xz], [yx, y, yz], [zx, zy, z]]),
            bias,
            noise: [of(first)?, of(second)?, of(third)?],
            filters: [LowPass::new(data.bandwidth_hz, rate_hz); 3],
            range: data.range,
            resolution: data.resolution,
            reading: TriadReading::default(),
        })
    }

    /// Feels `truth` for one physics step.
    fn step(&mut self, truth: Vec3<Body>) {
        // Eq. (IMU-3).
        let mut values = (self.response * truth + self.bias).to_array();
        let mut saturated = false;
        for ((value, noise), filter) in values
            .iter_mut()
            .zip(&mut self.noise)
            .zip(&mut self.filters)
        {
            // Eq. (IMU-10).
            let passed = filter.step(*value + noise.step());
            saturated |= passed.abs() >= self.range;
            *value = quantized(passed, self.resolution).clamp(-self.range, self.range);
        }
        self.reading = TriadReading {
            value: Vec3::from_array(values),
            saturated,
        };
    }

    /// The errors that do not change with the motion: the bias now, U.
    #[must_use]
    pub fn bias(&self) -> Vec3<Body> {
        let [x, y, z] = &self.noise;
        self.bias + Vec3::from_array([x, y, z].map(Noise::drift))
    }
}

/// The multiple of `resolution` nearest to `value`, Eq. (IMU-11); `value` itself if that is zero.
pub(crate) fn quantized(value: f64, resolution: f64) -> f64 {
    if resolution > 0.0 {
        libm::round(value / resolution) * resolution
    } else {
        value
    }
}

impl StateHash for Triad {
    /// Everything a later reading depends on.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.response.hash_state(hasher);
        self.bias.hash_state(hasher);
        self.noise.hash_state(hasher);
        self.filters.hash_state(hasher);
    }
}

/// An inertial measurement unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuData {
    /// The accelerometer, in m/s².
    pub accelerometer: TriadData,
    /// The gyro, in rad/s.
    pub gyro: TriadData,
    /// Where the accelerometer is, from the center of mass, m.
    pub offset_m: Vec3<Body>,
}

/// What an inertial measurement unit reads.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuReading {
    /// The specific force, m/s².
    pub accelerometer: TriadReading,
    /// The angular rate, rad/s.
    pub gyro: TriadReading,
}

/// An accelerometer and a gyro whose axes are the body's.
#[derive(Clone, Debug, PartialEq)]
pub struct Imu {
    accelerometer: Triad,
    gyro: Triad,
    offset_m: Vec3<Body>,
}

impl Imu {
    /// The unit of `data` in a run of `seed`, for `physics_hz` steps a second.
    ///
    /// # Errors
    ///
    /// A [`SensorError`] for a number that is not finite or outside what the model accepts.
    pub fn new(data: &ImuData, physics_hz: u32, seed: u64) -> Result<Self, SensorError> {
        let accelerometer = Streams {
            making: "accelerometer/making",
            axes: ["accelerometer/x", "accelerometer/y", "accelerometer/z"],
        };
        let gyro = Streams {
            making: "gyro/making",
            axes: ["gyro/x", "gyro/y", "gyro/z"],
        };
        let far = data.offset_m.norm();
        check("offset", far, true, "finite")?;
        Ok(Self {
            accelerometer: Triad::new(&data.accelerometer, &accelerometer, physics_hz, seed)?,
            gyro: Triad::new(&data.gyro, &gyro, physics_hz, seed)?,
            offset_m: data.offset_m,
        })
    }

    /// Feels `motion` for one physics step.
    pub fn step(&mut self, motion: &Motion) {
        let force = motion.specific_force_at(self.offset_m);
        self.accelerometer.step(force);
        self.gyro.step(motion.rate_rad_s);
    }

    /// What it reads after the last step; zeros before the first.
    #[must_use]
    pub const fn reading(&self) -> ImuReading {
        ImuReading {
            accelerometer: self.accelerometer.reading,
            gyro: self.gyro.reading,
        }
    }

    /// The accelerometer.
    #[must_use]
    pub const fn accelerometer(&self) -> &Triad {
        &self.accelerometer
    }

    /// The gyro.
    #[must_use]
    pub const fn gyro(&self) -> &Triad {
        &self.gyro
    }
}

impl StateHash for Imu {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.accelerometer.hash_state(hasher);
        self.gyro.hash_state(hasher);
    }
}
