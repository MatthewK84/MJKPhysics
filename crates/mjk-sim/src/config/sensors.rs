//! The `[sensors]` table of an airframe
//! ([#72](https://github.com/MatthewK84/MJKPhysics/issues/72),
//! [#73](https://github.com/MatthewK84/MJKPhysics/issues/73)): the sensors it carries and their
//! errors. They run only in a scenario that asks for them.

mod navigation;

use mjk_core::{EngineError, FieldPath};
use mjk_math::Vec3;
use mjk_sensors::SensorError;
use mjk_sensors::air::{AirspeedData, BarometerData};
use mjk_sensors::gnss::GnssData;
use mjk_sensors::inertial::{ImuData, TriadData};
use mjk_sensors::magnetic::MagnetometerData;
use mjk_sensors::noise::NoiseData;
use mjk_sensors::rangefinder::RangefinderData;
use serde::{Deserialize, Serialize};

use navigation::{airspeed, barometer, gnss, magnetometer, rangefinder};

use super::numbers::{Fields, Numbers};
use super::parameter::{Parameter, Resolver};
use super::units::Quantity;
use super::units::quantities::{
    ACCELERATION_M_S2, ANGLE_RAD, ANGULAR_RATE_RAD_S, LENGTH_M, PURE, RATE_PER_S,
};
use crate::validation::determinism::PHYSICS_HZ;

/// A `[sensors]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SensorsConfig {
    /// Where the accelerometer is, body axes.
    pub position: Parameter<[f64; 3]>,
    /// The accelerometer's numbers.
    pub accelerometer: Numbers,
    /// The gyro's numbers.
    pub gyro: Numbers,
    /// The satellite navigation receiver, if there is one.
    pub gnss: Option<Numbers>,
    /// The barometer, if there is one.
    pub barometer: Option<Numbers>,
    /// The airspeed sensor, if there is one.
    pub airspeed: Option<Numbers>,
    /// The magnetometer, if there is one.
    pub magnetometer: Option<Numbers>,
    /// The rangefinder, if there is one.
    pub rangefinder: Option<Numbers>,
}

/// The sensors of an airframe, in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sensors {
    /// The inertial sensors, with their place from the origin of the body axes, not from the
    /// center of mass.
    pub imu: ImuData,
    /// The satellite navigation receiver, if there is one.
    pub gnss: Option<GnssData>,
    /// The barometer, if there is one.
    pub barometer: Option<BarometerData>,
    /// The airspeed sensor, if there is one.
    pub airspeed: Option<AirspeedData>,
    /// The magnetometer, if there is one.
    pub magnetometer: Option<MagnetometerData>,
    /// The rangefinder, if there is one.
    pub rangefinder: Option<RangefinderData>,
}

/// The numbers of an accelerometer or a gyro. The noise is given as what a plot of the Allan
/// deviation shows, in the unit of the reading.
pub const TRIAD: [&str; 9] = [
    "random_walk",
    "bias_instability",
    "rate_random_walk",
    "turn_on_bias",
    "scale_error",
    "misalignment",
    "range",
    "resolution",
    "bandwidth",
];

/// An accelerometer or a gyro whose readings are a `reading`.
fn triad(
    numbers: &Numbers,
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
    reading: Quantity,
) -> Result<TriadData, EngineError> {
    let mut own = Fields::of(numbers, resolver, path, &TRIAD)?;
    let data = TriadData {
        noise: NoiseData {
            random_walk: own.si("random_walk", reading)?,
            bias_instability: own.si("bias_instability", reading)?,
            rate_random_walk: own.si("rate_random_walk", reading)?,
        },
        turn_on_bias: own.si("turn_on_bias", reading)?,
        scale_error: own.si("scale_error", PURE)?,
        misalignment_rad: own.si("misalignment", ANGLE_RAD)?,
        range: own.si("range", reading)?,
        resolution: own.si("resolution", reading)?,
        bandwidth_hz: own.si("bandwidth", RATE_PER_S)?,
    };
    data.check(f64::from(PHYSICS_HZ))
        .map_err(|error| refused(resolver, path, &error))?;
    Ok(data)
}

/// The error of a number that the sensor model refuses, at its field, which has the number's name.
fn refused(resolver: &Resolver<'_>, path: &FieldPath, error: &SensorError) -> EngineError {
    let field = error.name.replace([' ', '-'], "_");
    resolver.error(path.key(&field).key("value"), error.to_string())
}

/// What `read` makes of the table of a sensor, if there is one.
fn found<'d, T>(
    numbers: Option<&Numbers>,
    (resolver, path): (&mut Resolver<'d>, &FieldPath),
    read: impl FnOnce(&Numbers, &mut Resolver<'d>, &FieldPath) -> Result<T, EngineError>,
) -> Result<Option<T>, EngineError> {
    let made = numbers.map(|own| read(own, resolver, path));
    made.transpose()
}

impl SensorsConfig {
    /// The sensors in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] naming the field at fault: a bad parameter, or a number outside
    /// what the sensor model accepts.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Sensors, EngineError> {
        let position_m = resolver.si(&path.key("position"), &self.position, LENGTH_M)?;
        let first = path.key("accelerometer");
        let accelerometer = triad(&self.accelerometer, resolver, &first, ACCELERATION_M_S2)?;
        let gyro = triad(&self.gyro, resolver, &path.key("gyro"), ANGULAR_RATE_RAD_S)?;
        Ok(Sensors {
            imu: ImuData {
                accelerometer,
                gyro,
                offset_m: Vec3::from_array(position_m),
            },
            gnss: found(self.gnss.as_ref(), (resolver, &path.key("gnss")), gnss)?,
            barometer: found(
                self.barometer.as_ref(),
                (resolver, &path.key("barometer")),
                barometer,
            )?,
            airspeed: found(
                self.airspeed.as_ref(),
                (resolver, &path.key("airspeed")),
                airspeed,
            )?,
            magnetometer: found(
                self.magnetometer.as_ref(),
                (resolver, &path.key("magnetometer")),
                magnetometer,
            )?,
            rangefinder: found(
                self.rangefinder.as_ref(),
                (resolver, &path.key("rangefinder")),
                rangefinder,
            )?,
        })
    }
}
