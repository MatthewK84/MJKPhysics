//! Sensors that fail at a time ([#76](https://github.com/MatthewK84/MJKPhysics/issues/76)): what a
//! scenario's `sensor_fault` events say.

use std::fmt;

use mjk_core::{EngineError, FieldPath};
use serde::Deserialize;

use super::fault::lasting;

/// How many sensors can fail.
pub const SENSORS: usize = 7;

/// A sensor of an aircraft.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Sensor {
    /// The accelerometer.
    Accelerometer,
    /// The gyro.
    Gyro,
    /// The satellite navigation receiver.
    Gnss,
    /// The barometer.
    Barometer,
    /// The airspeed sensor.
    Airspeed,
    /// The magnetometer.
    Magnetometer,
    /// The rangefinder.
    Rangefinder,
}

/// How a sensor fails, as written.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FaultMode {
    /// It gives nothing new.
    Dropout,
    /// It gives its last reading again and again.
    Stuck,
    /// It is off by the same amount all the time.
    Bias,
}

/// A sensor that fails, for good or for a while.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SensorFaultConfig {
    /// When, s.
    pub time_s: f64,
    /// Which.
    pub sensor: Sensor,
    /// How.
    pub mode: FaultMode,
    /// By how much it is off, in the unit of its reading: one number for each of its axes.
    pub bias: Option<Vec<f64>>,
    /// For how long, s; for the rest of the flight if absent.
    pub duration_s: Option<f64>,
}

/// How a sensor fails.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Failing {
    /// It gives nothing new.
    Dropout,
    /// It gives its last reading again and again.
    Stuck,
    /// It is off by this much, in the SI unit of its reading; a sensor with one axis has the first.
    Bias([f64; 3]),
}

/// What fails about a sensor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorFault {
    /// Which sensor.
    pub sensor: Sensor,
    /// How it fails.
    pub how: Failing,
    /// How long, in ticks; for the rest of the flight if none.
    pub ticks: Option<u64>,
}

impl Sensor {
    /// Its place among the [`SENSORS`].
    #[must_use]
    pub const fn place(self) -> usize {
        match self {
            Self::Accelerometer => 0,
            Self::Gyro => 1,
            Self::Gnss => 2,
            Self::Barometer => 3,
            Self::Airspeed => 4,
            Self::Magnetometer => 5,
            Self::Rangefinder => 6,
        }
    }

    /// How many axes it has, and the unit of its reading.
    const fn reads(self) -> (usize, &'static str) {
        match self {
            Self::Accelerometer => (3, "m/s²"),
            Self::Gyro => (3, "rad/s"),
            Self::Gnss => (3, "m"),
            Self::Barometer | Self::Airspeed => (1, "Pa"),
            Self::Magnetometer => (3, "T"),
            Self::Rangefinder => (1, "m"),
        }
    }
}

impl fmt::Display for Sensor {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Accelerometer => "accelerometer",
            Self::Gyro => "gyro",
            Self::Gnss => "satellite navigation receiver",
            Self::Barometer => "barometer",
            Self::Airspeed => "airspeed sensor",
            Self::Magnetometer => "magnetometer",
            Self::Rangefinder => "rangefinder",
        })
    }
}

impl fmt::Display for SensorFault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "the {} ", self.sensor)?;
        match self.how {
            Failing::Dropout => f.write_str("drops out")?,
            Failing::Stuck => f.write_str("is stuck")?,
            Failing::Bias([x, y, z]) => match self.sensor.reads() {
                (1, unit) => write!(f, "is off by {x} {unit}")?,
                (_, unit) => write!(f, "is off by {x}, {y} and {z} {unit}")?,
            },
        }
        self.ticks.map_or(Ok(()), |own| write!(f, " for {own} ms"))
    }
}

impl SensorFaultConfig {
    /// The fault it describes.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for a duration that is not positive, and for a bias that the mode or
    /// the sensor does not take.
    pub(super) fn fault(
        &self,
        document: &str,
        path: &FieldPath,
    ) -> Result<SensorFault, EngineError> {
        let ticks = self.duration_s.map(|own| lasting(document, path, own));
        let how = match self.mode {
            FaultMode::Bias => Failing::Bias(self.offset(document, path)?),
            _ if self.bias.is_some() => {
                let reason = "is only for `mode = \"bias\"`";
                return Err(EngineError::config(document, path.key("bias"), reason));
            }
            FaultMode::Dropout => Failing::Dropout,
            FaultMode::Stuck => Failing::Stuck,
        };
        Ok(SensorFault {
            sensor: self.sensor,
            how,
            ticks: ticks.transpose()?,
        })
    }

    /// The bias, with zeros for the axes that the sensor lacks.
    fn offset(&self, document: &str, path: &FieldPath) -> Result<[f64; 3], EngineError> {
        let given = self.bias.as_deref().unwrap_or_default();
        let (axes, unit) = self.sensor.reads();
        if given.len() != axes || !given.iter().all(|own| own.is_finite()) {
            let sensor = self.sensor;
            let reason = format!("the {sensor} takes a list of {axes} finite numbers, in {unit}");
            return Err(EngineError::config(document, path.key("bias"), reason));
        }
        let mut all = [0.0; 3];
        for (own, by) in all.iter_mut().zip(given) {
            *own = *by;
        }
        Ok(all)
    }
}
