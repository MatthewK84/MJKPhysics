//! The barometer and the airspeed sensor
//! ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)), Eqs. (SNS-5) to (SNS-9).

use mjk_math::{Body, StateHash, StateHasher, Vec3};

use crate::error::{SensorError, check};
use crate::gauge::{Gauge, GaugeData};

/// The density that indicated airspeed is defined with, kg/m³: the standard atmosphere's at sea
/// level.
const SEA_LEVEL_DENSITY_KG_M3: f64 = 1.225;

/// The air at the aircraft.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Airstream {
    /// The pressure of the air at rest, Pa.
    pub pressure_pa: f64,
    /// The density, kg/m³.
    pub density_kg_m3: f64,
    /// The aircraft's velocity through the air, body axes, m/s.
    pub velocity_m_s: Vec3<Body>,
    /// The dynamic pressure of the flow that the rotors draw through their disks, Pa: a quarter
    /// of the disk loading, Eq. (SNS-7).
    pub induced_pa: f64,
}

impl Airstream {
    /// ½ρV², Pa.
    #[must_use]
    pub fn dynamic_pressure_pa(&self) -> f64 {
        0.5 * self.density_kg_m3 * self.velocity_m_s.norm_squared()
    }
}

/// Refuses a pressure coefficient beyond ±2, which no opening in a body sees.
fn check_coefficient(name: &'static str, value: f64) -> Result<(), SensorError> {
    check(name, value, value.abs() <= 2.0, "from -2 to 2")
}

/// A barometer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BarometerData {
    /// Its errors, in Pa.
    pub gauge: GaugeData,
    /// The pressure coefficient of the wind of flight at the opening.
    pub airflow_error: f64,
    /// The pressure coefficient of the rotors' downwash at the opening.
    pub downwash_error: f64,
}

impl BarometerData {
    /// Refuses what the model does not hold for at `physics_hz` steps a second.
    ///
    /// # Errors
    ///
    /// As [`GaugeData::check`], and for a coefficient beyond ±2.
    pub fn check(&self, physics_hz: u32) -> Result<(), SensorError> {
        self.gauge.check(physics_hz)?;
        check_coefficient("airflow error", self.airflow_error)?;
        check_coefficient("downwash error", self.downwash_error)
    }
}

/// A barometer, which reads the pressure at its opening.
#[derive(Clone, Debug, PartialEq)]
pub struct Barometer {
    gauge: Gauge,
    airflow_error: f64,
    downwash_error: f64,
    reading_pa: f64,
}

impl Barometer {
    /// A barometer for `physics_hz` steps a second, with the random numbers of `seed`.
    ///
    /// # Errors
    ///
    /// As [`BarometerData::check`].
    pub fn new(data: &BarometerData, physics_hz: u32, seed: u64) -> Result<Self, SensorError> {
        data.check(physics_hz)?;
        Ok(Self {
            gauge: Gauge::new(&data.gauge, "barometer", physics_hz, seed)?,
            airflow_error: data.airflow_error,
            downwash_error: data.downwash_error,
            reading_pa: 0.0,
        })
    }

    /// Reads `air` if a reading is due at `tick`, Eq. (SNS-6).
    pub fn step(&mut self, tick: u64, air: &Airstream) {
        if !self.gauge.is_due(tick) {
            return;
        }
        let at_opening = air.pressure_pa
            + self.airflow_error * air.dynamic_pressure_pa()
            + self.downwash_error * air.induced_pa;
        self.reading_pa = self.gauge.read(at_opening);
    }

    /// The last reading, Pa; zero before the first.
    #[must_use]
    pub const fn reading_pa(&self) -> f64 {
        self.reading_pa
    }

    /// The readings so far.
    #[must_use]
    pub const fn samples(&self) -> u64 {
        self.gauge.samples()
    }
}

impl StateHash for Barometer {
    /// The errors that a later reading depends on, and the last reading.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.gauge.hash_state(hasher);
        self.reading_pa.hash_state(hasher);
    }
}

/// A pitot-static airspeed sensor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirspeedData {
    /// Its errors, in Pa.
    pub gauge: GaugeData,
    /// By which share of the dynamic pressure the opening for the pressure at rest is off.
    pub position_error: f64,
    /// The largest pressure it reads, Pa.
    pub range_pa: f64,
}

impl AirspeedData {
    /// Refuses what the model does not hold for at `physics_hz` steps a second.
    ///
    /// # Errors
    ///
    /// As [`GaugeData::check`], and for a coefficient beyond ±2 or a range that is not positive.
    pub fn check(&self, physics_hz: u32) -> Result<(), SensorError> {
        self.gauge.check(physics_hz)?;
        check_coefficient("position error", self.position_error)?;
        check("range", self.range_pa, self.range_pa > 0.0, "positive")
    }
}

/// What a pitot tube reads.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AirspeedReading {
    /// The pressure of the air it stops, less that at rest, Pa.
    pub differential_pa: f64,
    /// The indicated airspeed, m/s: that of the pressure at sea level's density, Eq. (SNS-9).
    pub indicated_m_s: f64,
}

impl AirspeedReading {
    /// The reading of a pressure, Eq. (SNS-9).
    #[must_use]
    pub fn of(differential_pa: f64) -> Self {
        Self {
            differential_pa,
            indicated_m_s: libm::sqrt(2.0 * differential_pa.max(0.0) / SEA_LEVEL_DENSITY_KG_M3),
        }
    }
}

/// A pitot-static airspeed sensor that points along the nose.
#[derive(Clone, Debug, PartialEq)]
pub struct Airspeed {
    gauge: Gauge,
    position_error: f64,
    range_pa: f64,
    reading: AirspeedReading,
}

impl Airspeed {
    /// A sensor for `physics_hz` steps a second, with the random numbers of `seed`.
    ///
    /// # Errors
    ///
    /// As [`AirspeedData::check`].
    pub fn new(data: &AirspeedData, physics_hz: u32, seed: u64) -> Result<Self, SensorError> {
        data.check(physics_hz)?;
        Ok(Self {
            gauge: Gauge::new(&data.gauge, "airspeed", physics_hz, seed)?,
            position_error: data.position_error,
            range_pa: data.range_pa,
            reading: AirspeedReading::default(),
        })
    }

    /// Reads `air` if a reading is due at `tick`, Eqs. (SNS-8) and (SNS-9).
    pub fn step(&mut self, tick: u64, air: &Airstream) {
        if !self.gauge.is_due(tick) {
            return;
        }
        let ahead_m_s = air.velocity_m_s.x.max(0.0);
        let stopped_pa = 0.5 * air.density_kg_m3 * ahead_m_s * ahead_m_s;
        let read = self.gauge.read((1.0 + self.position_error) * stopped_pa);
        let differential_pa = read.clamp(-self.range_pa, self.range_pa);
        self.reading = AirspeedReading::of(differential_pa);
    }

    /// The last reading; zero before the first.
    #[must_use]
    pub const fn reading(&self) -> AirspeedReading {
        self.reading
    }

    /// The readings so far.
    #[must_use]
    pub const fn samples(&self) -> u64 {
        self.gauge.samples()
    }
}

impl StateHash for Airspeed {
    /// The errors that a later reading depends on, and the last reading.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.gauge.hash_state(hasher);
        self.reading.differential_pa.hash_state(hasher);
    }
}
