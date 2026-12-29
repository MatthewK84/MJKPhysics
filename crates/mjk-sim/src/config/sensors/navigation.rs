//! The `[sensors.gnss]`, `[sensors.barometer]` and `[sensors.airspeed]` tables of an airframe
//! ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)).

use mjk_core::{EngineError, FieldPath};
use mjk_sensors::air::{AirspeedData, BarometerData};
use mjk_sensors::gauge::GaugeData;
use mjk_sensors::gnss::GnssData;

use super::refused;
use crate::config::numbers::{Fields, Numbers};
use crate::config::parameter::Resolver;
use crate::config::units::quantities::{LENGTH_M, PRESSURE_PA, PURE, SPEED_M_S, TIME_S};
use crate::validation::determinism::PHYSICS_HZ;

/// The numbers of a satellite navigation receiver. The last two may be left out.
const GNSS: [&str; 8] = [
    "rate",
    "latency",
    "horizontal_error",
    "vertical_error",
    "correlation_time",
    "velocity_error",
    "dropout_share",
    "dropout_length",
];

/// The numbers of a barometer. The last two may be left out.
const BAROMETER: [&str; 7] = [
    "rate",
    "noise",
    "drift",
    "turn_on_bias",
    "resolution",
    "airflow_error",
    "downwash_error",
];

/// The numbers of an airspeed sensor. The last may be left out.
const AIRSPEED: [&str; 8] = [
    "rate",
    "noise",
    "drift",
    "turn_on_bias",
    "scale_error",
    "resolution",
    "range",
    "position_error",
];

/// The satellite navigation receiver in SI units.
pub(super) fn gnss(
    numbers: &Numbers,
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
) -> Result<GnssData, EngineError> {
    let mut own = Fields::of(numbers, resolver, path, &GNSS)?;
    let rate_hz = own.rate_hz("rate")?;
    let data = GnssData {
        rate_hz,
        latency_s: own.si("latency", TIME_S)?,
        horizontal_m: own.si("horizontal_error", LENGTH_M)?,
        vertical_m: own.si("vertical_error", LENGTH_M)?,
        correlation_s: own.si("correlation_time", TIME_S)?,
        velocity_m_s: own.si("velocity_error", SPEED_M_S)?,
        dropout_share: own.or("dropout_share", PURE, 0.0)?,
        dropout_s: own.or("dropout_length", TIME_S, 1.0 / f64::from(rate_hz))?,
    };
    data.check(PHYSICS_HZ)
        .map_err(|error| refused(resolver, path, &error))?;
    Ok(data)
}

/// The barometer in SI units.
pub(super) fn barometer(
    numbers: &Numbers,
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
) -> Result<BarometerData, EngineError> {
    let mut own = Fields::of(numbers, resolver, path, &BAROMETER)?;
    let data = BarometerData {
        gauge: gauge(&mut own)?,
        airflow_error: own.or("airflow_error", PURE, 0.0)?,
        downwash_error: own.or("downwash_error", PURE, 0.0)?,
    };
    data.check(PHYSICS_HZ)
        .map_err(|error| refused(resolver, path, &error))?;
    Ok(data)
}

/// The airspeed sensor in SI units.
pub(super) fn airspeed(
    numbers: &Numbers,
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
) -> Result<AirspeedData, EngineError> {
    let mut own = Fields::of(numbers, resolver, path, &AIRSPEED)?;
    let data = AirspeedData {
        gauge: GaugeData {
            scale_error: own.si("scale_error", PURE)?,
            ..gauge(&mut own)?
        },
        range_pa: own.si("range", PRESSURE_PA)?,
        position_error: own.or("position_error", PURE, 0.0)?,
    };
    data.check(PHYSICS_HZ)
        .map_err(|error| refused(resolver, path, &error))?;
    Ok(data)
}

/// The errors that the barometer and the airspeed sensor have in common, without a scale error.
fn gauge(own: &mut Fields<'_, '_>) -> Result<GaugeData, EngineError> {
    Ok(GaugeData {
        rate_hz: own.rate_hz("rate")?,
        noise: own.si("noise", PRESSURE_PA)?,
        drift: own.si("drift", PRESSURE_PA)?,
        turn_on_bias: own.si("turn_on_bias", PRESSURE_PA)?,
        scale_error: 0.0,
        resolution: own.si("resolution", PRESSURE_PA)?,
    })
}
