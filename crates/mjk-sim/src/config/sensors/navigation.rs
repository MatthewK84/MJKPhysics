//! The tables of an airframe for the sensors beside the inertial ones
//! ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)).

use mjk_core::{EngineError, FieldPath};
use mjk_sensors::air::{AirspeedData, BarometerData};
use mjk_sensors::gauge::GaugeData;
use mjk_sensors::gnss::GnssData;
use mjk_sensors::magnetic::MagnetometerData;
use mjk_sensors::rangefinder::RangefinderData;

use super::refused;
use crate::config::numbers::{Fields, Numbers};
use crate::config::parameter::Resolver;
use crate::config::units::Quantity;
use crate::config::units::quantities::{
    LENGTH_M, MAGNETIC_T, MAGNETIC_T_A, PRESSURE_PA, PURE, SPEED_M_S, TIME_S,
};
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

/// The numbers of a magnetometer. The last three may be left out.
const MAGNETOMETER: [&str; 10] = [
    "rate",
    "noise",
    "drift",
    "hard_iron",
    "soft_iron",
    "range",
    "resolution",
    "current_effect_x",
    "current_effect_y",
    "current_effect_z",
];

/// The numbers of a rangefinder. The last three may be left out.
const RANGEFINDER: [&str; 11] = [
    "rate",
    "noise",
    "drift",
    "turn_on_bias",
    "scale_error",
    "resolution",
    "shortest_range",
    "longest_range",
    "position_x",
    "position_y",
    "position_z",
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
        gauge: gauge(&mut own, PRESSURE_PA)?,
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
            ..gauge(&mut own, PRESSURE_PA)?
        },
        range_pa: own.si("range", PRESSURE_PA)?,
        position_error: own.or("position_error", PURE, 0.0)?,
    };
    data.check(PHYSICS_HZ)
        .map_err(|error| refused(resolver, path, &error))?;
    Ok(data)
}

/// The magnetometer in SI units.
pub(super) fn magnetometer(
    numbers: &Numbers,
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
) -> Result<MagnetometerData, EngineError> {
    let mut own = Fields::of(numbers, resolver, path, &MAGNETOMETER)?;
    let data = MagnetometerData {
        rate_hz: own.rate_hz("rate")?,
        noise_t: own.si("noise", MAGNETIC_T)?,
        drift_t: own.si("drift", MAGNETIC_T)?,
        hard_iron_t: own.si("hard_iron", MAGNETIC_T)?,
        soft_iron: own.si("soft_iron", PURE)?,
        current_effect_t_a: own.vector("current_effect", MAGNETIC_T_A)?,
        range_t: own.si("range", MAGNETIC_T)?,
        resolution_t: own.si("resolution", MAGNETIC_T)?,
    };
    data.check(PHYSICS_HZ)
        .map_err(|error| refused(resolver, path, &error))?;
    Ok(data)
}

/// The rangefinder in SI units.
pub(super) fn rangefinder(
    numbers: &Numbers,
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
) -> Result<RangefinderData, EngineError> {
    let mut own = Fields::of(numbers, resolver, path, &RANGEFINDER)?;
    let data = RangefinderData {
        gauge: GaugeData {
            scale_error: own.si("scale_error", PURE)?,
            ..gauge(&mut own, LENGTH_M)?
        },
        least_m: own.si("shortest_range", LENGTH_M)?,
        most_m: own.si("longest_range", LENGTH_M)?,
        offset_m: own.vector("position", LENGTH_M)?,
    };
    data.check(PHYSICS_HZ)
        .map_err(|error| refused(resolver, path, &error))?;
    Ok(data)
}

/// The errors that the sensors of one number have in common, whose unit is that of `quantity`,
/// without a scale error.
fn gauge(own: &mut Fields<'_, '_>, quantity: Quantity) -> Result<GaugeData, EngineError> {
    Ok(GaugeData {
        rate_hz: own.rate_hz("rate")?,
        noise: own.si("noise", quantity)?,
        drift: own.si("drift", quantity)?,
        turn_on_bias: own.si("turn_on_bias", quantity)?,
        scale_error: 0.0,
        resolution: own.si("resolution", quantity)?,
    })
}
