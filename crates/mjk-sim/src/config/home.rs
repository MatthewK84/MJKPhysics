//! The `[home]` table of a scenario or route: where on the earth its origin is, and when.

use mjk_core::{EngineError, FieldPath};
use mjk_sensors::gnss::{Geodetic, Home};
use serde::Deserialize;

/// A `[home]` table as written.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HomeConfig {
    /// The WGS-84 latitude of the world's origin, degrees north.
    pub latitude_deg: f64,
    /// The longitude, degrees east.
    pub longitude_deg: f64,
    /// The altitude above mean sea level, m; 0 if absent.
    #[serde(default)]
    pub altitude_m: f64,
    /// The year, whose fraction tells the part of the year; 2027.5 if absent.
    pub year: Option<f64>,
}

/// Where the origin is without a `[home]`: where PX4's simulation starts, at sea level.
const HOME: HomeConfig = HomeConfig {
    latitude_deg: 47.397_742,
    longitude_deg: 8.545_594,
    altitude_m: 0.0,
    year: None,
};

/// The origin of a run whose sensors run, if they do.
pub(super) fn sensed_from(
    document: &str,
    sensors: bool,
    home: Option<&HomeConfig>,
) -> Result<Option<Home>, EngineError> {
    let own = home.unwrap_or(&HOME);
    let place = Geodetic {
        latitude_rad: own.latitude_deg.to_radians(),
        longitude_rad: own.longitude_deg.to_radians(),
        altitude_m: own.altitude_m,
    };
    let made = Home::new(place).and_then(|found| match own.year {
        Some(year) => found.dated(year),
        None => Ok(found),
    });
    let origin = made.map_err(|error| {
        let field = match error.name {
            "altitude" => "altitude_m",
            "longitude" => "longitude_deg",
            "year" => "year",
            _ => "latitude_deg",
        };
        let path = FieldPath::root().key("home").key(field);
        EngineError::config(document, path, error.to_string())
    })?;
    Ok(sensors.then_some(origin))
}
