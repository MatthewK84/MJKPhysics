//! The earth's magnetic field: the World Magnetic Model, Eqs. (SNS-10) to (SNS-14).

use mjk_env::gravity::wgs84::{ECCENTRICITY_SQUARED, SEMI_MAJOR_AXIS_M};
use mjk_math::{Vec3, World};

use super::coefficients::COEFFICIENTS;
use crate::error::{SensorError, check};
use crate::gnss::Geodetic;

/// The year that the model's numbers are for.
const EPOCH: f64 = 2025.0;

/// The last year that they are good for.
const LAST: f64 = 2030.0;

/// The radius that the model refers to, m.
const REFERENCE_M: f64 = 6_371_200.0;

/// The highest degree and order of the model.
const DEGREES: u8 = 12;

/// Refuses a `year` that the model is not for.
pub(crate) fn check_year(year: f64) -> Result<(), SensorError> {
    let known = (EPOCH..=LAST).contains(&year);
    check("year", year, known, "from 2025 to 2030")
}

/// A place in spherical coordinates, Eq. (SNS-10).
#[derive(Clone, Copy, Debug)]
struct Spherical {
    /// The model's radius over the distance from the center of the earth.
    inward: f64,
    /// The sine and cosine of the geocentric latitude.
    latitude: [f64; 2],
    /// The sine and cosine of the geocentric latitude less the geodetic one.
    tilt: [f64; 2],
}

impl Spherical {
    fn of(place: &Geodetic) -> Self {
        let (sin, cos) = (libm::sin(place.latitude_rad), libm::cos(place.latitude_rad));
        let across_m = SEMI_MAJOR_AXIS_M / libm::sqrt(1.0 - ECCENTRICITY_SQUARED * sin * sin);
        let from_axis_m = (across_m + place.altitude_m) * cos;
        let from_equator_m = (across_m * (1.0 - ECCENTRICITY_SQUARED) + place.altitude_m) * sin;
        let radius_m = libm::hypot(from_axis_m, from_equator_m);
        let latitude = [from_equator_m / radius_m, from_axis_m / radius_m];
        let [up, out] = latitude;
        Self {
            inward: REFERENCE_M / radius_m,
            latitude,
            tilt: [up * cos - out * sin, out * cos + up * sin],
        }
    }
}

/// What the terms of one order add up to, along the axes of the sphere, nT, Eq. (SNS-12).
/// `terms` are its numbers by degree, `first` its first function, and `turn` the sine and
/// cosine of the order times the longitude.
fn order(
    terms: &mut impl Iterator<Item = [f64; 2]>,
    (order, first): (u8, f64),
    at: &Spherical,
    [sin, cos]: [f64; 2],
) -> Vec3<World> {
    let m = f64::from(order);
    let [up, out] = at.latitude;
    let mut sum = Vec3::zero();
    let (mut below, mut here) = (0.0, first);
    let mut shrink = (0..=order).fold(at.inward, |product, _| product * at.inward);
    for degree in order..=DEGREES {
        let n = f64::from(degree);
        let [last, next] = [n, n + 1.0].map(|of| libm::sqrt(of * of - m * m));
        // The constant term of degree zero does not exist.
        if let Some([g, h]) = (degree > 0).then(|| terms.next()).flatten() {
            let along = g * cos + h * sin;
            let slope = (last * below - n * up * here) / out;
            sum += Vec3::new(
                -along * slope,
                m * (g * sin - h * cos) * here / out,
                -(n + 1.0) * along * here,
            ) * shrink;
        }
        let above = ((2.0 * n + 1.0) * up * here - last * below) / next;
        (below, here) = (here, above);
        shrink *= at.inward;
    }
    sum
}

/// The earth's field at `place` in `year`, north, east and down, T.
///
/// # Errors
///
/// A [`SensorError`] for a year that the model is not for.
pub fn field_t(place: &Geodetic, year: f64) -> Result<Vec3<World>, SensorError> {
    check_year(year)?;
    let at = Spherical::of(place);
    let since = year - EPOCH;
    // Eq. (SNS-11).
    let mut terms = COEFFICIENTS
        .iter()
        .map(|[g, h, g_yearly, h_yearly]| [g + since * g_yearly, h + since * h_yearly]);
    let mut field = Vec3::zero();
    let mut first = 1.0;
    for m in 0..=DEGREES {
        let turn_rad = f64::from(m) * place.longitude_rad;
        let turn = [libm::sin(turn_rad), libm::cos(turn_rad)];
        field += order(&mut terms, (m, first), &at, turn);
        // Eq. (SNS-13).
        let step = f64::from(2 * m + 1) / f64::from(2 * m + 2);
        let [_, out] = at.latitude;
        first *= out * if m > 0 { libm::sqrt(step) } else { 1.0 };
    }
    // Eq. (SNS-14).
    let [sin, cos] = at.tilt;
    let turned = Vec3::new(
        field.x * cos - field.z * sin,
        field.y,
        field.x * sin + field.z * cos,
    );
    Ok(turned * 1e-9)
}
