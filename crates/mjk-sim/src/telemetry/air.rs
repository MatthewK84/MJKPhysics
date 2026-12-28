//! The wind where the aircraft is, and how far each gust has got: what moves the plants around it
//! ([#63](https://github.com/MatthewK84/MJKPhysics/issues/63)).

use mjk_env::wind::{Gust, WindSample};
use mjk_math::Vec3;

/// The gusts that are told of: the first of a flight.
const GUSTS: usize = 4;

/// The wind, and the air crossed of each gust.
pub const AIR_LEN: usize = 3 + GUSTS;

/// The numbers of the air, in the order of [`TELEMETRY_FIELDS`](super::TELEMETRY_FIELDS).
pub type Air = [f64; AIR_LEN];

/// The wind in `sample` at the aircraft's center of mass, 0 without one, and how much of each of
/// `gusts` it has crossed, NaN for those there are not.
pub fn air(sample: Option<&WindSample>, gusts: &[Gust]) -> Air {
    let wind = sample.map_or_else(Vec3::zero, |sample| sample.at(Vec3::zero()));
    let crossed_m = gusts.iter().map(Gust::crossed_m);
    let mut row = [f64::NAN; AIR_LEN];
    for (slot, value) in row
        .iter_mut()
        .zip(wind.to_array().into_iter().chain(crossed_m))
    {
        *slot = value;
    }
    row
}
