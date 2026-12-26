//! Wind ([#53](https://github.com/MatthewK84/MJKPhysics/issues/53)): a steady wind that grows
//! with height, turbulence and discrete gusts, Eqs. (WIND-1) to (WIND-22).
//!
//! A [`WindField`] is stepped once a physics step along the path of one aircraft. It returns a
//! [`WindSample`], which gives the air's velocity at any point of the aircraft and is held for
//! the step. Every random number comes from a named stream of the run's seed, so a run repeats
//! exactly, and a step allocates nothing.

mod error;
mod field;
mod gust;
mod profile;
mod scales;
mod shaping;
mod spectrum;
mod turbulence;

pub use error::WindError;
pub use field::{WindField, WindSample};
pub use gust::{Gust, GustShape};
pub use profile::{Profile, SHEAR_TOP_M, SteadyWind};
pub use scales::{FT_M, MAX_HEIGHT_M, MIN_HEIGHT_M, Scales};
pub use spectrum::{Spectrum, rate_density, roll_rate_density};
pub use turbulence::{
    Gusts, MAX_AIRSPEED_M_S, MIN_AIRSPEED_M_S, MIN_PHYSICS_HZ, MIN_SPAN_M, Turbulence,
    TurbulenceData,
};
