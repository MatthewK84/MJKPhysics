//! Steady flight of a fixed-wing aircraft and small motions about it
//! ([#47](https://github.com/MatthewK84/MJKPhysics/issues/47)): the rates that vanish in steady
//! flight ([`BodyRates`]), derivatives by central differences ([`jacobian`]), and trim
//! ([`trim`]).

mod jacobian;
mod rates;
mod trim;

pub use jacobian::{STEP, jacobian};
pub use rates::{BodyRates, body_rates};
pub use trim::{MAX_ITERATIONS, SPEED_SCALE_RAD_S, TOLERANCE, Trim, TrimTarget, trim};
