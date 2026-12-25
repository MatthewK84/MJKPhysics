//! Steady flight of a fixed-wing aircraft and small motions about it
//! ([#47](https://github.com/MatthewK84/MJKPhysics/issues/47)): the rates that vanish in steady
//! flight ([`BodyRates`]), derivatives by central differences ([`jacobian`]), a least-squares solver
//! ([`least_squares`]), and trim ([`trim`]).

mod jacobian;
mod least_squares;
mod rates;
mod trim;

pub use jacobian::{STEP, jacobian};
pub use least_squares::{MAX_ITERATIONS, Search, TOLERANCE, least_squares};
pub use rates::{BodyRates, body_rates};
pub use trim::{SPEED_SCALE_RAD_S, Trim, TrimTarget, trim};
