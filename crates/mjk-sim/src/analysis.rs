//! Steady flight of a fixed-wing aircraft and small motions about it
//! ([#47](https://github.com/MatthewK84/MJKPhysics/issues/47),
//! [#48](https://github.com/MatthewK84/MJKPhysics/issues/48)): the rates that vanish in steady
//! flight ([`BodyRates`]), derivatives by central differences ([`jacobian`]), trim ([`trim`]),
//! linear models ([`linearize`]) and natural motions ([`modes`]).

mod jacobian;
mod linear;
mod modes;
mod rates;
mod trim;

pub use jacobian::{STEP, jacobian};
pub use linear::{Linear, LinearModel, StateName, linearize};
pub use modes::{LOCUS_HEADER, Mode, ModeName, Modes, locus_points, modes};
pub use rates::{BodyRates, body_rates};
pub use trim::{MAX_ITERATIONS, SPEED_SCALE_RAD_S, TOLERANCE, Trim, TrimTarget, trim};
