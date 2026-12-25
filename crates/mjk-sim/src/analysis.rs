//! Steady flight of a fixed-wing aircraft and small motions about it
//! ([#47](https://github.com/MatthewK84/MJKPhysics/issues/47),
//! [#48](https://github.com/MatthewK84/MJKPhysics/issues/48)): the rates that vanish in steady
//! flight ([`BodyRates`]), derivatives by central differences ([`jacobian`]), a least-squares solver
//! ([`least_squares`]), trim ([`trim`]), linear models ([`linearize`]), natural motions ([`modes`])
//! and the inner loops' gains ([`design`]).

mod design;
mod jacobian;
mod least_squares;
mod linear;
mod modes;
mod rates;
mod trim;

pub use design::{
    ADDED_DAMPING_PER_S, ANGLE_PER_S, INTEGRAL_PER_S, design, design_energy, guidance, turn_limits,
};
pub use jacobian::{STEP, jacobian};
pub use least_squares::{MAX_ITERATIONS, Search, TOLERANCE, least_squares};
pub use linear::{Linear, LinearModel, StateName, linearize};
pub use modes::{LOCUS_HEADER, Mode, ModeName, Modes, locus_points, modes};
pub use rates::{BodyRates, body_rates};
pub use trim::{SPEED_SCALE_RAD_S, Trim, TrimTarget, trim};
