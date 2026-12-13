//! Rotors and propellers in axial flow ([#21](https://github.com/MatthewK84/MJKPhysics/issues/21)):
//! blade element momentum theory with Prandtl's tip and root losses, over airfoil polars with
//! the Viterna post-stall extension. The book's *Propeller (BEMT)* page gives the equations,
//! BEMT-1 to BEMT-16, and the validation against the UIUC propeller data.

mod airfoil;
mod bemt;
mod blade;

use std::fmt;

pub use airfoil::{Coefficients, MAX_POLAR_POINTS, MAX_POLAR_ROWS, Polar, PolarRow};
pub use bemt::{BISECTION_STEPS, Performance, Propeller, TIP_MACH_LIMIT, Validity};
pub use blade::{Annulus, Blade, Losses, MAX_ANNULI, MAX_STATIONS, Station};

/// Why a rotor's parameters or inputs are not usable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RotorError {
    /// A number out of its range.
    Parameter {
        /// The parameter.
        name: &'static str,
        /// Its value.
        value: f64,
    },
    /// A polar has no rows, or more than [`MAX_POLAR_ROWS`].
    PolarRows {
        /// The number of rows given.
        rows: usize,
    },
    /// A polar row is malformed: see [`Polar::new`].
    PolarRow {
        /// The row, counted from 0.
        index: usize,
    },
    /// A polar row's angles do not run from below 0 to above 0 within ±90°.
    PolarRange {
        /// The row, counted from 0.
        index: usize,
    },
    /// A blade has too few or too many stations, or annuli.
    BladeLength {
        /// The number of stations given.
        stations: usize,
        /// The number of annuli asked for.
        annuli: usize,
    },
    /// A station is malformed: see [`Blade::new`].
    Station {
        /// The station, counted from 0.
        index: usize,
    },
}

impl fmt::Display for RotorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Parameter { name, value } => {
                write!(f, "{name} must be positive and finite; found {value}")
            }
            Self::PolarRows { rows } => write!(
                f,
                "a polar needs 1 to {MAX_POLAR_ROWS} Reynolds numbers; found {rows}"
            ),
            Self::PolarRow { index } => write!(
                f,
                "polar row {index} needs a Reynolds number above the row before, a positive \
                 angle step, 2 to {MAX_POLAR_POINTS} finite lift and drag pairs, and no \
                 negative drag"
            ),
            Self::PolarRange { index } => write!(
                f,
                "the angles of polar row {index} must run from below 0 to above 0, within ±90°"
            ),
            Self::BladeLength { stations, annuli } => write!(
                f,
                "a blade needs 2 to {MAX_STATIONS} stations and 1 to {MAX_ANNULI} annuli; found \
                 {stations} stations and {annuli} annuli"
            ),
            Self::Station { index } => write!(
                f,
                "blade station {index} needs a radius above the one before, from above 0 to 1, \
                 a chord that is finite and not negative, and a finite twist"
            ),
        }
    }
}

impl std::error::Error for RotorError {}
