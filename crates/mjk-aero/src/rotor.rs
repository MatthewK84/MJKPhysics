//! Rotors and propellers in axial flow ([#21](https://github.com/MatthewK84/MJKPhysics/issues/21)):
//! blade element momentum theory with Prandtl's tip and root losses, over airfoil polars with
//! the Viterna post-stall extension. The book's *Propeller (BEMT)* page gives the equations,
//! BEMT-1 to BEMT-16, and the validation against the UIUC propeller data.
//!
//! In oblique flow ([#22](https://github.com/MatthewK84/MJKPhysics/issues/22)): Glauert's inflow
//! with blade elements around the azimuth, the H-force and side force, first-harmonic flapping
//! about an equivalent spring hinge, and Pitt and Peters' dynamic inflow. The book's *Rotor in
//! oblique flow* page gives the equations, ROTF-1 to ROTF-17, and the rotor-drag and dynamic-inflow studies.
//!
//! In four fidelity tiers ([#23](https://github.com/MatthewK84/MJKPhysics/issues/23)): thrust and
//! torque coefficients, an advance-ratio table, and the two blade element solves, behind one
//! [`RotorModel::loads`], with tiers 0 and 1 generated from the blades at a hover calibration.
//! The book's *Rotor fidelity tiers* page gives the equations, ROTT-1 to ROTT-6, and the study.

mod airfoil;
mod bemt;
mod blade;
mod dynamic_inflow;
mod flapping;
mod inflow_loads;
mod loading;
mod oblique;
mod polynomial;
mod tiers;

use std::fmt;

pub use airfoil::{Coefficients, MAX_POLAR_POINTS, MAX_POLAR_ROWS, Polar, PolarRow};
pub use bemt::{BISECTION_STEPS, Performance, Propeller, TIP_MACH_LIMIT, Validity};
pub use blade::{Annulus, Blade, Losses, MAX_ANNULI, MAX_STATIONS, Station};
pub use dynamic_inflow::{
    HARMONIC_MASS, InducedFlow, InflowLoading, InflowStates, UNIFORM_MASS, inflow_rate,
};
pub use flapping::{FlapHinge, Flapping, LOCK_DENSITY_KG_M3, LOCK_LIFT_SLOPE};
pub use inflow_loads::{InflowLoads, InflowProfile, LEAST_FLOW};
pub use loading::{BladeSpread, DiskLoading, LOADING_RINGS, LOADING_SECTORS, momentum_induced_m_s};
pub use oblique::{
    ADVANCE_RATIO_LIMIT, AZIMUTHS, FLAP_PASSES, ObliqueValidity, RelativeWind, RotorLoads, Spin,
};
pub use polynomial::{
    AdvancePolynomials, AdvancePropeller, MAX_CUBIC_ADVANCE_RATIO, PropellerLoads,
};
pub use tiers::{
    AdvancePoint, AdvanceTable, CALIBRATION_DOUBLINGS, CALIBRATION_HALVINGS, Calibration,
    MAX_TABLE_POINTS, QuadraticCoefficients, RotorModel, RotorTier, advance_table, calibrate,
};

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
    /// A number outside a range other than the positive numbers.
    Range {
        /// The parameter.
        name: &'static str,
        /// The range it must be in.
        range: &'static str,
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
    /// An advance-ratio table has fewer than 2 or more than [`MAX_TABLE_POINTS`] points.
    TableLength {
        /// The number of points given.
        points: usize,
    },
    /// An advance-ratio table's point is not finite, or does not rise in advance ratio.
    TablePoint {
        /// The point, counted from 0.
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
            Self::Range { name, range, value } => {
                write!(f, "{name} must be {range}; found {value}")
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
            Self::TableLength { points } => write!(
                f,
                "an advance-ratio table needs 2 to {MAX_TABLE_POINTS} points; found {points}"
            ),
            Self::TablePoint { index } => write!(
                f,
                "advance-ratio table point {index} needs finite coefficients and an advance \
                 ratio above the point before"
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
