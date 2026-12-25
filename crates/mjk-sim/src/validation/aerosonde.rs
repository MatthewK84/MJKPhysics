//! The Aerosonde study ([#50](https://github.com/MatthewK84/MJKPhysics/issues/50)): the
//! textbook's aircraft against numbers from a program written apart from the engine, in steady
//! flight, by its linear models and natural motions, and through doublets of its controls.

mod compare;
mod reference;
mod report;

use std::fmt;

use mjk_core::EngineError;
use mjk_dynamics::RateError;

pub use compare::{DoubletCheck, FlightCheck, SAMPLE_S, YawDamper, textbook_plant};
pub use reference::{Doublet, Flight, Reference};
pub use report::{doublets_svg, markdown};

use crate::flight::fixed_wing::AircraftError;

/// The most a number may differ from the reference's, as a share of it (issue #50).
pub const LIMIT: f64 = 1e-3;

/// The study's results.
#[derive(Clone, Debug, PartialEq)]
pub struct AerosondeStudy {
    /// The steady flights with their linear models.
    pub flights: Vec<FlightCheck>,
    /// What the textbook derives from the linear model of the first.
    pub yaw_damper: YawDamper,
    /// The answers to doublets.
    pub doublets: Vec<DoubletCheck>,
}

/// Why the study could not run.
#[derive(Debug)]
pub enum AerosondeError {
    /// The reference file does not read.
    Reference(String),
    /// The airframe does not load, or a solver finds nothing.
    Engine(EngineError),
    /// The airframe does not make an aircraft.
    Aircraft(AircraftError),
    /// The simulation does not start.
    World(RateError),
    /// The reference lacks something the study needs.
    Missing(&'static str),
}

impl fmt::Display for AerosondeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Reference(reason) => write!(f, "the reference does not read: {reason}"),
            Self::Engine(error) => write!(f, "{error}"),
            Self::Aircraft(error) => write!(f, "{error}"),
            Self::World(error) => write!(f, "{error}"),
            Self::Missing(what) => write!(f, "there is no {what}"),
        }
    }
}

impl From<EngineError> for AerosondeError {
    fn from(error: EngineError) -> Self {
        Self::Engine(error)
    }
}

/// Runs the study.
///
/// # Errors
///
/// An [`AerosondeError`], which the tests rule out.
pub fn aerosonde_study() -> Result<AerosondeStudy, AerosondeError> {
    let reference = Reference::published()?;
    let plant = textbook_plant()?;
    let flights = reference.flights.iter();
    let flights: Vec<FlightCheck> = flights
        .map(|flight| FlightCheck::run(&plant, flight))
        .collect::<Result<_, _>>()?;
    let level = flights
        .first()
        .ok_or(AerosondeError::Missing("flight in the reference"))?;
    let yaw_damper = YawDamper::of(&plant, level)?;
    let doublets = reference.doublets.iter();
    let doublets = doublets
        .map(|doublet| DoubletCheck::run(&plant, level, doublet))
        .collect::<Result<_, _>>()?;
    Ok(AerosondeStudy {
        flights,
        yaw_damper,
        doublets,
    })
}

/// True if every number is within [`LIMIT`] and the yaw damper rounds to the textbook's.
#[must_use]
pub fn passed(study: &AerosondeStudy) -> bool {
    study.flights.iter().all(FlightCheck::passed)
        && study.yaw_damper.passed()
        && study.doublets.iter().all(DoubletCheck::passed)
}
