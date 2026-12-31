//! The Skywalker X8 study ([#51](https://github.com/MatthewK84/MJKPhysics/issues/51)): both X8
//! files against the equations of their papers, and the flight-identified one against the steady
//! flight, the linear model and the poles that its paper publishes (Løw-Hansen and others, 2025).

mod equations;
mod flight;
mod report;

use std::fmt;

use mjk_core::EngineError;
use mjk_env::EnvironmentError;
use mjk_math::Complex;

pub use equations::{ALPHAS_DEG, BETAS_DEG, COEFFICIENTS, CoefficientCheck, REST};
pub use flight::{INPUTS, PublishedFlight, ROWS, SteadyFlight, SteadyValue};
pub use report::markdown;

use crate::config::{Airframe, load_airframe};
use crate::flight::fixed_wing::AircraftError;

/// The most a coefficient may differ from its paper's equation: rounding.
pub const COEFFICIENT_LIMIT: f64 = 1e-13;

/// The most an angle of the steady flight may differ from the published one, degrees: the paper's
/// coefficients have two or three digits, and the last one of the rolling moment's alone moves the
/// aileron by 0.3°.
pub const ANGLE_LIMIT_DEG: f64 = 0.7;

/// The most the throttle may differ, percent.
pub const THROTTLE_LIMIT_PERCENT: f64 = 2.0;

/// How far an entry of the linear model may be from the published one: this much, for entries
/// printed to two decimals,
pub const ENTRY_LIMIT: f64 = 0.05;

/// and this share of it, for an air density that is not published and inputs of two or three
/// digits.
pub const ENTRY_SHARE: f64 = 0.04;

/// The most a pole's frequency or damping may differ from the published one, as a share.
pub const POLE_SHARE: f64 = 0.05;

/// A pole of the published linear model and the engine's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pole {
    /// The motion it belongs to.
    pub name: &'static str,
    /// Tables 10 and 11 of the paper.
    pub published: Complex,
    /// The engine's, in the same wind.
    pub found: Complex,
}

impl Pole {
    /// How far the engine's is from the published one, as a share of it.
    #[must_use]
    pub fn gap(&self) -> f64 {
        let apart = libm::hypot(
            self.found.re - self.published.re,
            self.found.im - self.published.im,
        );
        apart / libm::hypot(self.published.re, self.published.im)
    }

    /// True if the gap is within [`POLE_SHARE`].
    #[must_use]
    pub fn passed(&self) -> bool {
        self.gap() <= POLE_SHARE
    }
}

/// An entry of the published linear model and the engine's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Entry {
    /// The paper's equation 44.
    pub published: f64,
    /// The engine's.
    pub found: f64,
    /// False if the engine's is only reported.
    pub limited: bool,
}

impl Entry {
    /// The most the two may differ.
    #[must_use]
    pub fn limit(&self) -> f64 {
        ENTRY_LIMIT + ENTRY_SHARE * self.published.abs()
    }

    /// True if the two agree, or need not.
    #[must_use]
    pub fn passed(&self) -> bool {
        !self.limited || (self.found - self.published).abs() <= self.limit()
    }
}

/// The study's results.
#[derive(Clone, Debug, PartialEq)]
pub struct SkywalkerStudy {
    /// Each file's coefficients against its paper's equations.
    pub coefficients: Vec<CoefficientCheck>,
    /// The flight-identified aircraft in the published flight.
    pub flight: PublishedFlight,
}

/// Why the study could not run.
#[derive(Debug)]
pub enum SkywalkerError {
    /// An airframe does not load, or a solver finds nothing.
    Engine(EngineError),
    /// An airframe does not make an aircraft.
    Aircraft(AircraftError),
    /// The air at the published height.
    Air(EnvironmentError),
    /// A file or a state lacks something the study needs.
    Missing(&'static str),
}

impl fmt::Display for SkywalkerError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Engine(error) => write!(f, "{error}"),
            Self::Aircraft(error) => write!(f, "{error}"),
            Self::Air(error) => write!(f, "{error}"),
            Self::Missing(what) => write!(f, "there is no {what}"),
        }
    }
}

impl From<EngineError> for SkywalkerError {
    fn from(error: EngineError) -> Self {
        Self::Engine(error)
    }
}

/// The X8 identified from flights.
fn flown() -> Result<Airframe, EngineError> {
    let text = include_str!("../../../../airframes/skywalker-x8.toml");
    load_airframe("skywalker-x8.toml", text).map(|loaded| loaded.airframe)
}

/// The X8 measured in a wind tunnel.
fn measured() -> Result<Airframe, EngineError> {
    let text = include_str!("../../../../airframes/skywalker-x8-2018.toml");
    load_airframe("skywalker-x8-2018.toml", text).map(|loaded| loaded.airframe)
}

/// Runs the study.
///
/// # Errors
///
/// A [`SkywalkerError`], which the tests rule out.
pub fn skywalker_study() -> Result<SkywalkerStudy, SkywalkerError> {
    let (recent, first) = (flown()?, measured()?);
    Ok(SkywalkerStudy {
        coefficients: vec![
            equations::check("Løw-Hansen and others, 2025", &recent, equations::flown)?,
            equations::check("Gryte and others, 2018", &first, equations::measured)?,
        ],
        flight: PublishedFlight::fly(&recent)?,
    })
}

/// True if everything with a limit is within it.
#[must_use]
pub fn passed(study: &SkywalkerStudy) -> bool {
    let entries = study.flight.a.iter().chain(&study.flight.b).flatten();
    study.coefficients.iter().all(CoefficientCheck::passed)
        && entries.copied().all(|entry| entry.passed())
        && study.flight.steady.values.iter().all(SteadyValue::passed)
        && study.flight.poles.iter().all(Pole::passed)
}
