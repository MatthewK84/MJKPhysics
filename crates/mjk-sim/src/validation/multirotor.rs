//! The multirotor validation report of
//! [#31](https://github.com/MatthewK84/MJKPhysics/issues/31), run by
//! `mjk validate --suite multirotor`.
//!
//! It checks whole vehicles, the example quadrotor, the Crazyflie 2.x and the Holybro X500 V2,
//! wherever each has the data: hover equilibrium, the induced velocity of momentum theory, power
//! and thrust in climb, the linearity of rotor drag, step responses, saturation and endurance.
//! The studies of single models that a multirotor depends on run again, for their verdicts.
//!
//! Every limit was set before its result was known but four, which had been seen to hold: the
//! climb's least power, the endurance's, the rate steps' against [`linear`], and the 25 % that
//! the other steps' overshoot keeps. Rotor drag measured at NASA Ames is shown beside the
//! model's with no limit: the rotor measured is not one of these.
//!
//! Single rotors are solved at tier 3; vehicles fly at tier 0, which costs thousands of
//! times less.

pub mod climb;
pub mod drag;
pub mod endurance;
pub mod hover;
pub mod inflow;
pub mod linear;
pub mod models;
mod plots;
mod report;
pub mod saturation;
pub mod steps;
pub mod vehicles;

use std::fmt;

use mjk_aero::propulsion::BatteryError;
use mjk_aero::rotor::RotorError;
use mjk_core::EngineError;

use super::flight_control::FlightControlError;
use crate::allocator::AllocatorError;
use crate::config::RotorModelError;

pub use report::markdown;

/// Why the report could not run. None of these happen with the committed airframes.
#[derive(Clone, Debug)]
pub enum MultirotorError {
    /// An airframe could not be read.
    Config(EngineError),
    /// A vehicle could not be flown.
    Flight(FlightControlError),
    /// A rotor's speeds could not be found.
    Allocator(AllocatorError),
    /// A rotor model could not be built.
    Model(RotorModelError),
    /// A rotor could not be solved.
    Rotor(RotorError),
    /// A battery could not be built.
    Battery(BatteryError),
    /// An airframe lacks something its checks need.
    Missing(&'static str),
    /// A study of one model could not run.
    Study {
        /// The study.
        name: &'static str,
        /// Why.
        reason: String,
    },
}

impl fmt::Display for MultirotorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Config(error) => write!(f, "an airframe is not usable: {error}"),
            Self::Flight(error) => write!(f, "{error}"),
            Self::Allocator(error) => write!(f, "{error}"),
            Self::Model(error) => write!(f, "{error}"),
            Self::Rotor(error) => write!(f, "{error}"),
            Self::Battery(error) => write!(f, "{error}"),
            Self::Missing(what) => write!(f, "an airframe has no {what}"),
            Self::Study { name, reason } => write!(f, "the {name} study could not run: {reason}"),
        }
    }
}

impl std::error::Error for MultirotorError {}

/// One line of the pass/fail table.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Row {
    /// What is checked.
    pub topic: &'static str,
    /// The vehicle.
    pub vehicle: &'static str,
    /// The quantity compared with the limit.
    pub check: &'static str,
    /// Its value.
    pub result: String,
    /// The limit.
    pub limit: String,
    /// True if the value is within the limit.
    pub passed: bool,
}

/// Everything the report shows.
#[derive(Clone, Debug, PartialEq)]
pub struct MultirotorStudy {
    /// Every vehicle's hover.
    pub hovers: Vec<hover::Hover>,
    /// The induced velocity of each bladed rotor.
    pub inflows: Vec<inflow::Inflow>,
    /// Each bladed rotor's climb.
    pub climbs: Vec<climb::Climb>,
    /// Each bladed rotor's drag.
    pub drags: Vec<drag::Drag>,
    /// The step responses of the vehicles whose gains others tuned.
    pub steps: Vec<steps::Steps>,
    /// Every vehicle's roll at full thrust.
    pub saturations: Vec<saturation::Saturation>,
    /// The X500's endurance.
    pub endurance: endurance::Endurance,
    /// The verdicts of the studies of single models.
    pub models: Vec<models::ModelVerdict>,
}

/// The report's results.
///
/// # Errors
///
/// A [`MultirotorError`] only if a committed airframe were not usable, which tests rule out.
pub fn multirotor_study() -> Result<MultirotorStudy, MultirotorError> {
    let [example, crazyflie, x500] = vehicles::all()?;
    let rotors = collect(&[&example, &x500], |vehicle| {
        vehicles::BladedRotor::of(vehicle)
    })?;
    let tuned_by_others = [&crazyflie, &x500];
    let everyone = [&example, &crazyflie, &x500];
    Ok(MultirotorStudy {
        hovers: collect(&everyone, |vehicle| hover::hover(vehicle))?,
        inflows: collect(&rotors, inflow::inflow)?,
        climbs: collect(&rotors, climb::climb)?,
        drags: collect(&rotors, drag::drag)?,
        steps: collect(&tuned_by_others, |vehicle| steps::steps(vehicle))?,
        saturations: collect(&everyone, |vehicle| saturation::saturation(vehicle))?,
        endurance: endurance::endurance(&x500)?,
        models: models::verdicts()?,
    })
}

/// `check` of every one of `subjects`, or the first error.
fn collect<S, T>(
    subjects: &[S],
    check: impl Fn(&S) -> Result<T, MultirotorError>,
) -> Result<Vec<T>, MultirotorError> {
    subjects.iter().map(check).collect()
}

/// The pass/fail table's lines, the models' verdicts aside.
#[must_use]
pub fn rows(study: &MultirotorStudy) -> Vec<Row> {
    let mut rows: Vec<Row> = study.hovers.iter().flat_map(hover::Hover::rows).collect();
    rows.extend(study.inflows.iter().map(inflow::Inflow::row));
    rows.extend(study.climbs.iter().flat_map(climb::Climb::rows));
    rows.extend(study.drags.iter().map(drag::Drag::row));
    rows.extend(study.steps.iter().flat_map(steps::Steps::rows));
    rows.extend(
        study
            .saturations
            .iter()
            .flat_map(saturation::Saturation::rows),
    );
    rows.push(study.endurance.row());
    rows
}

/// True if every line of the table and every model's study passed.
#[must_use]
pub fn passed(study: &MultirotorStudy) -> bool {
    rows(study).iter().all(|row| row.passed) && study.models.iter().all(|model| model.passed)
}
