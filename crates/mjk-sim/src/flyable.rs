//! The two kinds of document a run can fly: a scenario and a route.

use mjk_control::multirotor::PilotCommand;
use mjk_core::EngineError;
use mjk_dynamics::InputLog;

use crate::config::{
    Airframe, DocumentKind, RouteScenario, Scenario, is_kind, load_route, load_scenario,
};
use crate::route::fly_route;
use crate::scenario::{Flown, FlyError, fly_recorded};

/// A document that can be flown, checked and planned.
#[derive(Clone, Debug, PartialEq)]
pub enum Flyable {
    /// A multirotor's scenario.
    Scenario(Box<Scenario>),
    /// A fixed-wing aircraft's route.
    Route(Box<RouteScenario>),
}

impl Flyable {
    /// The route in `text` if its header names one, and otherwise the scenario.
    ///
    /// # Errors
    ///
    /// As [`load_route`] and [`load_scenario`].
    pub fn load(document: &str, text: &str) -> Result<Self, EngineError> {
        if is_kind(text, DocumentKind::Route) {
            load_route(document, text).map(|route| Self::Route(Box::new(route)))
        } else {
            load_scenario(document, text).map(|scenario| Self::Scenario(Box::new(scenario)))
        }
    }

    /// Its name.
    #[must_use]
    pub fn name(&self) -> &str {
        match self {
            Self::Scenario(scenario) => &scenario.name,
            Self::Route(route) => &route.name,
        }
    }

    /// The airframe file it names, relative to its own.
    #[must_use]
    pub fn airframe(&self) -> &str {
        match self {
            Self::Scenario(scenario) => &scenario.airframe,
            Self::Route(route) => &route.airframe,
        }
    }

    /// Its master seed.
    #[must_use]
    pub const fn seed(&self) -> u64 {
        match self {
            Self::Scenario(scenario) => scenario.seed,
            Self::Route(route) => route.seed,
        }
    }

    /// Physics steps in the run.
    #[must_use]
    pub const fn ticks(&self) -> u64 {
        match self {
            Self::Scenario(scenario) => scenario.ticks,
            Self::Route(route) => route.ticks,
        }
    }

    /// Flies it with `airframe` from start to end, or a scenario for `ticks` with a pilot's
    /// `commands`, which a route has none of.
    ///
    /// # Errors
    ///
    /// As [`fly_route`] and [`fly_recorded`].
    pub fn fly(
        &self,
        airframe: &Airframe,
        commands: &InputLog<PilotCommand>,
        ticks: u64,
    ) -> Result<Flown, FlyError> {
        match self {
            Self::Scenario(scenario) => fly_recorded(scenario, airframe, commands, ticks),
            Self::Route(route) => fly_route(route, airframe),
        }
    }
}
