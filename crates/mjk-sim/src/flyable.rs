//! The two kinds of document a run can fly, a scenario and a route, and either one in flight.

use mjk_control::multirotor::PilotCommand;
use mjk_core::EngineError;
use mjk_dynamics::InputLog;

use crate::config::{
    Assertion, DocumentKind, Elevations, RouteConfig, RouteScenario, Scenario, ScenarioConfig,
    is_kind, load_route_over, load_scenario_over, parse_document,
};
use crate::flight::Craft;
use crate::flight::sensing::Readings;
use crate::loading::{Carriers, Loading};
use crate::route::{RouteSession, fly_route};
use mjk_sensors::gnss::Home;

use crate::autopilot::{Actuators, Input};
use crate::scenario::{Flown, FlyError, Session, Touchdown, fly_recorded};
use crate::snapshot::Snapshot;
use crate::telemetry::Telemetry;

/// A document that can be flown, checked and planned.
#[derive(Clone, Debug, PartialEq)]
pub enum Flyable {
    /// A multirotor's scenario.
    Scenario(Box<Scenario>),
    /// A fixed-wing aircraft's route.
    Route(Box<RouteScenario>),
}

/// The airframe file that the scenario or route in `text` names, relative to its own. It needs no
/// terrain, so a menu of many scenarios can be made without reading any; only the way the file is
/// written is checked.
///
/// # Errors
///
/// An [`EngineError`] if a field is missing, unknown or of another type.
pub fn airframe_file(document: &str, text: &str) -> Result<String, EngineError> {
    if is_kind(text, DocumentKind::Route) {
        let route = parse_document::<RouteConfig>(document, text, DocumentKind::Route);
        route.map(|own| own.airframe)
    } else {
        let scenario = parse_document::<ScenarioConfig>(document, text, DocumentKind::Scenario);
        scenario.map(|own| own.airframe)
    }
}

impl Flyable {
    /// The route in `text` if its header names one, and otherwise the scenario.
    ///
    /// # Errors
    ///
    /// As [`load_route`](crate::config::load_route) and
    /// [`load_scenario`](crate::config::load_scenario).
    pub fn load(document: &str, text: &str) -> Result<Self, EngineError> {
        Self::load_over(document, text, None)
    }

    /// As [`Flyable::load`], over the `terrain` in the file that `text` names
    /// ([`terrain_file`](crate::config::terrain_file)), if it names one.
    ///
    /// # Errors
    ///
    /// As [`load_route_over`] and [`load_scenario_over`].
    pub fn load_over(
        document: &str,
        text: &str,
        terrain: Option<&Elevations>,
    ) -> Result<Self, EngineError> {
        if is_kind(text, DocumentKind::Route) {
            let route = load_route_over(document, text, terrain);
            route.map(|own| Self::Route(Box::new(own)))
        } else {
            let scenario = load_scenario_over(document, text, terrain);
            scenario.map(|own| Self::Scenario(Box::new(own)))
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

    /// What a run must show.
    #[must_use]
    pub fn assertions(&self) -> &[Assertion] {
        match self {
            Self::Scenario(scenario) => &scenario.assertions,
            Self::Route(route) => &route.assertions,
        }
    }

    /// Where on the earth it is, if its sensors run.
    #[must_use]
    pub const fn home(&self) -> Option<Home> {
        match self {
            Self::Scenario(scenario) => scenario.sensors,
            Self::Route(route) => route.sensors,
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

    /// The same with `seed` as its master seed, or with its own if there is none.
    #[must_use]
    pub fn seeded(mut self, seed: Option<u64>) -> Self {
        let own = match &mut self {
            Self::Scenario(scenario) => &mut scenario.seed,
            Self::Route(route) => &mut route.seed,
        };
        *own = seed.unwrap_or(*own);
        self
    }

    /// Physics steps in the run.
    #[must_use]
    pub const fn ticks(&self) -> u64 {
        match self {
            Self::Scenario(scenario) => scenario.ticks,
            Self::Route(route) => route.ticks,
        }
    }

    /// Flies it with `airframe` from start to end, or a scenario for `ticks` with the
    /// `inputs` of a pilot or an autopilot, which a route has none of.
    ///
    /// # Errors
    ///
    /// As [`fly_route`] and [`fly_recorded`].
    pub fn fly<'a>(
        &self,
        craft: impl Into<Craft<'a>>,
        inputs: &InputLog<Input>,
        ticks: u64,
    ) -> Result<Flown, FlyError> {
        match self {
            Self::Scenario(scenario) => fly_recorded(scenario, craft, inputs, ticks),
            Self::Route(route) => fly_route(route, craft),
        }
    }
}

/// A scenario or a route in flight, for a front end that draws whichever it is given.
pub enum AnySession {
    /// A multirotor's.
    Scenario(Box<Session>),
    /// A fixed-wing aircraft's.
    Route(Box<RouteSession>),
}

impl AnySession {
    /// `flyable` with `airframe` at tick 0.
    ///
    /// # Errors
    ///
    /// As [`Session::new`] and [`RouteSession::new`].
    pub fn new<'a>(flyable: &Flyable, craft: impl Into<Craft<'a>>) -> Result<Self, FlyError> {
        match flyable {
            Flyable::Scenario(scenario) => {
                Session::new(scenario, craft).map(|own| Self::Scenario(Box::new(own)))
            }
            Flyable::Route(route) => {
                RouteSession::new(route, craft).map(|own| Self::Route(Box::new(own)))
            }
        }
    }

    /// Advances by `ticks`, or by as many as are left, and returns how many were flown.
    ///
    /// # Errors
    ///
    /// As [`Session::step`] and [`RouteSession::step`].
    pub fn step(&mut self, ticks: u32) -> Result<u32, FlyError> {
        match self {
            Self::Scenario(session) => session.step(ticks),
            Self::Route(session) => session.step(ticks),
        }
    }

    /// Hands a multirotor to the pilot, as [`Session::command`].
    ///
    /// # Errors
    ///
    /// As [`Session::command`], and [`FlyError::Unpiloted`] for a route.
    pub fn command(&mut self, command: PilotCommand) -> Result<(), FlyError> {
        self.give(Input::Pilot(command))
    }

    /// Has a multirotor's motors do what an autopilot outside the engine says, as [`Session::drive`].
    ///
    /// # Errors
    ///
    /// As [`Session::drive`], and [`FlyError::Unpiloted`] for a route.
    pub fn drive(&mut self, outputs: &Actuators) -> Result<(), FlyError> {
        self.give(Input::Autopilot(*outputs))
    }

    /// Gives a multirotor `input`, as [`Session::give`].
    ///
    /// # Errors
    ///
    /// As [`Session::give`], and [`FlyError::Unpiloted`] for a route.
    pub fn give(&mut self, input: Input) -> Result<(), FlyError> {
        match self {
            Self::Scenario(session) => session.give(input),
            Self::Route(_) => Err(FlyError::Unpiloted),
        }
    }

    /// What a pilot or an autopilot has given the flight so far; none for a route.
    #[must_use]
    pub fn inputs(&self) -> Option<&InputLog<Input>> {
        match self {
            Self::Scenario(session) => Some(session.inputs()),
            Self::Route(_) => None,
        }
    }

    /// The flight so far, as recorded.
    #[must_use]
    pub fn flown(&self) -> Flown {
        match self {
            Self::Scenario(session) => session.flown(),
            Self::Route(session) => session.flown(),
        }
    }

    /// Where a piloted flight came down, once it has.
    #[must_use]
    pub fn touchdown(&self) -> Option<Touchdown> {
        match self {
            Self::Scenario(session) => session.touchdown(),
            Self::Route(_) => None,
        }
    }

    /// The state now.
    #[must_use]
    pub fn snapshot(&self) -> Snapshot {
        match self {
            Self::Scenario(session) => session.snapshot(),
            Self::Route(session) => session.snapshot(),
        }
    }

    /// Where the rotors and the main wing, if it has one, carry their thrust and lift now.
    #[must_use]
    pub fn loading(&self, carriers: &Carriers) -> Loading {
        match self {
            Self::Scenario(session) => session.loading(carriers),
            Self::Route(session) => session.loading(carriers),
        }
    }

    /// What the sensors read now, if the scenario or route has them run.
    #[must_use]
    pub fn readings(&self) -> Option<&Readings> {
        match self {
            Self::Scenario(session) => session.readings(),
            Self::Route(session) => session.readings(),
        }
    }

    /// What the instruments show now.
    #[must_use]
    pub fn telemetry(&self) -> Telemetry {
        match self {
            Self::Scenario(session) => session.telemetry(),
            Self::Route(session) => session.telemetry(),
        }
    }

    /// True once the flight is over.
    #[must_use]
    pub fn finished(&self) -> bool {
        match self {
            Self::Scenario(session) => session.finished(),
            Self::Route(session) => session.finished(),
        }
    }

    /// The fingerprint of the state now.
    #[must_use]
    pub fn state_hash(&self) -> u64 {
        match self {
            Self::Scenario(session) => session.state_hash(),
            Self::Route(session) => session.state_hash(),
        }
    }
}
