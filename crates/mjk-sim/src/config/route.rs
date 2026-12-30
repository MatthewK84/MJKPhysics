//! Route documents ([#49](https://github.com/MatthewK84/MJKPhysics/issues/49)): a fixed-wing
//! airframe, the route it flies, and what the run must show.
//!
//! The route is planned when the document loads, so one that cannot be flown is an error naming
//! its step. The flight begins trimmed in the air on the route's first leg.

use mjk_control::fixed_wing::{Route, RouteError, RouteStep, TurnLimits};
use mjk_core::{EngineError, FieldPath};
use mjk_env::G0_M_S2;
use mjk_math::{Vec3, World};
use mjk_sensors::gnss::Home;
use serde::Deserialize;

use super::dispersion::{DispersionsConfig, check_dispersions};
use super::document::{DocumentKind, parse_document};
use super::ground::{Ground, GroundConfig, check_above};
use super::home::{HomeConfig, sensed_from};
use super::launch::{Launch, LaunchConfig};
use super::obstacle::{Obstacle, ObstacleConfig, obstacles};
use super::scenario::{Assertion, Check, check_named, checked, limit, run_ticks};
use super::terrain::Elevations;
use super::wind::{Wind, WindConfig};
use crate::analysis::turn_limits;
use crate::validation::determinism::MASTER_SEED;

/// How sharply a route may turn.
pub const ROUTE_LIMITS: TurnLimits = turn_limits(G0_M_S2);

/// A route document as written.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RouteConfig {
    /// The schema version, checked before the rest is read.
    pub schema_version: i64,
    /// `"route"`, checked before the rest is read.
    pub kind: String,
    /// The route's name, which run logs carry.
    pub name: String,
    /// The airframe file, relative to the route file.
    pub airframe: String,
    /// The master seed of every random stream; [`MASTER_SEED`] if absent.
    pub seed: Option<u64>,
    /// How long the run lasts, s.
    pub duration_s: f64,
    /// Where the aircraft starts, flying level along the first leg: north, east, down, m.
    pub start_m: [f64; 3],
    /// The airspeed at the start, which the controller is designed for, m/s.
    pub airspeed_m_s: f64,
    /// The steps, in order.
    pub route: Vec<RouteStepConfig>,
    /// The wind; still air if absent.
    pub wind: Option<WindConfig>,
    /// The ground the aircraft can touch; none if absent.
    pub ground: Option<GroundConfig>,
    /// What stands in the way.
    #[serde(default)]
    pub obstacles: Vec<ObstacleConfig>,
    /// How it gets into the air; it starts in trimmed flight if absent.
    pub launch: Option<LaunchConfig>,
    /// True if the airframe's sensors run; they do not if absent. They never change the flight.
    #[serde(default)]
    pub sensors: bool,
    /// Where on the earth the origin is; where PX4's simulation starts, at sea level, if absent.
    pub home: Option<HomeConfig>,
    /// What varies from run to run in a batch; one flight on its own ignores it.
    pub dispersions: Option<DispersionsConfig>,
    /// What the run must show.
    #[serde(default)]
    pub assertions: Vec<RouteAssertionConfig>,
}

/// A step of the route: one key naming its kind.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum RouteStepConfig {
    /// Fly past a point.
    Waypoint {
        /// The point: north, east, down, m.
        position_m: [f64; 3],
        /// The airspeed on the way there and from then on, m/s; unchanged if absent.
        airspeed_m_s: Option<f64>,
    },
    /// Circle a center at its height.
    Loiter {
        /// The center: north, east, down, m.
        center_m: [f64; 3],
        /// The radius, m.
        radius_m: f64,
        /// At least how many turns, clockwise from above when positive; clockwise for good if
        /// absent.
        turns: Option<f64>,
        /// The airspeed on the way there and from then on, m/s; unchanged if absent.
        airspeed_m_s: Option<f64>,
    },
    /// Fly back to the start and circle it for good, clockwise, at its height.
    ReturnToLaunch {
        /// The radius, m.
        radius_m: f64,
    },
}

impl RouteStepConfig {
    /// The step this asks for, in a route that starts at `start_m`.
    fn step(&self, start_m: Vec3<World>) -> RouteStep {
        match *self {
            Self::Waypoint {
                position_m,
                airspeed_m_s,
            } => RouteStep::Waypoint {
                position_m: Vec3::from_array(position_m),
                airspeed_m_s,
            },
            Self::Loiter {
                center_m,
                radius_m,
                turns,
                airspeed_m_s,
            } => RouteStep::Loiter {
                center_m: Vec3::from_array(center_m),
                radius_m,
                turns: turns.map(f64::abs),
                clockwise: !turns.is_some_and(f64::is_sign_negative),
                airspeed_m_s,
            },
            Self::ReturnToLaunch { radius_m } => RouteStep::Loiter {
                center_m: start_m,
                radius_m,
                turns: None,
                clockwise: true,
                airspeed_m_s: None,
            },
        }
    }
}

/// A check on every tick of a window of the run: one key naming its kind.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum RouteAssertionConfig {
    /// The aircraft stays near the vertical plane, or cylinder, of its leg.
    CrossTrack {
        /// The largest distance allowed, m.
        max_m: f64,
        /// The window's start, s; the run's start if absent.
        from_s: Option<f64>,
        /// The window's end, s; the run's end if absent.
        to_s: Option<f64>,
    },
    /// The aircraft stays near its leg's height.
    Height {
        /// The largest difference allowed, m.
        max_m: f64,
        /// The window's start, s; the run's start if absent.
        from_s: Option<f64>,
        /// The window's end, s; the run's end if absent.
        to_s: Option<f64>,
    },
    /// The aircraft stays near its leg's airspeed.
    Airspeed {
        /// The largest difference allowed, m/s.
        max_m_s: f64,
        /// The window's start, s; the run's start if absent.
        from_s: Option<f64>,
        /// The window's end, s; the run's end if absent.
        to_s: Option<f64>,
    },
}

impl RouteAssertionConfig {
    /// The assertion, checked, for a run of `duration_s`.
    fn resolve(
        &self,
        document: &str,
        path: &FieldPath,
        duration_s: f64,
    ) -> Result<Assertion, EngineError> {
        let (name, field, value, window) = match *self {
            Self::CrossTrack {
                max_m,
                from_s,
                to_s,
            } => ("cross_track", "max_m", max_m, (from_s, to_s)),
            Self::Height {
                max_m,
                from_s,
                to_s,
            } => ("height", "max_m", max_m, (from_s, to_s)),
            Self::Airspeed {
                max_m_s,
                from_s,
                to_s,
            } => ("airspeed", "max_m_s", max_m_s, (from_s, to_s)),
        };
        let own = path.key(name);
        checked(document, &own, window, duration_s, || {
            let most = limit(document, &own.key(field), value, f64::MAX)?;
            Ok(match self {
                Self::CrossTrack { .. } => Check::CrossTrack { max_m: most },
                Self::Height { .. } => Check::Height { max_m: most },
                Self::Airspeed { .. } => Check::Airspeed { max_m_s: most },
            })
        })
    }
}

/// A route document, checked, with its route planned.
#[derive(Clone, Debug, PartialEq)]
pub struct RouteScenario {
    /// The route's name.
    pub name: String,
    /// The airframe file, relative to the route file, as written.
    pub airframe: String,
    /// The master seed of every random stream.
    pub seed: u64,
    /// Physics steps in the run.
    pub ticks: u64,
    /// Where the aircraft starts, world axes, m.
    pub start_m: Vec3<World>,
    /// The airspeed at the start, m/s.
    pub airspeed_m_s: f64,
    /// The route, planned.
    pub route: Route,
    /// The wind; still air if none.
    pub wind: Option<Wind>,
    /// The ground the aircraft can touch, if there is any.
    pub ground: Option<Ground>,
    /// What stands in the way.
    pub obstacles: Vec<Obstacle>,
    /// How it gets into the air; it starts in trimmed flight if none.
    pub launch: Option<Launch>,
    /// Where on the earth the origin is, if the airframe's sensors run.
    pub sensors: Option<Home>,
    /// The assertions, in the order written.
    pub assertions: Vec<Assertion>,
}

/// Parses, checks and plans a route document, as [`load_scenario`](super::load_scenario) does a
/// scenario.
///
/// # Errors
///
/// Returns [`EngineError::Config`] naming the exact field for invalid TOML, an unsupported or
/// missing header, a missing, unknown or mistyped field, an empty name, a duration that is not
/// positive or too long, a route that cannot be planned, a wind the models refuse, or an assertion with an unusable limit
/// or window.
pub fn load_route(document: &str, text: &str) -> Result<RouteScenario, EngineError> {
    load_route_over(document, text, None)
}

/// As [`load_route`], over the `terrain` in the file that the route names
/// ([`terrain_file`](super::terrain_file)), if it names one.
///
/// # Errors
///
/// As [`load_route`], and if the route names a terrain file and there is no `terrain`, or its origin
/// is not on it.
pub fn load_route_over(
    document: &str,
    text: &str,
    terrain: Option<&Elevations>,
) -> Result<RouteScenario, EngineError> {
    let config: RouteConfig = parse_document(document, text, DocumentKind::Route)?;
    config.resolve(document, terrain)
}

impl RouteConfig {
    /// The route, checked and planned.
    ///
    /// # Errors
    ///
    /// As [`load_route`], after parsing.
    pub fn resolve(
        &self,
        document: &str,
        terrain: Option<&Elevations>,
    ) -> Result<RouteScenario, EngineError> {
        check_named(document, "name", &self.name)?;
        check_named(document, "airframe", &self.airframe)?;
        check_dispersions(document, self.dispersions.as_ref())?;
        let ticks = run_ticks(document, self.duration_s)?;
        let launch = self.launch(document)?;
        let start_m = Vec3::from_array(self.start_m);
        let steps: Vec<RouteStep> = self.route.iter().map(|step| step.step(start_m)).collect();
        let route = Route::plan(start_m, &steps, self.airspeed_m_s, &ROUTE_LIMITS)
            .map_err(|error| plan_error(document, error))?;
        let wind = self
            .wind
            .as_ref()
            .map(|wind| wind.resolve(document, self.duration_s))
            .transpose()?;
        let ground = self.ground(document, terrain)?;
        let checks = self.assertions.iter().enumerate();
        let assertions = checks.map(|(index, config)| {
            let path = FieldPath::root().key("assertions").index(index);
            config.resolve(document, &path, self.duration_s)
        });
        Ok(RouteScenario {
            name: self.name.clone(),
            airframe: self.airframe.clone(),
            seed: self.seed.unwrap_or(MASTER_SEED),
            ticks,
            start_m,
            airspeed_m_s: self.airspeed_m_s,
            route,
            wind,
            ground,
            obstacles: obstacles(document, &self.obstacles, start_m)?,
            launch,
            sensors: sensed_from(document, self.sensors, self.home.as_ref())?,
            assertions: assertions.collect::<Result<Vec<Assertion>, EngineError>>()?,
        })
    }
}

impl RouteConfig {
    /// The ground, checked.
    fn ground(
        &self,
        document: &str,
        terrain: Option<&Elevations>,
    ) -> Result<Option<Ground>, EngineError> {
        let own = self.ground.as_ref();
        let ground = own.map(|own| own.resolve(document, terrain)).transpose()?;
        check_above(document, ground.as_ref(), Vec3::from_array(self.start_m))?;
        if ground.as_ref().is_some_and(|found| found.standing) {
            let path = FieldPath::root().key("ground").key("standing");
            let reason = "only a multirotor starts standing; an aircraft takes a `[launch]`";
            return Err(EngineError::config(document, path, reason));
        }
        Ok(ground)
    }

    /// The launch, checked. An aircraft that starts at the ground cannot come home to its start.
    fn launch(&self, document: &str) -> Result<Option<Launch>, EngineError> {
        let own = self.launch.as_ref();
        let launch = own.map(|own| own.resolve(document)).transpose()?;
        let is_home =
            |step: &RouteStepConfig| matches!(step, RouteStepConfig::ReturnToLaunch { .. });
        if let Some(index) = launch.and_then(|_| self.route.iter().position(is_home)) {
            let path = FieldPath::root().key("route").index(index);
            let reason =
                "it would circle at the launcher's height; use `loiter` with a height to fly at";
            return Err(EngineError::config(document, path, reason));
        }
        Ok(launch)
    }
}

fn plan_error(document: &str, error: RouteError) -> EngineError {
    let root = FieldPath::root();
    let path = match error {
        RouteError::Start => root.key("start_m"),
        RouteError::Airspeed => root.key("airspeed_m_s"),
        RouteError::Empty => root.key("route"),
        RouteError::Step { index, .. } => root.key("route").index(index),
    };
    EngineError::config(document, path, error.reason())
}
