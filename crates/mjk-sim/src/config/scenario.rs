//! Scenario documents ([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)): the airframe
//! to fly, where it starts, the mission, what happens to it on the way, and what the run must
//! show.
//!
//! The mission is planned into a minimum-snap trajectory when the document loads, so a mission
//! that cannot be flown is an error naming its step. Times become ticks of the
//! [`PHYSICS_HZ`] clock: an event, or the edge of an assertion's window, falls on the first
//! tick at or after its time.

use std::fmt;

use mjk_aero::rotor::RotorTier;
use mjk_control::multirotor::{Primitive, Trajectory, TrajectoryError};
use mjk_core::{EngineError, FieldPath};
use mjk_math::{Body, Vec3, World};
use mjk_sensors::gnss::Home;
use serde::Deserialize;

use super::dispersion::{DispersionsConfig, check_dispersions};
use super::document::{DocumentKind, parse_document};
use super::fault::{
    CellFailureConfig, EscDesyncConfig, Fault, MotorFailureConfig, PropellerDamageConfig,
};
use super::ground::{Ground, GroundConfig, check_above};
use super::home::{HomeConfig, sensed_from};
use super::inflow::InflowKind;
use super::obstacle::{Obstacle, ObstacleConfig, obstacles};
use super::payload::{Payload, PayloadConfig, check_clear};
use super::rotor_model::needs_oblique;
use super::sensor_fault::SensorFaultConfig;
use super::terrain::Elevations;
use super::wind::{Wind, WindConfig};
use crate::validation::determinism::{MASTER_SEED, PHYSICS_HZ};

/// The longest run a scenario may ask for, s.
pub const MAX_DURATION_S: f64 = 600.0;

/// How far past a tick a time may land and still count as on it, in ticks: far above the
/// rounding error of a time times the rate, and far below a tick.
const TICK_TOLERANCE: f64 = 1e-6;

/// How far from the ground the start of a standing vehicle may be written, m.
const ON_GROUND_M: f64 = 0.01;

/// The largest whole number of ticks a time may become.
const MAX_TICKS: f64 = 1e12;

/// A scenario document as written.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScenarioConfig {
    /// The schema version, checked before the rest is read.
    pub schema_version: i64,
    /// `"scenario"`, checked before the rest is read.
    pub kind: String,
    /// The scenario's name, which run logs carry.
    pub name: String,
    /// The airframe file, relative to the scenario file.
    pub airframe: String,
    /// The rotor model every rotor flies with, named as an airframe file names a tier; the
    /// model each propeller names if absent.
    pub rotor_model: Option<String>,
    /// How every rotor's induced flow follows its loads, named as an airframe file names it; as
    /// each propeller names if absent.
    pub rotor_inflow: Option<String>,
    /// The master seed of every random stream; [`MASTER_SEED`] if absent.
    pub seed: Option<u64>,
    /// How long the run lasts, s.
    pub duration_s: f64,
    /// Where the vehicle starts, hovering level and facing north: north, east, down, m.
    pub start_m: [f64; 3],
    /// The speed the planner sizes each leg for, m/s.
    pub cruise_m_s: f64,
    /// The mission's steps, in order.
    pub mission: Vec<StepConfig>,
    /// The wind; still air if absent.
    pub wind: Option<WindConfig>,
    /// The ground the vehicle can touch; none if absent.
    pub ground: Option<GroundConfig>,
    /// The load on a rope under the vehicle; none if absent.
    pub payload: Option<PayloadConfig>,
    /// What stands in the way.
    #[serde(default)]
    pub obstacles: Vec<ObstacleConfig>,
    /// True if propellers strike and parts come off, as the airframe's `[crash]` says; as if true
    /// if absent with obstacles, and as if false without.
    pub breakable: Option<bool>,
    /// True if the airframe's sensors run; they do not if absent. They never change the flight.
    #[serde(default)]
    pub sensors: bool,
    /// Where on the earth the origin is; where PX4's simulation starts, at sea level, if absent.
    pub home: Option<HomeConfig>,
    /// What varies from run to run in a batch; one flight on its own ignores it.
    pub dispersions: Option<DispersionsConfig>,
    /// What happens to the vehicle on the way, in time order.
    #[serde(default)]
    pub events: Vec<EventConfig>,
    /// What the run must show.
    #[serde(default)]
    pub assertions: Vec<AssertionConfig>,
}

/// A step of the mission: one key naming its kind.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum StepConfig {
    /// Climb straight up to a height above the ground.
    Takeoff {
        /// The height, m.
        altitude_m: f64,
    },
    /// Fly to a point.
    Waypoint {
        /// The point: north, east, down, m.
        position_m: [f64; 3],
        /// The heading there, degrees clockwise from north; the heading is kept if absent.
        yaw_deg: Option<f64>,
        /// True to come to rest there; the vehicle passes through if absent.
        #[serde(default)]
        stop: bool,
    },
    /// Stop and stay.
    Hold {
        /// How long, s.
        duration_s: f64,
    },
    /// Circle a center at its height.
    Orbit {
        /// The center: north, east, down, m.
        center_m: [f64; 3],
        /// The radius, m.
        radius_m: f64,
        /// Turns, clockwise from above when positive.
        turns: f64,
    },
    /// Descend straight down to the ground and stop there.
    Land {},
}

impl StepConfig {
    /// The mission primitive this step asks for.
    fn primitive(&self) -> Primitive {
        match *self {
            Self::Takeoff { altitude_m } => Primitive::Takeoff { altitude_m },
            Self::Waypoint {
                position_m,
                yaw_deg,
                stop,
            } => Primitive::Waypoint {
                position_m: Vec3::from_array(position_m),
                yaw_rad: yaw_deg.map(f64::to_radians),
                stop,
            },
            Self::Hold { duration_s } => Primitive::Hold { duration_s },
            Self::Orbit {
                center_m,
                radius_m,
                turns,
            } => Primitive::Orbit {
                center_m: Vec3::from_array(center_m),
                radius_m,
                turns,
            },
            Self::Land {} => Primitive::Land,
        }
    }
}

/// Something done to the vehicle at a time: one key naming its kind.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum EventConfig {
    /// Add a velocity, as a gust or a collision would.
    Push {
        /// When, s.
        time_s: f64,
        /// The velocity added: north, east, down, m/s.
        velocity_m_s: [f64; 3],
    },
    /// Turn the vehicle about one of its own axes.
    Knock {
        /// When, s.
        time_s: f64,
        /// The axis, body axes; any length but zero.
        axis: [f64; 3],
        /// The angle, degrees, right-handed about the axis.
        angle_deg: f64,
    },
    /// A motor fails.
    MotorFailure(MotorFailureConfig),
    /// A propeller loses a part of its blades, or all of them.
    PropellerDamage(PropellerDamageConfig),
    /// An ESC loses track of its motor for a while.
    EscDesync(EscDesyncConfig),
    /// Cells of the battery fail.
    CellFailure(CellFailureConfig),
    /// A sensor fails.
    SensorFault(SensorFaultConfig),
}

impl EventConfig {
    fn name(&self) -> &'static str {
        match self {
            Self::Push { .. } => "push",
            Self::Knock { .. } => "knock",
            Self::MotorFailure(_) => "motor_failure",
            Self::PropellerDamage(_) => "propeller_damage",
            Self::EscDesync(_) => "esc_desync",
            Self::CellFailure(_) => "cell_failure",
            Self::SensorFault(_) => "sensor_fault",
        }
    }

    fn time_s(&self) -> f64 {
        match self {
            Self::Push { time_s, .. } | Self::Knock { time_s, .. } => *time_s,
            Self::MotorFailure(own) => own.time_s,
            Self::PropellerDamage(own) => own.time_s,
            Self::EscDesync(own) => own.time_s,
            Self::CellFailure(own) => own.time_s,
            Self::SensorFault(own) => own.time_s,
        }
    }
}

/// A check on every tick of a window of the run: one key naming its kind.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum AssertionConfig {
    /// The vehicle stays near where the planned trajectory is at the same time.
    Tracking {
        /// The largest distance allowed, m.
        max_m: f64,
        /// The window's start, s; the run's start if absent.
        from_s: Option<f64>,
        /// The window's end, s; the run's end if absent.
        to_s: Option<f64>,
    },
    /// The vehicle's thrust axis stays near the vertical.
    Tilt {
        /// The largest tilt allowed, degrees.
        max_deg: f64,
        /// The window's start, s; the run's start if absent.
        from_s: Option<f64>,
        /// The window's end, s; the run's end if absent.
        to_s: Option<f64>,
    },
    /// The rope of the load hangs near the vertical.
    Swing {
        /// The largest angle allowed, degrees.
        max_deg: f64,
        /// The window's start, s; the run's start if absent.
        from_s: Option<f64>,
        /// The window's end, s; the run's end if absent.
        to_s: Option<f64>,
    },
    /// The vehicle stays near a point.
    Position {
        /// The point: north, east, down, m.
        at_m: [f64; 3],
        /// The largest distance allowed, m.
        max_m: f64,
        /// The window's start, s; the run's start if absent.
        from_s: Option<f64>,
        /// The window's end, s; the run's end if absent.
        to_s: Option<f64>,
    },
}

impl AssertionConfig {
    fn name(&self) -> &'static str {
        match self {
            Self::Tracking { .. } => "tracking",
            Self::Tilt { .. } => "tilt",
            Self::Swing { .. } => "swing",
            Self::Position { .. } => "position",
        }
    }

    fn window(&self) -> (Option<f64>, Option<f64>) {
        match *self {
            Self::Tracking { from_s, to_s, .. }
            | Self::Tilt { from_s, to_s, .. }
            | Self::Swing { from_s, to_s, .. }
            | Self::Position { from_s, to_s, .. } => (from_s, to_s),
        }
    }
}

/// A scenario, checked, with its mission planned.
#[derive(Clone, Debug, PartialEq)]
pub struct Scenario {
    /// The scenario's name.
    pub name: String,
    /// The airframe file, relative to the scenario file, as written.
    pub airframe: String,
    /// The rotor model every rotor flies with, or `None` for the model each propeller names.
    pub rotor_tier: Option<RotorTier>,
    /// How every rotor's induced flow follows its loads, or `None` for as each propeller names.
    pub rotor_inflow: Option<InflowKind>,
    /// The master seed of every random stream.
    pub seed: u64,
    /// How long the run lasts, s.
    pub duration_s: f64,
    /// Physics steps in the run, at [`PHYSICS_HZ`].
    pub ticks: u64,
    /// Where the vehicle starts, world axes, m.
    pub start_m: Vec3<World>,
    /// The mission, planned.
    pub trajectory: Trajectory,
    /// True if the mission ends with a landing.
    pub lands: bool,
    /// The wind; still air if none.
    pub wind: Option<Wind>,
    /// The ground the vehicle can touch, if there is any.
    pub ground: Option<Ground>,
    /// The load on a rope under the vehicle, if there is one.
    pub payload: Option<Payload>,
    /// What stands in the way.
    pub obstacles: Vec<Obstacle>,
    /// True if propellers strike and parts come off.
    pub breakable: bool,
    /// Where on the earth the origin is, if the airframe's sensors run.
    pub sensors: Option<Home>,
    /// The events, in time order.
    pub events: Vec<Event>,
    /// The assertions, in the order written.
    pub assertions: Vec<Assertion>,
}

/// Something done to the vehicle at a tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Event {
    /// When it was asked for, s.
    pub time_s: f64,
    /// The tick it is applied at: the first at or after its time.
    pub tick: u64,
    /// What is done.
    pub action: Action,
}

/// What an event does to the vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    /// Adds a velocity.
    Push {
        /// The velocity added, world axes, m/s.
        velocity_m_s: Vec3<World>,
    },
    /// Turns the vehicle about one of its own axes.
    Knock {
        /// The rotation vector, body axes: the unit axis times the angle, rad.
        turn_rad: Vec3<Body>,
    },
    /// Breaks a part of it.
    Fail(Fault),
}

impl fmt::Display for Action {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Push { velocity_m_s } => {
                let Vec3 { x, y, z, .. } = *velocity_m_s;
                write!(
                    f,
                    "a push adds {x} m/s north, {y} m/s east and {z} m/s down"
                )
            }
            Self::Knock { turn_rad } => {
                write!(
                    f,
                    "a knock turns it by {:.0}°",
                    turn_rad.norm().to_degrees()
                )
            }
            Self::Fail(fault) => write!(f, "{fault}"),
        }
    }
}

/// A check on every tick of a window of the run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Assertion {
    /// What is checked.
    pub check: Check,
    /// The window's start, s.
    pub from_s: f64,
    /// The window's end, s.
    pub to_s: f64,
    /// The first tick checked.
    pub from_tick: u64,
    /// The last tick checked.
    pub to_tick: u64,
}

/// What an assertion checks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Check {
    /// Distance from the planned trajectory at the same time, at most `max_m`.
    Tracking {
        /// The limit, m.
        max_m: f64,
    },
    /// Tilt of the thrust axis from the vertical, at most `max_deg`.
    Tilt {
        /// The limit, degrees.
        max_deg: f64,
    },
    /// Angle of the load's rope from the vertical, at most `max_deg`.
    Swing {
        /// The limit, degrees.
        max_deg: f64,
    },
    /// Distance from a point, at most `max_m`.
    Position {
        /// The point, world axes, m.
        at_m: Vec3<World>,
        /// The limit, m.
        max_m: f64,
    },
    /// Distance to the side of a route's leg, at most `max_m`.
    CrossTrack {
        /// The limit, m.
        max_m: f64,
    },
    /// Distance above or below a route's leg, at most `max_m`.
    Height {
        /// The limit, m.
        max_m: f64,
    },
    /// Difference from a route's airspeed, at most `max_m_s`.
    Airspeed {
        /// The limit, m/s.
        max_m_s: f64,
    },
}

impl Check {
    /// The largest value that passes, in [`Check::unit`].
    #[must_use]
    pub const fn limit(&self) -> f64 {
        match *self {
            Self::Tracking { max_m }
            | Self::Position { max_m, .. }
            | Self::CrossTrack { max_m }
            | Self::Height { max_m } => max_m,
            Self::Tilt { max_deg } | Self::Swing { max_deg } => max_deg,
            Self::Airspeed { max_m_s } => max_m_s,
        }
    }

    /// The unit of the checked value.
    #[must_use]
    pub const fn unit(&self) -> &'static str {
        match self {
            Self::Tracking { .. }
            | Self::Position { .. }
            | Self::CrossTrack { .. }
            | Self::Height { .. } => "m",
            Self::Tilt { .. } | Self::Swing { .. } => "°",
            Self::Airspeed { .. } => "m/s",
        }
    }
}

impl fmt::Display for Check {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Tracking { max_m } => write!(f, "tracking within {max_m} m"),
            Self::Tilt { max_deg } => write!(f, "tilt within {max_deg}°"),
            Self::Swing { max_deg } => write!(f, "swing within {max_deg}°"),
            Self::CrossTrack { max_m } => write!(f, "cross-track within {max_m} m"),
            Self::Height { max_m } => write!(f, "height within {max_m} m"),
            Self::Airspeed { max_m_s } => write!(f, "airspeed within {max_m_s} m/s"),
            Self::Position { at_m, max_m } => write!(
                f,
                "position within {max_m} m of ({}, {}, {}) m",
                at_m.x, at_m.y, at_m.z
            ),
        }
    }
}

/// Parses, checks and plans a scenario document.
///
/// `document` names the source in error messages, usually its file path; `text` is its
/// contents. The airframe it names is not read: front ends read it, relative to the scenario
/// file.
///
/// # Errors
///
/// Returns [`EngineError::Config`] naming the exact field for invalid TOML, an unsupported or
/// missing header, a missing, unknown or mistyped field, a step with no kind or two, an empty
/// name, a duration that is not positive or exceeds [`MAX_DURATION_S`], a mission that cannot
/// be planned or takes longer than the run, events out of time order or outside the run, an
/// unusable event, a wind the models refuse, or an assertion with an unusable limit or window.
pub fn load_scenario(document: &str, text: &str) -> Result<Scenario, EngineError> {
    load_scenario_over(document, text, None)
}

/// As [`load_scenario`], over the `terrain` in the file that the scenario names
/// ([`terrain_file`](super::terrain_file)), if it names one.
///
/// # Errors
///
/// As [`load_scenario`], and if the scenario names a terrain file and there is no `terrain`, or its
/// origin is not on it.
pub fn load_scenario_over(
    document: &str,
    text: &str,
    terrain: Option<&Elevations>,
) -> Result<Scenario, EngineError> {
    let config: ScenarioConfig = parse_document(document, text, DocumentKind::Scenario)?;
    check_dispersions(document, config.dispersions.as_ref())?;
    config.resolve(document, terrain)
}

impl ScenarioConfig {
    /// The scenario, checked, with its mission planned.
    ///
    /// # Errors
    ///
    /// As [`load_scenario`], after parsing.
    pub fn resolve(
        &self,
        document: &str,
        terrain: Option<&Elevations>,
    ) -> Result<Scenario, EngineError> {
        check_named(document, "name", &self.name)?;
        check_named(document, "airframe", &self.airframe)?;
        let ticks = run_ticks(document, self.duration_s)?;
        let rotor_tier = rotor_tier(document, self.rotor_model.as_deref())?;
        let start_m = Vec3::from_array(self.start_m);
        let steps: Vec<Primitive> = self.mission.iter().map(StepConfig::primitive).collect();
        let ground = self.ground.as_ref();
        let ground = ground.map(|own| own.resolve(document, terrain));
        let ground = ground.transpose()?;
        check_standing(document, ground.as_ref(), start_m)?;
        check_above(document, ground.as_ref(), start_m)?;
        let below_m = |[north_m, east_m]: [f64; 2]| {
            let place_m = Vec3::new(north_m, east_m, 0.0);
            ground.as_ref().map_or(0.0, |own| own.height_m(place_m))
        };
        let trajectory = Trajectory::plan_over(below_m, start_m, 0.0, &steps, self.cruise_m_s)
            .map_err(|error| plan_error(document, &error))?;
        check_long_enough(document, self.duration_s, trajectory.duration_s())?;
        let wind = self
            .wind
            .as_ref()
            .map(|wind| wind.resolve(document, self.duration_s))
            .transpose()?;
        let payload = self.payload.as_ref();
        let payload = payload.map(|own| own.resolve(document)).transpose()?;
        if let Some(own) = &payload {
            check_clear(document, own, ground.as_ref(), start_m)?;
        }
        let assertions = assertions(document, &self.assertions, self.duration_s)?;
        check_swinging(document, payload.is_some(), &assertions)?;
        Ok(Scenario {
            name: self.name.clone(),
            airframe: self.airframe.clone(),
            rotor_tier,
            rotor_inflow: rotor_inflow(document, self.rotor_inflow.as_deref(), rotor_tier)?,
            seed: self.seed.unwrap_or(MASTER_SEED),
            duration_s: self.duration_s,
            ticks,
            start_m,
            trajectory,
            lands: matches!(steps.last(), Some(Primitive::Land)),
            wind,
            ground,
            payload,
            obstacles: obstacles(document, &self.obstacles, start_m)?,
            breakable: self.breakable.unwrap_or(!self.obstacles.is_empty()),
            sensors: sensed_from(document, self.sensors, self.home.as_ref())?,
            events: events(document, &self.events, self.duration_s)?,
            assertions,
        })
    }
}

impl Scenario {
    /// True if the vehicle touches the ground or an obstacle, or carries a load.
    #[must_use]
    pub const fn touches_something(&self) -> bool {
        self.ground.is_some() || self.payload.is_some() || !self.obstacles.is_empty()
    }
}

/// Only a load can swing.
fn check_swinging(
    document: &str,
    has_load: bool,
    assertions: &[Assertion],
) -> Result<(), EngineError> {
    let swings = |own: &Assertion| matches!(own.check, Check::Swing { .. });
    let Some(index) = assertions.iter().position(swings).filter(|_| !has_load) else {
        return Ok(());
    };
    let path = FieldPath::root()
        .key("assertions")
        .index(index)
        .key("swing");
    Err(EngineError::config(document, path, "needs a [payload]"))
}

/// A vehicle that starts standing has to start on the ground.
fn check_standing(
    document: &str,
    ground: Option<&Ground>,
    start_m: Vec3<World>,
) -> Result<(), EngineError> {
    let Some(own) = ground.filter(|own| own.standing) else {
        return Ok(());
    };
    let down_m = -own.height_m(start_m);
    if (start_m.z - down_m).abs() <= ON_GROUND_M {
        return Ok(());
    }
    let path = FieldPath::root().key("start_m").index(2);
    let reason =
        format!("a vehicle that starts standing starts on the ground, here at {down_m:.3}");
    Err(EngineError::config(document, path, reason))
}

pub(super) fn check_named(document: &str, field: &str, value: &str) -> Result<(), EngineError> {
    if value.trim().is_empty() {
        let path = FieldPath::root().key(field);
        return Err(EngineError::config(document, path, "must not be empty"));
    }
    Ok(())
}

fn rotor_tier(document: &str, name: Option<&str>) -> Result<Option<RotorTier>, EngineError> {
    let Some(name) = name else {
        return Ok(None);
    };
    RotorTier::named(name).map(Some).ok_or_else(|| {
        let names: Vec<&str> = RotorTier::ALL.iter().map(|tier| tier.name()).collect();
        let reason = format!("unknown model `{name}`; expected {}", names.join(", "));
        EngineError::config(document, FieldPath::root().key("rotor_model"), reason)
    })
}

/// The inflow called `name`; `dynamic` is refused beside a `tier` that cannot have it.
fn rotor_inflow(
    document: &str,
    name: Option<&str>,
    tier: Option<RotorTier>,
) -> Result<Option<InflowKind>, EngineError> {
    let refused =
        |reason| EngineError::config(document, FieldPath::root().key("rotor_inflow"), reason);
    let kind = name.map(InflowKind::named).transpose().map_err(refused)?;
    match tier {
        Some(other) if kind == Some(InflowKind::Dynamic) && other != RotorTier::BemtOblique => {
            Err(refused(needs_oblique(other)))
        }
        _ => Ok(kind),
    }
}

pub(super) fn run_ticks(document: &str, duration_s: f64) -> Result<u64, EngineError> {
    let usable = duration_s > 0.0 && duration_s <= MAX_DURATION_S;
    tick_at_or_after(duration_s)
        .filter(|_| usable)
        .ok_or_else(|| {
            let reason =
                format!("must be more than 0 s and at most {MAX_DURATION_S} s; found {duration_s}");
            EngineError::config(document, FieldPath::root().key("duration_s"), reason)
        })
}

fn check_long_enough(document: &str, duration_s: f64, mission_s: f64) -> Result<(), EngineError> {
    if duration_s < mission_s {
        let reason = format!(
            "the mission takes {mission_s:.3} s, so the run must last at least that long; \
             found {duration_s} s"
        );
        return Err(EngineError::config(
            document,
            FieldPath::root().key("duration_s"),
            reason,
        ));
    }
    Ok(())
}

fn plan_error(document: &str, error: &TrajectoryError) -> EngineError {
    let root = FieldPath::root();
    match error {
        TrajectoryError::Start => {
            EngineError::config(document, root.key("start_m"), "must be finite")
        }
        TrajectoryError::Cruise { .. } => {
            EngineError::config(document, root.key("cruise_m_s"), error.to_string())
        }
        TrajectoryError::Primitive { index, reason } => {
            EngineError::config(document, root.key("mission").index(*index), *reason)
        }
        TrajectoryError::TooManyPoints | TrajectoryError::Snap(_) => {
            EngineError::config(document, root.key("mission"), error.to_string())
        }
    }
}

fn events(
    document: &str,
    configs: &[EventConfig],
    duration_s: f64,
) -> Result<Vec<Event>, EngineError> {
    let mut resolved: Vec<Event> = Vec::with_capacity(configs.len());
    for (index, config) in configs.iter().enumerate() {
        let path = FieldPath::root()
            .key("events")
            .index(index)
            .key(config.name());
        let event = event(document, &path, config, duration_s)?;
        let earlier = resolved.last().map_or(0.0, |last| last.time_s);
        if event.time_s < earlier {
            let reason = format!(
                "events are listed in time order; this one is at {} s, after one at {earlier} s",
                event.time_s
            );
            return Err(EngineError::config(document, path.key("time_s"), reason));
        }
        resolved.push(event);
    }
    Ok(resolved)
}

fn event(
    document: &str,
    path: &FieldPath,
    config: &EventConfig,
    duration_s: f64,
) -> Result<Event, EngineError> {
    let time_s = config.time_s();
    let tick = tick_within(document, &path.key("time_s"), time_s, duration_s)?;
    let action = match *config {
        EventConfig::Push { velocity_m_s, .. } => {
            let velocity = Vec3::from_array(velocity_m_s);
            if !velocity.is_finite() {
                let at = path.key("velocity_m_s");
                return Err(EngineError::config(document, at, "must be finite"));
            }
            Action::Push {
                velocity_m_s: velocity,
            }
        }
        EventConfig::Knock {
            axis, angle_deg, ..
        } => knock(document, path, axis, angle_deg)?,
        EventConfig::MotorFailure(own) => Action::Fail(Fault::Motor { rotor: own.rotor }),
        EventConfig::PropellerDamage(own) => Action::Fail(own.fault(document, path)?),
        EventConfig::EscDesync(own) => Action::Fail(own.fault(document, path)?),
        EventConfig::CellFailure(own) => Action::Fail(Fault::Cells { failed: own.cells }),
        EventConfig::SensorFault(ref own) => {
            Action::Fail(Fault::Sensor(own.fault(document, path)?))
        }
    };
    Ok(Event {
        time_s,
        tick,
        action,
    })
}

fn knock(
    document: &str,
    path: &FieldPath,
    axis: [f64; 3],
    angle_deg: f64,
) -> Result<Action, EngineError> {
    let direction = Vec3::<Body>::from_array(axis);
    let length = direction.norm();
    if !(length.is_finite() && length > 0.0) {
        let reason = "must be finite and not zero";
        return Err(EngineError::config(document, path.key("axis"), reason));
    }
    if !(angle_deg.is_finite() && angle_deg.abs() <= 180.0) {
        let reason = format!("must be from −180° to 180°; found {angle_deg}");
        return Err(EngineError::config(document, path.key("angle_deg"), reason));
    }
    Ok(Action::Knock {
        turn_rad: direction * (angle_deg.to_radians() / length),
    })
}

fn assertions(
    document: &str,
    configs: &[AssertionConfig],
    duration_s: f64,
) -> Result<Vec<Assertion>, EngineError> {
    configs
        .iter()
        .enumerate()
        .map(|(index, config)| {
            let path = FieldPath::root()
                .key("assertions")
                .index(index)
                .key(config.name());
            assertion(document, &path, config, duration_s)
        })
        .collect()
}

fn assertion(
    document: &str,
    path: &FieldPath,
    config: &AssertionConfig,
    duration_s: f64,
) -> Result<Assertion, EngineError> {
    checked(document, path, config.window(), duration_s, || {
        check(document, path, config)
    })
}

/// `check` over the window from and to these times, or the run's start and end.
pub(super) fn checked(
    document: &str,
    path: &FieldPath,
    (from, to): (Option<f64>, Option<f64>),
    duration_s: f64,
    check: impl FnOnce() -> Result<Check, EngineError>,
) -> Result<Assertion, EngineError> {
    let from_s = from.unwrap_or(0.0);
    let to_s = to.unwrap_or(duration_s);
    let from_tick = tick_within(document, &path.key("from_s"), from_s, duration_s)?;
    let to_tick = tick_within(document, &path.key("to_s"), to_s, duration_s)?;
    if to_s < from_s {
        let reason = format!("must not be before from_s, {from_s} s; found {to_s}");
        return Err(EngineError::config(document, path.key("to_s"), reason));
    }
    Ok(Assertion {
        check: check()?,
        from_s,
        to_s,
        from_tick,
        to_tick,
    })
}

fn check(document: &str, path: &FieldPath, config: &AssertionConfig) -> Result<Check, EngineError> {
    let positive = |field, value, most| limit(document, &path.key(field), value, most);
    match *config {
        AssertionConfig::Tracking { max_m, .. } => Ok(Check::Tracking {
            max_m: positive("max_m", max_m, f64::MAX)?,
        }),
        AssertionConfig::Tilt { max_deg, .. } => Ok(Check::Tilt {
            max_deg: positive("max_deg", max_deg, 180.0)?,
        }),
        AssertionConfig::Swing { max_deg, .. } => Ok(Check::Swing {
            max_deg: positive("max_deg", max_deg, 180.0)?,
        }),
        AssertionConfig::Position { at_m, max_m, .. } => {
            let point = Vec3::from_array(at_m);
            if !point.is_finite() {
                return Err(EngineError::config(
                    document,
                    path.key("at_m"),
                    "must be finite",
                ));
            }
            Ok(Check::Position {
                at_m: point,
                max_m: positive("max_m", max_m, f64::MAX)?,
            })
        }
    }
}

/// `value` if it is more than 0 and at most `most`.
pub(super) fn limit(
    document: &str,
    path: &FieldPath,
    value: f64,
    most: f64,
) -> Result<f64, EngineError> {
    if value > 0.0 && value <= most {
        return Ok(value);
    }
    let reason = format!("must be more than 0 and at most {most}; found {value}");
    Err(EngineError::config(document, path.clone(), reason))
}

/// The tick of `time_s`, which must fall within the run.
pub(super) fn tick_within(
    document: &str,
    path: &FieldPath,
    time_s: f64,
    duration_s: f64,
) -> Result<u64, EngineError> {
    tick_at_or_after(time_s)
        .filter(|_| (0.0..=duration_s).contains(&time_s))
        .ok_or_else(|| {
            let reason = format!("must be from 0 s to the run's {duration_s} s; found {time_s}");
            EngineError::config(document, path.clone(), reason)
        })
}

/// The first tick at or after `time_s`, or `None` if it is negative, not finite or too late.
#[must_use]
pub fn tick_at_or_after(time_s: f64) -> Option<u64> {
    whole(libm::ceil(time_s * f64::from(PHYSICS_HZ) - TICK_TOLERANCE))
}

/// `value`, a whole number from 0 to [`MAX_TICKS`], as an integer.
fn whole(value: f64) -> Option<u64> {
    if !(0.0..=MAX_TICKS).contains(&value) {
        return None;
    }
    if value < 1.0 {
        return Some(0);
    }
    let bits = value.to_bits();
    let exponent = ((bits >> 52) & 0x7ff).checked_sub(1023)?;
    let significand = (bits & 0x000f_ffff_ffff_ffff) | 0x0010_0000_0000_0000;
    Some(significand >> 52_u64.checked_sub(exponent)?)
}

#[cfg(test)]
mod tests {
    use mjk_aero::rotor::RotorTier;

    use super::{rotor_tier, tick_at_or_after};

    /// Also checked in `tests/scenario_format.rs`. Checking it here as well means a change that
    /// drops the override fails in the library's own tests, which run first, rather than leaving
    /// the flight tests to fly the airframe's blade-element model, about fifty times slower.
    #[test]
    fn a_named_rotor_model_overrides_the_airframes() {
        assert_eq!(
            rotor_tier("s.toml", Some("table")).ok(),
            Some(Some(RotorTier::Table))
        );
        assert_eq!(rotor_tier("s.toml", None).ok(), Some(None));
        assert!(rotor_tier("s.toml", Some("blades")).is_err());
    }

    /// Also checked, with more times, in `tests/scenario_format.rs`. Checking it here as well means
    /// a change that puts a run's end far too late fails before the flight tests fly to it.
    #[test]
    fn a_time_becomes_the_first_tick_at_or_after_it() {
        assert_eq!(tick_at_or_after(0.003), Some(3));
        assert_eq!(tick_at_or_after(0.0011), Some(2));
        assert_eq!(tick_at_or_after(1.024), Some(1024));
    }
}
