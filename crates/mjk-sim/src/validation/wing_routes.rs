//! The fixed-wing routes study ([#49](https://github.com/MatthewK84/MJKPhysics/issues/49)): how
//! closely both fixed-wing aircraft follow a rectangle in calm air, and how well they hold their
//! height while they change airspeed.

mod report;

use std::fmt;

use mjk_control::fixed_wing::{Route, RouteError, RouteStep};
use mjk_core::EngineError;
use mjk_math::Vec3;

pub use report::{markdown, rectangle_svg, speeds_svg};

use crate::config::{Airframe, ROUTE_LIMITS, RouteScenario, load_airframe, tick_at_or_after};
use crate::flight::fixed_wing::{motion, wing_state};
use crate::route::RouteSession;
use crate::scenario::FlyError;
use crate::validation::determinism::MASTER_SEED;

/// The ticks from one sample to the next.
const SAMPLE_TICKS: u32 = 10;

/// The longest a flight of the study may last, s: beyond any of them, so that a mistake in a
/// route's length cannot keep the study flying for hours.
const LONGEST_S: f64 = 300.0;

/// The height of every route, m.
const HEIGHT_M: f64 = 100.0;

/// The rectangle: its length from north to south and its width, m.
pub const RECTANGLE_M: (f64, f64) = (1000.0, 400.0);

/// The most a height may be off, m: a little above what both aircraft fly.
pub const HEIGHT_LIMIT_M: f64 = 0.4;

/// The airspeeds asked for in turn, as shares of the first, and for how long each, s.
pub const SPEED_STEPS: [(f64, f64); 3] = [(1.0, 10.0), (1.15, 35.0), (0.87, 45.0)];

/// How close an airspeed is once it has settled, m/s.
pub const SETTLED_M_S: f64 = 0.5;

/// One of the two aircraft.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Aircraft {
    /// The Skywalker X8, a lopsided flying wing.
    X8,
    /// The Aerosonde, a symmetric aircraft with a rudder.
    Aerosonde,
}

impl Aircraft {
    /// Both, in the order of the tables.
    pub const ALL: [Self; 2] = [Self::X8, Self::Aerosonde];

    /// Its name in the tables.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::X8 => "Skywalker X8",
            Self::Aerosonde => "Aerosonde",
        }
    }

    /// The airspeed it is flown at, m/s.
    #[must_use]
    pub const fn airspeed_m_s(self) -> f64 {
        match self {
            Self::X8 => 18.0,
            Self::Aerosonde => 25.0,
        }
    }

    /// The most it may be to the side of the rectangle, m: a little above what it flies, to
    /// catch a change for the worse.
    #[must_use]
    pub const fn side_limit_m(self) -> f64 {
        match self {
            Self::X8 => 3.0,
            Self::Aerosonde => 1.5,
        }
    }

    fn airframe(self) -> Result<Airframe, EngineError> {
        let (name, text) = match self {
            Self::X8 => (
                "skywalker-x8.toml",
                include_str!("../../../../airframes/skywalker-x8.toml"),
            ),
            Self::Aerosonde => (
                "aerosonde.toml",
                include_str!("../../../../airframes/aerosonde.toml"),
            ),
        };
        load_airframe(name, text).map(|loaded| loaded.airframe)
    }
}

/// The aircraft beside its route at one time.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    /// The time, s.
    pub time_s: f64,
    /// The leg flown, counted from 0.
    pub leg: usize,
    /// How far to the right of it, m.
    pub right_m: f64,
    /// How far above it, m.
    pub above_m: f64,
    /// The airspeed, m/s.
    pub airspeed_m_s: f64,
    /// The airspeed asked for, m/s.
    pub wanted_m_s: f64,
    /// The throttle, from 0 to 1.
    pub throttle: f64,
}

/// One aircraft's flight.
#[derive(Clone, Debug, PartialEq)]
pub struct RouteFlight {
    /// The aircraft.
    pub aircraft: Aircraft,
    /// A sample every hundredth of a second.
    pub samples: Vec<Sample>,
}

/// The study: every flight.
#[derive(Clone, Debug, PartialEq)]
pub struct WingRoutesStudy {
    /// The rectangle, each aircraft turning right and then left.
    pub rectangles: Vec<RouteFlight>,
    /// The changes of airspeed, by each aircraft.
    pub speeds: Vec<RouteFlight>,
}

/// Why the study could not run.
#[derive(Clone, Debug)]
pub enum WingRoutesError {
    /// An airframe does not load.
    Config(EngineError),
    /// A route cannot be planned.
    Route(RouteError),
    /// A route cannot be flown.
    Fly(FlyError),
}

impl fmt::Display for WingRoutesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Config(error) => write!(f, "{error}"),
            Self::Route(error) => write!(f, "{error}"),
            Self::Fly(error) => write!(f, "{error}"),
        }
    }
}

/// A point of a route at this airspeed.
const fn point(north: f64, east: f64, airspeed_m_s: f64) -> RouteStep {
    RouteStep::Waypoint {
        position_m: Vec3::new(north, east, -HEIGHT_M),
        airspeed_m_s: Some(airspeed_m_s),
    }
}

/// The circle a route ends on.
const fn end(north: f64, east: f64, clockwise: bool) -> RouteStep {
    RouteStep::Loiter {
        center_m: Vec3::new(north, east, -HEIGHT_M),
        radius_m: 100.0,
        turns: None,
        clockwise,
        airspeed_m_s: None,
    }
}

/// The largest magnitude of `value` over `samples`; infinite if one is not a number.
fn worst(samples: &[Sample], value: impl Fn(&Sample) -> f64) -> f64 {
    samples.iter().map(value).fold(0.0, |most, found| {
        if found.is_nan() {
            f64::INFINITY
        } else {
            found.abs().max(most)
        }
    })
}

impl RouteFlight {
    /// The farthest to the side, m.
    #[must_use]
    pub fn side_m(&self) -> f64 {
        worst(&self.samples, |sample| sample.right_m)
    }

    /// The farthest above or below, m.
    #[must_use]
    pub fn height_m(&self) -> f64 {
        worst(&self.samples, |sample| sample.above_m)
    }

    /// The most the airspeed is off, m/s.
    #[must_use]
    pub fn airspeed_m_s(&self) -> f64 {
        worst(&self.samples, |s| s.airspeed_m_s - s.wanted_m_s)
    }

    /// How far to the side at the end of the first leg, which is straight, m.
    #[must_use]
    pub fn straight_m(&self) -> f64 {
        let first = self.samples.iter().take_while(|sample| sample.leg == 0);
        first.last().map_or(f64::NAN, |sample| sample.right_m)
    }

    /// From each change of the airspeed asked for until it stays within [`SETTLED_M_S`], s.
    #[must_use]
    pub fn settling_s(&self) -> Vec<f64> {
        let pairs = self.samples.iter().zip(self.samples.iter().skip(1));
        let changed = pairs.filter(|(one, next)| (one.wanted_m_s - next.wanted_m_s).abs() > 0.0);
        changed
            .map(|(_, change)| {
                let after = self.samples.iter().filter(|sample| {
                    sample.time_s >= change.time_s
                        && (sample.wanted_m_s - change.wanted_m_s).abs() <= 0.0
                });
                let near = -SETTLED_M_S..=SETTLED_M_S;
                let mut off = after.filter(|s| !near.contains(&(s.airspeed_m_s - s.wanted_m_s)));
                off.next_back()
                    .map_or(0.0, |last| last.time_s - change.time_s)
            })
            .collect()
    }

    /// True if it kept to the rectangle.
    #[must_use]
    pub fn rectangle_passed(&self) -> bool {
        self.side_m() <= self.aircraft.side_limit_m() && self.height_m() <= HEIGHT_LIMIT_M
    }

    /// True if it held its height.
    #[must_use]
    pub fn speeds_passed(&self) -> bool {
        self.height_m() <= HEIGHT_LIMIT_M
    }
}

/// The sample of `session` now; none if its state is not finite.
fn sample(session: &RouteSession) -> Option<Sample> {
    let flight = session.flight();
    let autopilot = flight.autopilot()?;
    let errors = autopilot.errors(&motion(session.state()));
    Some(Sample {
        time_s: session.time_s(),
        leg: autopilot.follower().index(),
        right_m: errors.right_m,
        above_m: errors.above_m,
        airspeed_m_s: wing_state(flight.plant(), session.state())?.airspeed_m_s,
        wanted_m_s: autopilot.follower().leg()?.airspeed_m_s(),
        throttle: flight.controls().throttle,
    })
}

/// `aircraft` along `steps` from above the origin, for `time_s` or [`LONGEST_S`] if that is
/// shorter.
fn flown(
    aircraft: Aircraft,
    steps: &[RouteStep],
    time_s: f64,
) -> Result<RouteFlight, WingRoutesError> {
    let start_m = Vec3::new(0.0, 0.0, -HEIGHT_M);
    let airspeed_m_s = aircraft.airspeed_m_s();
    let scenario = RouteScenario {
        obstacles: Vec::new(),
        name: aircraft.name().to_owned(),
        airframe: String::new(),
        seed: MASTER_SEED,
        ticks: tick_at_or_after(time_s.min(LONGEST_S)).unwrap_or(0),
        start_m,
        airspeed_m_s,
        route: Route::plan(start_m, steps, airspeed_m_s, &ROUTE_LIMITS)
            .map_err(WingRoutesError::Route)?,
        wind: None,
        ground: None,
        launch: None,
        sensors: false,
        assertions: Vec::new(),
    };
    let airframe = aircraft.airframe().map_err(WingRoutesError::Config)?;
    let mut session = RouteSession::new(&scenario, &airframe).map_err(WingRoutesError::Fly)?;
    let mut samples: Vec<Sample> = sample(&session).into_iter().collect();
    for _ in 0..scenario.ticks / u64::from(SAMPLE_TICKS) {
        session.step(SAMPLE_TICKS).map_err(WingRoutesError::Fly)?;
        samples.extend(sample(&session));
    }
    Ok(RouteFlight { aircraft, samples })
}

/// `aircraft` around the rectangle, turning right or left, and onto a circle that turns the same
/// way.
fn rectangle(aircraft: Aircraft, right: bool) -> Result<RouteFlight, WingRoutesError> {
    let speed = aircraft.airspeed_m_s();
    let (length, width) = RECTANGLE_M;
    let side = if right { 1.0 } else { -1.0 };
    let (north, south, east) = (0.6 * length, -0.4 * length, side * width);
    let steps = [
        point(north, 0.0, speed),
        point(north, east, speed),
        point(south, east, speed),
        point(south, 0.0, speed),
        end(0.0, side * 100.0, right),
    ];
    let around_m = 0.6 * length + 2.0 * width + length + 800.0;
    flown(aircraft, &steps, around_m / speed)
}

/// `aircraft` straight on at each of the airspeeds in turn.
fn speeds(aircraft: Aircraft) -> Result<RouteFlight, WingRoutesError> {
    let speed = aircraft.airspeed_m_s();
    let mut north = 0.0;
    let mut steps: Vec<RouteStep> = Vec::new();
    let mut time_s = 0.0;
    for (share, lasting_s) in SPEED_STEPS {
        north += share * speed * lasting_s;
        steps.push(point(north, 0.0, share * speed));
        time_s += lasting_s;
    }
    // A place far beyond the others: the flight ends before the last of them, as the airspeed takes
    // time to fall.
    steps.push(end(10_000.0, 100.0, true));
    flown(aircraft, &steps, time_s - 5.0)
}

/// Flies the study.
///
/// # Errors
///
/// A [`WingRoutesError`], which the tests rule out.
pub fn wing_routes_study() -> Result<WingRoutesStudy, WingRoutesError> {
    let ways = Aircraft::ALL.map(|aircraft| [(aircraft, true), (aircraft, false)]);
    let rectangles = ways.iter().flatten();
    Ok(WingRoutesStudy {
        rectangles: rectangles
            .map(|(aircraft, right)| rectangle(*aircraft, *right))
            .collect::<Result<Vec<RouteFlight>, WingRoutesError>>()?,
        speeds: Aircraft::ALL
            .into_iter()
            .map(speeds)
            .collect::<Result<Vec<RouteFlight>, WingRoutesError>>()?,
    })
}

/// True if every flight kept its limits.
#[must_use]
pub fn passed(study: &WingRoutesStudy) -> bool {
    study.rectangles.iter().all(RouteFlight::rectangle_passed)
        && study.speeds.iter().all(RouteFlight::speeds_passed)
}
