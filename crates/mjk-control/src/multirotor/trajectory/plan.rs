//! Missions as trajectories, Eqs. (TRAJ-9) to (TRAJ-11): the mission's primitives become points
//! to pass through or stop at, the vehicle stops wherever it must be at rest, and each run
//! between two stops is a minimum-snap curve in north, east, down and heading.

use std::fmt;

use mjk_math::{Vec3, World};

use super::minimum_snap::{AxisRun, SnapError, minimum_snap};
use super::polynomial::Polynomial7;
use crate::multirotor::FlatOutput;

/// How much longer a segment that starts or ends at rest is given, at both ends: a single
/// minimum-snap segment from rest to rest peaks at 35/16 of its mean speed, Eq. (TRAJ-5).
pub const STOP_FACTOR: f64 = 35.0 / 16.0;

/// The shortest segment, s.
pub const MIN_SEGMENT_S: f64 = 0.5;

/// The heading rate segment times allow for, rad/s.
pub const YAW_RATE_RAD_S: f64 = core::f64::consts::FRAC_PI_4;

/// The angle between the points an orbit passes through, rad.
pub const ORBIT_STEP_RAD: f64 = core::f64::consts::FRAC_PI_6;

/// The most turns one orbit may fly.
pub const MAX_TURNS: f64 = 10.0;

/// The most points a mission may become. A run's system has three unknowns per point it passes
/// through and is solved dense, so this keeps it under a thousand unknowns and a few megabytes.
pub const MAX_POINTS: usize = 256;

/// The most steps one orbit may take: [`MAX_TURNS`] at [`ORBIT_STEP_RAD`], with room for
/// rounding.
const MAX_ORBIT_STEPS: u32 = 130;

/// Not a number, the flat outputs at a NaN time.
const UNKNOWN: FlatOutput = FlatOutput {
    position_m: Vec3::new(f64::NAN, f64::NAN, f64::NAN),
    velocity_m_s: Vec3::new(f64::NAN, f64::NAN, f64::NAN),
    acceleration_m_s2: Vec3::new(f64::NAN, f64::NAN, f64::NAN),
    jerk_m_s3: Vec3::new(f64::NAN, f64::NAN, f64::NAN),
    snap_m_s4: Vec3::new(f64::NAN, f64::NAN, f64::NAN),
    yaw_rad: f64::NAN,
    yaw_rate_rad_s: f64::NAN,
    yaw_acceleration_rad_s2: f64::NAN,
};

/// One step of a mission. World axes are north, east, down, and the ground is `z = 0` or, for
/// [`Trajectory::plan_over`], as high as it is told.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Primitive {
    /// Climb, or descend, straight to `altitude_m` above the ground there, and stop.
    Takeoff {
        /// Height above the ground, m.
        altitude_m: f64,
    },
    /// Fly to a point, passing through it or stopping there.
    Waypoint {
        /// The point, world axes, m.
        position_m: Vec3<World>,
        /// The heading there, rad, or `None` to keep the heading.
        yaw_rad: Option<f64>,
        /// True to come to rest there.
        stop: bool,
    },
    /// Stop where the vehicle is and stay there for a while.
    Hold {
        /// How long, s.
        duration_s: f64,
    },
    /// Circle a center at its height, keeping the heading: stop at the point of the circle
    /// nearest the vehicle, then fly through a point every [`ORBIT_STEP_RAD`] or less.
    Orbit {
        /// The center, world axes, m.
        center_m: Vec3<World>,
        /// The radius, m.
        radius_m: f64,
        /// Turns flown: positive clockwise seen from above, north toward east.
        turns: f64,
    },
    /// Descend straight to the ground and stop there.
    Land,
}

/// Why a mission could not become a trajectory.
#[derive(Clone, Debug, PartialEq)]
pub enum TrajectoryError {
    /// The start's position or heading is not finite.
    Start,
    /// The cruise speed is not positive and finite.
    Cruise {
        /// The speed given, m/s.
        value: f64,
    },
    /// A primitive, counted from 0, is not usable.
    Primitive {
        /// Its index in the mission.
        index: usize,
        /// What is wrong.
        reason: &'static str,
    },
    /// The mission becomes more than [`MAX_POINTS`] points.
    TooManyPoints,
    /// A run could not be solved.
    Snap(SnapError),
}

impl fmt::Display for TrajectoryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Start => f.write_str("the start's position and heading must be finite"),
            Self::Cruise { value } => {
                write!(
                    f,
                    "the cruise speed must be positive and finite; found {value}"
                )
            }
            Self::Primitive { index, reason } => write!(f, "mission step {index}: {reason}"),
            Self::TooManyPoints => {
                write!(f, "the mission becomes more than {MAX_POINTS} points")
            }
            Self::Snap(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for TrajectoryError {}

/// A point the trajectory passes through or stops at.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Knot {
    position_m: Vec3<World>,
    /// Heading, rad, unwrapped so neighbors differ by at most half a turn.
    yaw_rad: f64,
    /// True if the vehicle is at rest there.
    stop: bool,
    /// How long it stays there, s.
    dwell_s: f64,
}

/// One piece of a trajectory.
#[derive(Clone, Debug, PartialEq)]
enum Piece {
    /// A minimum-snap segment, in north, east, down and heading.
    Segment {
        start_s: f64,
        axes: [Polynomial7; 4],
    },
    /// At rest.
    Rest {
        start_s: f64,
        duration_s: f64,
        at: FlatOutput,
    },
}

impl Piece {
    fn start_s(&self) -> f64 {
        match self {
            Self::Segment { start_s, .. } | Self::Rest { start_s, .. } => *start_s,
        }
    }

    fn duration_s(&self) -> f64 {
        match self {
            Self::Segment { axes, .. } => axes[0].duration_s(),
            Self::Rest { duration_s, .. } => *duration_s,
        }
    }

    /// The flat outputs `time_s` after the trajectory's start, within this piece.
    fn sample(&self, time_s: f64) -> FlatOutput {
        match self {
            Self::Rest { at, .. } => *at,
            Self::Segment { start_s, axes } => {
                let local_s = (time_s - start_s).clamp(0.0, axes[0].duration_s());
                let [north, east, down, yaw] = axes.map(|axis| axis.derivatives(local_s));
                let at = |order: usize| {
                    Vec3::<World>::new(
                        north.get(order).copied().unwrap_or(f64::NAN),
                        east.get(order).copied().unwrap_or(f64::NAN),
                        down.get(order).copied().unwrap_or(f64::NAN),
                    )
                };
                let [psi, psi_rate, psi_acceleration, _, _] = yaw;
                FlatOutput {
                    position_m: at(0),
                    velocity_m_s: at(1),
                    acceleration_m_s2: at(2),
                    jerk_m_s3: at(3),
                    snap_m_s4: at(4),
                    yaw_rad: psi,
                    yaw_rate_rad_s: psi_rate,
                    yaw_acceleration_rad_s2: psi_acceleration,
                }
            }
        }
    }
}

/// A mission flown as a trajectory: minimum-snap segments between stops, and rests.
#[derive(Clone, Debug, PartialEq)]
pub struct Trajectory {
    pieces: Vec<Piece>,
    start_m: Vec3<World>,
    start_yaw_rad: f64,
    end_m: Vec3<World>,
    end_yaw_rad: f64,
    duration_s: f64,
}

impl Trajectory {
    /// The trajectory that flies `mission` from rest at `start_m`, heading `start_yaw_rad`,
    /// with segments timed for `cruise_m_s`, Eq. (TRAJ-10).
    ///
    /// # Errors
    ///
    /// A [`TrajectoryError`] naming what is not usable: the start, the cruise speed, or a
    /// primitive.
    pub fn plan(
        start_m: Vec3<World>,
        start_yaw_rad: f64,
        mission: &[Primitive],
        cruise_m_s: f64,
    ) -> Result<Self, TrajectoryError> {
        Self::plan_over(|_| 0.0, start_m, start_yaw_rad, mission, cruise_m_s)
    }

    /// As [`Trajectory::plan`] over ground that is not flat: `ground_m` gives its height at a point of
    /// the map, north and east, m. It is not finite where there is no ground.
    ///
    /// # Errors
    ///
    /// As [`Trajectory::plan`], and for a takeoff or a landing where there is no ground.
    pub fn plan_over(
        ground_m: impl Fn([f64; 2]) -> f64,
        start_m: Vec3<World>,
        start_yaw_rad: f64,
        mission: &[Primitive],
        cruise_m_s: f64,
    ) -> Result<Self, TrajectoryError> {
        if !start_m.is_finite() || !start_yaw_rad.is_finite() {
            return Err(TrajectoryError::Start);
        }
        if !cruise_m_s.is_finite() || cruise_m_s <= 0.0 {
            return Err(TrajectoryError::Cruise { value: cruise_m_s });
        }
        let knots = lay_out(ground_m, start_m, start_yaw_rad, mission)?;
        let timing = segment_durations(&knots, cruise_m_s);
        let pieces = assemble(&knots, &timing)?;
        let (end_m, end_yaw_rad) = knots.last().map_or((start_m, start_yaw_rad), |knot| {
            (knot.position_m, knot.yaw_rad)
        });
        let duration_s = pieces
            .last()
            .map_or(0.0, |piece| piece.start_s() + piece.duration_s());
        Ok(Self {
            pieces,
            start_m,
            start_yaw_rad,
            end_m,
            end_yaw_rad,
            duration_s,
        })
    }

    /// The flat outputs `time_s` after the start: at rest at the start before it, and at rest
    /// at the end after it. A NaN time gives NaN throughout.
    #[must_use]
    pub fn sample(&self, time_s: f64) -> FlatOutput {
        if time_s.is_nan() {
            return UNKNOWN;
        }
        if time_s >= self.duration_s {
            return self.end();
        }
        let after = self
            .pieces
            .partition_point(|piece| piece.start_s() <= time_s);
        after
            .checked_sub(1)
            .and_then(|index| self.pieces.get(index))
            .map_or_else(
                || FlatOutput::hold(self.start_m, self.start_yaw_rad),
                |piece| piece.sample(time_s),
            )
    }

    /// How long the trajectory lasts, s.
    #[must_use]
    pub const fn duration_s(&self) -> f64 {
        self.duration_s
    }

    /// When its last leg starts, s: the descent, for a mission that ends with a landing.
    #[must_use]
    pub fn last_leg_s(&self) -> f64 {
        self.pieces.last().map_or(0.0, Piece::start_s)
    }

    /// Where it ends, at rest.
    #[must_use]
    pub const fn end(&self) -> FlatOutput {
        FlatOutput::hold(self.end_m, self.end_yaw_rad)
    }

    /// The number of minimum-snap segments.
    #[must_use]
    pub fn segments(&self) -> usize {
        self.pieces
            .iter()
            .filter(|piece| matches!(piece, Piece::Segment { .. }))
            .count()
    }
}

/// `target` moved by whole turns to within half a turn of `from`.
fn unwrapped(from: f64, target: f64) -> f64 {
    let turn = core::f64::consts::TAU;
    let difference = target - from;
    from + (difference - turn * libm::round(difference / turn))
}

/// The points a mission passes through or stops at, from the start, which is a stop,
/// Eq. (TRAJ-9).
fn lay_out(
    ground_m: impl Fn([f64; 2]) -> f64,
    start_m: Vec3<World>,
    start_yaw_rad: f64,
    mission: &[Primitive],
) -> Result<Vec<Knot>, TrajectoryError> {
    let mut knots = vec![Knot {
        position_m: start_m,
        yaw_rad: start_yaw_rad,
        stop: true,
        dwell_s: 0.0,
    }];
    for (index, primitive) in mission.iter().enumerate() {
        add_primitive(&mut knots, &ground_m, *primitive)
            .map_err(|reason| TrajectoryError::Primitive { index, reason })?;
        if knots.len() > MAX_POINTS {
            return Err(TrajectoryError::TooManyPoints);
        }
    }
    if let Some(last) = knots.last_mut() {
        last.stop = true;
    }
    Ok(knots)
}

/// Adds one primitive's points to `knots`, which is never empty.
fn add_primitive(
    knots: &mut Vec<Knot>,
    ground_m: impl Fn([f64; 2]) -> f64,
    primitive: Primitive,
) -> Result<(), &'static str> {
    let Some(last) = knots.last_mut() else {
        return Ok(());
    };
    let from = *last;
    let below = || {
        let height_m = ground_m([from.position_m.x, from.position_m.y]);
        let found = height_m.is_finite().then_some(height_m);
        found.ok_or("there is no ground below it")
    };
    let stop_at = |position_m: Vec3<World>| Knot {
        position_m,
        stop: true,
        dwell_s: 0.0,
        ..from
    };
    match primitive {
        Primitive::Takeoff { altitude_m } => {
            if !altitude_m.is_finite() {
                return Err("the takeoff altitude must be finite");
            }
            let above = Vec3::new(from.position_m.x, from.position_m.y, -altitude_m - below()?);
            knots.push(stop_at(above));
        }
        Primitive::Waypoint {
            position_m,
            yaw_rad,
            stop,
        } => knots.push(waypoint(&from, position_m, yaw_rad, stop)?),
        Primitive::Hold { duration_s } => {
            if !duration_s.is_finite() || duration_s < 0.0 {
                return Err("the hold's duration must be finite and not negative");
            }
            last.stop = true;
            last.dwell_s += duration_s;
        }
        Primitive::Orbit {
            center_m,
            radius_m,
            turns,
        } => orbit(knots, &from, center_m, radius_m, turns)?,
        Primitive::Land => {
            let ground = Vec3::new(from.position_m.x, from.position_m.y, 0.0 - below()?);
            knots.push(stop_at(ground));
        }
    }
    Ok(())
}

/// A waypoint's point, keeping the heading unless it names one.
fn waypoint(
    from: &Knot,
    position_m: Vec3<World>,
    yaw_rad: Option<f64>,
    stop: bool,
) -> Result<Knot, &'static str> {
    if !position_m.is_finite() {
        return Err("the waypoint's position must be finite");
    }
    let yaw = match yaw_rad {
        Some(yaw) if !yaw.is_finite() => return Err("the waypoint's heading must be finite"),
        Some(yaw) => unwrapped(from.yaw_rad, yaw),
        None => from.yaw_rad,
    };
    Ok(Knot {
        position_m,
        yaw_rad: yaw,
        stop,
        dwell_s: 0.0,
    })
}

/// Adds an orbit's points: from the point of the circle nearest `from`, an equal step of at most
/// [`ORBIT_STEP_RAD`] at a time, Eq. (TRAJ-11). The first, the entry, is a stop.
fn orbit(
    knots: &mut Vec<Knot>,
    from: &Knot,
    center_m: Vec3<World>,
    radius_m: f64,
    turns: f64,
) -> Result<(), &'static str> {
    if !center_m.is_finite() {
        return Err("the orbit's center must be finite");
    }
    if !radius_m.is_finite() || radius_m <= 0.0 {
        return Err("the orbit's radius must be positive and finite");
    }
    if !turns.is_finite() || turns == 0.0 || turns.abs() > MAX_TURNS {
        return Err("the orbit's turns must be finite, not zero, and at most 10 either way");
    }
    let sweep = turns.abs() * core::f64::consts::TAU;
    let steps = (1..=MAX_ORBIT_STEPS)
        .find(|step| f64::from(*step) * ORBIT_STEP_RAD >= sweep)
        .ok_or("the orbit's turns must be at most 10 either way")?;
    let step_rad = turns.signum() * sweep / f64::from(steps);
    let offset = from.position_m - center_m;
    let entry_rad = libm::atan2(offset.y, offset.x);
    let point = |count: u32| {
        let angle = entry_rad + f64::from(count) * step_rad;
        center_m
            + Vec3::new(
                radius_m * libm::cos(angle),
                radius_m * libm::sin(angle),
                0.0,
            )
    };
    // The orbit starts from rest at its entry: a vehicle already there pauses rather than
    // lurching out of a short segment at the orbit's speed, and the approach does not cut the
    // corner where it meets the circle.
    for count in 0..=steps {
        knots.push(Knot {
            position_m: point(count),
            stop: count == 0,
            dwell_s: 0.0,
            ..*from
        });
    }
    Ok(())
}

/// Each segment's duration, Eq. (TRAJ-10): the longer of its distance at the cruise speed and its
/// heading change at [`YAW_RATE_RAD_S`], stretched by [`STOP_FACTOR`] at an end at rest, and at
/// least [`MIN_SEGMENT_S`].
fn segment_durations(knots: &[Knot], cruise_m_s: f64) -> Vec<f64> {
    knots
        .iter()
        .zip(knots.iter().skip(1))
        .map(|(from, to)| {
            let distance = (to.position_m - from.position_m).norm() / cruise_m_s;
            let turning = (to.yaw_rad - from.yaw_rad).abs() / YAW_RATE_RAD_S;
            let stops = f64::from(u8::from(from.stop) + u8::from(to.stop));
            let factor = 1.0 + (STOP_FACTOR - 1.0) * stops / 2.0;
            (factor * distance.max(turning)).max(MIN_SEGMENT_S)
        })
        .collect()
}

/// The trajectory's pieces: each run between stops solved, with a rest wherever the mission
/// dwells.
fn assemble(knots: &[Knot], durations: &[f64]) -> Result<Vec<Piece>, TrajectoryError> {
    let stops: Vec<usize> = knots
        .iter()
        .enumerate()
        .filter_map(|(index, knot)| knot.stop.then_some(index))
        .collect();
    let mut pieces = Vec::new();
    let mut clock_s = 0.0;
    for (first, last) in stops.iter().zip(stops.iter().skip(1)) {
        dwell(&mut pieces, &mut clock_s, knots.get(*first));
        let run = knots.get(*first..=*last).unwrap_or_default();
        let times = durations.get(*first..*last).unwrap_or_default();
        for axes in solve_run(run, times)? {
            pieces.push(Piece::Segment {
                start_s: clock_s,
                axes,
            });
            clock_s += axes[0].duration_s();
        }
    }
    dwell(&mut pieces, &mut clock_s, knots.last());
    Ok(pieces)
}

/// A rest at `knot` for its dwell, if it has one.
fn dwell(pieces: &mut Vec<Piece>, clock_s: &mut f64, knot: Option<&Knot>) {
    let Some(knot) = knot.filter(|knot| knot.dwell_s > 0.0) else {
        return;
    };
    pieces.push(Piece::Rest {
        start_s: *clock_s,
        duration_s: knot.dwell_s,
        at: FlatOutput::hold(knot.position_m, knot.yaw_rad),
    });
    *clock_s += knot.dwell_s;
}

/// The minimum-snap segments of one run from rest to rest, in north, east, down and heading.
fn solve_run(run: &[Knot], durations: &[f64]) -> Result<Vec<[Polynomial7; 4]>, TrajectoryError> {
    let values: Vec<[f64; 4]> = run
        .iter()
        .map(|knot| {
            let [north, east, down] = knot.position_m.to_array();
            [north, east, down, knot.yaw_rad]
        })
        .collect();
    let [north_axis, east_axis, down_axis, yaw_axis] =
        [0, 1, 2, 3].map(|axis| solve_axis(&values, durations, axis));
    Ok(north_axis?
        .into_iter()
        .zip(east_axis?)
        .zip(down_axis?)
        .zip(yaw_axis?)
        .map(|(((north, east), down), yaw)| [north, east, down, yaw])
        .collect())
}

/// One axis of a run from rest to rest: `axis` 0 to 3 of each point in `values`.
fn solve_axis(
    values: &[[f64; 4]],
    durations: &[f64],
    axis: usize,
) -> Result<Vec<Polynomial7>, TrajectoryError> {
    let picked: Vec<f64> = values
        .iter()
        .map(|point| point.get(axis).copied().unwrap_or(f64::NAN))
        .collect();
    let (Some(first), Some(last)) = (picked.first(), picked.last()) else {
        return Ok(Vec::new());
    };
    let through = picked
        .get(1..picked.len().saturating_sub(1))
        .unwrap_or_default();
    let run = AxisRun {
        start: [*first, 0.0, 0.0, 0.0],
        end: [*last, 0.0, 0.0, 0.0],
        through,
    };
    minimum_snap(durations, &run).map_err(TrajectoryError::Snap)
}
