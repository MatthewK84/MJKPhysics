//! The flight modes: what the pilot or the mission asks of the cascade.

use mjk_math::{Body, Vec3, World};

use super::flat::FlatOutput;
use super::trajectory::{FigureEight, Trajectory};

/// One mode's setpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Setpoint {
    /// Acro: body rates and collective thrust, straight to the rate loop.
    Acro {
        /// Body rates, rad/s.
        rates_rad_s: Vec3<Body>,
        /// Collective thrust, N.
        thrust_n: f64,
    },
    /// Angle: roll and pitch angles, a yaw rate, and collective thrust.
    Angle {
        /// Roll, rad.
        roll_rad: f64,
        /// Pitch, rad.
        pitch_rad: f64,
        /// Yaw rate, rad/s.
        yaw_rate_rad_s: f64,
        /// Collective thrust, N.
        thrust_n: f64,
    },
    /// Altitude hold: roll and pitch angles and a yaw rate as in angle mode, and a climb rate
    /// the vertical velocity loop holds.
    AltitudeHold {
        /// Roll, rad.
        roll_rad: f64,
        /// Pitch, rad.
        pitch_rad: f64,
        /// Yaw rate, rad/s.
        yaw_rate_rad_s: f64,
        /// Climb rate, m/s, up.
        climb_m_s: f64,
    },
    /// Velocity: a world velocity and a heading, held by the velocity loop; position mode's
    /// sticks.
    Velocity {
        /// Velocity, world axes, m/s.
        velocity_m_s: Vec3<World>,
        /// Heading, rad.
        yaw_rad: f64,
    },
    /// Position hold: a world position and a heading.
    Position {
        /// Position, world axes, m.
        position_m: Vec3<World>,
        /// Heading, rad.
        yaw_rad: f64,
    },
    /// A point on a trajectory: position, velocity and acceleration, which the cascade feeds
    /// forward, and jerk, snap and the heading's derivatives, which the geometric controller
    /// feeds forward too.
    Track(FlatOutput),
}

impl Setpoint {
    /// The position asked for, world axes, m, if one is.
    #[must_use]
    pub const fn position_m(&self) -> Option<Vec3<World>> {
        match self {
            Self::Position { position_m, .. } => Some(*position_m),
            Self::Track(point) => Some(point.position_m),
            Self::Acro { .. }
            | Self::Angle { .. }
            | Self::AltitudeHold { .. }
            | Self::Velocity { .. } => None,
        }
    }
}

/// A mission's waypoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Waypoint {
    /// Where, world axes, m.
    pub position_m: Vec3<World>,
    /// Heading there, rad.
    pub yaw_rad: f64,
    /// How near counts as reached, m.
    pub acceptance_m: f64,
}

/// Waypoints flown in order as position setpoints, holding the last. A mission flown as one
/// smooth trajectory is a [`Trajectory`], which [`Mode::Follow`] flies.
#[derive(Clone, Debug, PartialEq)]
pub struct Mission {
    waypoints: Vec<Waypoint>,
    next: usize,
}

impl Mission {
    /// A mission through `waypoints`, or `None` for none.
    #[must_use]
    pub fn new(waypoints: Vec<Waypoint>) -> Option<Self> {
        if waypoints.is_empty() {
            return None;
        }
        Some(Self { waypoints, next: 0 })
    }

    /// The waypoint being flown to, counted from 0.
    #[must_use]
    pub const fn current(&self) -> usize {
        self.next
    }

    /// True once the last waypoint has been reached.
    #[must_use]
    pub fn finished(&self) -> bool {
        self.next >= self.waypoints.len()
    }

    /// The position setpoint for a vehicle at `position_w`: the next waypoint, moving on once
    /// within its acceptance distance; the last waypoint once every one is reached.
    pub fn setpoint(&mut self, position_w: Vec3<World>) -> Setpoint {
        let reached = self
            .waypoints
            .get(self.next)
            .is_some_and(|point| (point.position_m - position_w).norm() <= point.acceptance_m);
        if reached {
            self.next += 1;
        }
        let index = self.next.min(self.waypoints.len().saturating_sub(1));
        let point = self.waypoints.get(index).copied().unwrap_or(Waypoint {
            position_m: position_w,
            yaw_rad: 0.0,
            acceptance_m: 0.0,
        });
        Setpoint::Position {
            position_m: point.position_m,
            yaw_rad: point.yaw_rad,
        }
    }
}

/// What the controller flies: one setpoint, a mission or a trajectory.
#[derive(Clone, Debug, PartialEq)]
pub enum Mode {
    /// A fixed setpoint, in any mode.
    Hold(Setpoint),
    /// A mission.
    Mission(Mission),
    /// A figure-eight, started at `start_s`; before then, its start.
    Track {
        /// The path.
        path: FigureEight,
        /// When it starts, s.
        start_s: f64,
    },
    /// A planned trajectory, started at `start_s`; before then, its start, and after its end,
    /// its end.
    Follow {
        /// The trajectory.
        trajectory: Trajectory,
        /// When it starts, s.
        start_s: f64,
    },
}

impl Mode {
    /// The setpoint at `time_s` for a vehicle at `position_w`.
    pub fn setpoint(&mut self, position_w: Vec3<World>, time_s: f64) -> Setpoint {
        match self {
            Self::Hold(setpoint) => *setpoint,
            Self::Mission(mission) => mission.setpoint(position_w),
            Self::Track { path, start_s } => {
                Setpoint::Track(path.sample((time_s - *start_s).max(0.0)))
            }
            Self::Follow {
                trajectory,
                start_s,
            } => Setpoint::Track(trajectory.sample(time_s - *start_s)),
        }
    }
}
