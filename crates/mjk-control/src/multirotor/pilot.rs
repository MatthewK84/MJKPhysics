//! A pilot's sticks as setpoints for the cascade
//! ([#39](https://github.com/MatthewK84/MJKPhysics/issues/39)).
//!
//! A full stick asks for the airframe's own limit: its largest tilt, speed, climb or yaw rate. Only
//! acro has no such limit, so its command says the body rates themselves.

use std::f64::consts::FRAC_PI_2;
use std::fmt;

use mjk_dynamics::RigidBodyState;
use mjk_math::{Body, EulerAngles, Rotation, Vec3, World};

use super::cascade::VehicleLimits;
use super::flat::FlatOutput;
use super::gains::Gains;
use super::modes::Setpoint;
use super::velocity::MIN_THRUST_FRACTION;

/// The fastest body rate acro may ask for, rad/s: 2000°/s, what common rate gyroscopes measure.
pub const MAX_ACRO_RATE_RAD_S: f64 = 34.906_585_039_886_59;

/// Released sticks hold a position or a height once the vehicle is slower than this, m/s.
pub const STOPPED_M_S: f64 = 0.3;

/// Four sticks, each from −1 to 1 and 0 when released.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sticks {
    /// Right is positive.
    pub roll: f64,
    /// Back is positive: the nose goes up.
    pub pitch: f64,
    /// Right is positive.
    pub yaw: f64,
    /// Up is positive.
    pub throttle: f64,
}

/// What the pilot asks for, and in which mode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PilotCommand {
    /// Body rates; released sticks stop the turning and leave the tilt.
    Acro {
        /// Body rates, rad/s.
        rates_rad_s: Vec3<Body>,
        /// The throttle stick, from −1 to 1.
        throttle: f64,
    },
    /// Tilt angles and thrust; released sticks level the vehicle.
    Angle(Sticks),
    /// Tilt angles and climb rate; a released throttle holds the height.
    Altitude(Sticks),
    /// Speeds along the heading and climb rate; released sticks stop and hold the place.
    Position(Sticks),
}

/// A command outside its range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PilotError {
    /// Which part of the command.
    pub axis: &'static str,
    /// What it was.
    pub value: f64,
    /// The largest size it may have.
    pub limit: f64,
}

impl fmt::Display for PilotError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self { axis, value, limit } = self;
        write!(f, "{axis} must be from -{limit} to {limit}; found {value}")
    }
}

impl std::error::Error for PilotError {}

impl PilotCommand {
    /// `sticks` in the mode called `"acro"`, `"angle"`, `"altitude"` or `"position"`; none in any other.
    /// In acro mode the first three sticks are the body rates, rad/s.
    #[must_use]
    pub fn named(mode: &str, sticks: Sticks) -> Option<Self> {
        match mode {
            "acro" => Some(Self::Acro {
                rates_rad_s: Vec3::new(sticks.roll, sticks.pitch, sticks.yaw),
                throttle: sticks.throttle,
            }),
            "angle" => Some(Self::Angle(sticks)),
            "altitude" => Some(Self::Altitude(sticks)),
            "position" => Some(Self::Position(sticks)),
            _ => None,
        }
    }

    /// Checks every part of the command.
    ///
    /// # Errors
    ///
    /// A [`PilotError`] naming the first part that is out of range or not a number.
    pub fn check(&self) -> Result<(), PilotError> {
        let (turns, throttle, limit) = match *self {
            Self::Acro {
                rates_rad_s,
                throttle,
            } => (rates_rad_s.to_array(), throttle, MAX_ACRO_RATE_RAD_S),
            Self::Angle(sticks) | Self::Altitude(sticks) | Self::Position(sticks) => (
                [sticks.roll, sticks.pitch, sticks.yaw],
                sticks.throttle,
                1.0,
            ),
        };
        let [roll, pitch, yaw] = turns;
        let parts = [
            ("roll", roll, limit),
            ("pitch", pitch, limit),
            ("yaw", yaw, limit),
            ("throttle", throttle, 1.0),
        ];
        let fault = parts.iter().find(|(_, value, most)| {
            // False for NaN too.
            let within = value.abs() <= *most;
            !within
        });
        fault.map_or(Ok(()), |&(axis, value, most)| {
            Err(PilotError {
                axis,
                value,
                limit: most,
            })
        })
    }

    /// True if `other` is of the same mode.
    #[must_use]
    pub fn same_mode(&self, other: &Self) -> bool {
        std::mem::discriminant(self) == std::mem::discriminant(other)
    }
}

/// A pilot at the sticks: the last command, and what released sticks hold.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pilot {
    command: PilotCommand,
    place_m: Option<(f64, f64)>,
    down_m: Option<f64>,
    heading_rad: Option<f64>,
}

impl Pilot {
    /// A pilot asking for `command`, with nothing held yet.
    #[must_use]
    pub const fn new(command: PilotCommand) -> Self {
        Self {
            command,
            place_m: None,
            down_m: None,
            heading_rad: None,
        }
    }

    /// The last command.
    #[must_use]
    pub const fn command(&self) -> &PilotCommand {
        &self.command
    }

    /// Asks for `command` from now on. Another mode holds anew.
    pub fn ask(&mut self, command: PilotCommand) {
        if self.command.same_mode(&command) {
            self.command = command;
        } else {
            *self = Self::new(command);
        }
    }

    /// The setpoint for a vehicle in `state`, within the limits of `gains`.
    pub fn setpoint(
        &mut self,
        state: &RigidBodyState,
        limits: &VehicleLimits,
        gains: &Gains,
    ) -> Setpoint {
        match self.command {
            PilotCommand::Acro {
                rates_rad_s,
                throttle,
            } => Setpoint::Acro {
                rates_rad_s,
                thrust_n: thrust_for(throttle, limits),
            },
            PilotCommand::Angle(sticks) => {
                let (roll, pitch) = within_circle(sticks.roll, sticks.pitch);
                Setpoint::Angle {
                    roll_rad: roll * gains.max_tilt_rad,
                    pitch_rad: pitch * gains.max_tilt_rad,
                    yaw_rate_rad_s: sticks.yaw * gains.max_yaw_rate_rad_s,
                    thrust_n: thrust_for(sticks.throttle, limits),
                }
            }
            PilotCommand::Altitude(sticks) => {
                let (roll, pitch) = within_circle(sticks.roll, sticks.pitch);
                Setpoint::AltitudeHold {
                    roll_rad: roll * gains.max_tilt_rad,
                    pitch_rad: pitch * gains.max_tilt_rad,
                    yaw_rate_rad_s: sticks.yaw * gains.max_yaw_rate_rad_s,
                    climb_m_s: self.climb(sticks.throttle, state, gains),
                }
            }
            PilotCommand::Position(sticks) => self.place(sticks, state, gains),
        }
    }

    /// Altitude hold's climb rate: the stick's, or toward the height held.
    fn climb(&mut self, throttle: f64, state: &RigidBodyState, gains: &Gains) -> f64 {
        let down_m = state.position_m.z;
        self.hold_height(throttle, state);
        let climb_m_s = self.down_m.map_or_else(
            || climb_for(throttle, gains),
            |held_m| gains.position_z_p * (down_m - held_m),
        );
        climb_m_s
            .min(gains.max_climb_m_s)
            .max(-gains.max_descent_m_s)
    }

    /// Position mode's setpoint: a stick that is moved gives a speed, and what is released stops
    /// and then holds, each of the horizontal, the vertical and the heading by itself.
    fn place(&mut self, sticks: Sticks, state: &RigidBodyState, gains: &Gains) -> Setpoint {
        let position_m = state.position_m;
        let heading_rad = state.q_wb.to_euler().yaw_rad;
        let moving = is_moved(sticks.roll) || is_moved(sticks.pitch);
        let velocity_w = state.velocity_m_s;
        let speed_m_s = Vec3::<World>::new(velocity_w.x, velocity_w.y, 0.0).norm();
        self.place_m = held(
            self.place_m,
            moving,
            speed_m_s,
            (position_m.x, position_m.y),
        );
        self.hold_height(sticks.throttle, state);
        let (roll, pitch) = within_circle(sticks.roll, sticks.pitch);
        let over_ground = Rotation::<World, Body>::from_euler(EulerAngles {
            yaw_rad: heading_rad,
            pitch_rad: 0.0,
            roll_rad: 0.0,
        })
        .rotate(Vec3::<Body>::new(-pitch, roll, 0.0) * gains.max_speed_xy_m_s);
        let (north_m, east_m) = self.place_m.unwrap_or((position_m.x, position_m.y));
        let down_m = self.down_m.unwrap_or(position_m.z);
        let yaw_rad = self.turn(sticks.yaw, heading_rad, gains);
        Setpoint::Track(FlatOutput {
            velocity_m_s: Vec3::new(
                over_ground.x,
                over_ground.y,
                -climb_for(sticks.throttle, gains),
            ),
            ..FlatOutput::hold(Vec3::new(north_m, east_m, down_m), yaw_rad)
        })
    }

    /// Keeps the height once a released throttle has stopped the vehicle, and lets it go when the
    /// throttle moves.
    fn hold_height(&mut self, throttle: f64, state: &RigidBodyState) {
        self.down_m = held(
            self.down_m,
            is_moved(throttle),
            state.velocity_m_s.z.abs(),
            state.position_m.z,
        );
    }

    /// The heading to ask for: ahead of the vehicle's by as much as makes the yaw loop turn at the
    /// stick's rate, or the one it had when the stick was released.
    fn turn(&mut self, yaw: f64, heading_rad: f64, gains: &Gains) -> f64 {
        if is_moved(yaw) && gains.yaw_p > 0.0 {
            self.heading_rad = None;
            let lead_rad = yaw * gains.max_yaw_rate_rad_s / gains.yaw_p;
            return heading_rad + lead_rad.clamp(-FRAC_PI_2, FRAC_PI_2);
        }
        *self.heading_rad.get_or_insert(heading_rad)
    }
}

/// What to hold: nothing while the stick is moved or the vehicle has not stopped yet, then what is
/// `now`.
fn held<T>(before: Option<T>, moved: bool, speed_m_s: f64, now: T) -> Option<T> {
    if moved {
        return None;
    }
    before.or_else(|| (speed_m_s < STOPPED_M_S).then_some(now))
}

/// True for a stick that is not exactly released. A front end's deadband makes small ones 0.
fn is_moved(stick: f64) -> bool {
    stick.abs() > 0.0
}

/// Roll and pitch sticks in a corner ask for no more than either alone.
fn within_circle(roll: f64, pitch: f64) -> (f64, f64) {
    let size = Vec3::<Body>::new(roll, pitch, 0.0).norm().max(1.0);
    (roll / size, pitch / size)
}

/// The climb rate, m/s, for a throttle stick.
fn climb_for(throttle: f64, gains: &Gains) -> f64 {
    throttle.max(0.0) * gains.max_climb_m_s + throttle.min(0.0) * gains.max_descent_m_s
}

/// The thrust, N, for a throttle stick: hover's when released, the most there is at the top, and at
/// the bottom the little that keeps the rotors turning the vehicle.
fn thrust_for(throttle: f64, limits: &VehicleLimits) -> f64 {
    let most = limits.max_thrust_n.max(0.0);
    let least = MIN_THRUST_FRACTION * most;
    let hover = (limits.mass_kg * limits.gravity_m_s2).min(most).max(least);
    hover + throttle.max(0.0) * (most - hover) + throttle.min(0.0) * (hover - least)
}
