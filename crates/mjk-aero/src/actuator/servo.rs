//! A servo and the surface it turns ([#45](https://github.com/MatthewK84/MJKPhysics/issues/45)),
//! Eqs. (ACT-1) to (ACT-5).

use std::ops::{Add, Mul};

use mjk_dynamics::Coordinates;
use mjk_math::{StateHash, StateHasher};

use super::ActuatorError;

/// What a servo is made of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServoData {
    /// Undamped natural frequency, rad/s.
    pub natural_frequency_rad_s: f64,
    /// Damping ratio.
    pub damping: f64,
    /// The largest error it leaves uncorrected, rad.
    pub deadband_rad: f64,
    /// Play between the servo and the surface, from stop to stop, rad.
    pub backlash_rad: f64,
    /// Lowest angle, rad.
    pub min_rad: f64,
    /// Highest angle, rad.
    pub max_rad: f64,
    /// How fast it can turn, rad/s; no limit if `None`.
    pub max_rate_rad_s: Option<f64>,
}

/// A servo's state. The same type holds its rate of change.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ServoState {
    /// The servo's angle, rad.
    pub angle_rad: f64,
    /// How fast it turns, rad/s.
    pub rate_rad_s: f64,
    /// Where the surface was left at the last step, rad: it moves only once the play is taken up.
    pub surface_rad: f64,
}

impl ServoState {
    /// At rest at `angle_rad`, in the middle of the play.
    #[must_use]
    pub const fn resting(angle_rad: f64) -> Self {
        Self {
            angle_rad,
            rate_rad_s: 0.0,
            surface_rad: angle_rad,
        }
    }
}

impl Add for ServoState {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        Self {
            angle_rad: self.angle_rad + other.angle_rad,
            rate_rad_s: self.rate_rad_s + other.rate_rad_s,
            surface_rad: self.surface_rad + other.surface_rad,
        }
    }
}

impl Mul<f64> for ServoState {
    type Output = Self;

    fn mul(self, scale: f64) -> Self {
        Self {
            angle_rad: self.angle_rad * scale,
            rate_rad_s: self.rate_rad_s * scale,
            surface_rad: self.surface_rad * scale,
        }
    }
}

impl Coordinates for ServoState {
    fn positions(self) -> Self {
        Self {
            rate_rad_s: 0.0,
            ..self
        }
    }

    fn velocities(self) -> Self {
        Self {
            rate_rad_s: self.rate_rad_s,
            ..Self::default()
        }
    }

    fn project(self) -> Self {
        self
    }
}

impl StateHash for ServoState {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.angle_rad.hash_state(hasher);
        self.rate_rad_s.hash_state(hasher);
        self.surface_rad.hash_state(hasher);
    }
}

/// A second-order servo with limits, a deadband and backlash.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Servo {
    data: ServoData,
}

/// `value` if `holds`, else the error that names it.
fn checked(name: &'static str, value: f64, holds: bool) -> Result<(), ActuatorError> {
    if holds && value.is_finite() {
        return Ok(());
    }
    Err(ActuatorError::Parameter { name, value })
}

/// `change`, or none of it if it leads further beyond a low or high end already reached.
fn held(change: f64, at_low: bool, at_high: bool) -> f64 {
    let least = if at_low { 0.0 } else { f64::NEG_INFINITY };
    let most = if at_high { 0.0 } else { f64::INFINITY };
    change.clamp(least, most)
}

impl Servo {
    /// A servo made of `data`.
    ///
    /// # Errors
    ///
    /// [`ActuatorError::Parameter`] if the natural frequency, damping or rate limit is not
    /// positive, the deadband or backlash is negative, the limits are not in order, or a value is
    /// not finite.
    pub fn new(data: ServoData) -> Result<Self, ActuatorError> {
        let frequency = data.natural_frequency_rad_s;
        checked("a servo's natural frequency", frequency, frequency > 0.0)?;
        checked("a servo's damping", data.damping, data.damping > 0.0)?;
        checked("a deadband", data.deadband_rad, data.deadband_rad >= 0.0)?;
        checked("a backlash", data.backlash_rad, data.backlash_rad >= 0.0)?;
        checked("a lowest deflection", data.min_rad, true)?;
        let ordered = data.max_rad > data.min_rad;
        checked("a highest deflection", data.max_rad, ordered)?;
        if let Some(rate) = data.max_rate_rad_s {
            checked("a servo's rate limit", rate, rate > 0.0)?;
        }
        Ok(Self { data })
    }

    /// What it is made of.
    #[must_use]
    pub const fn data(&self) -> &ServoData {
        &self.data
    }

    /// The rate of change of `state` under `command_rad`, Eqs. (ACT-1) to (ACT-3).
    #[must_use]
    pub fn rate(&self, state: ServoState, command_rad: f64) -> ServoState {
        let data = &self.data;
        let frequency = data.natural_frequency_rad_s;
        let error = command_rad.clamp(data.min_rad, data.max_rad) - state.angle_rad;
        // Eq. (ACT-2): nothing within the deadband, and the excess over it beyond.
        let corrected = error - error.clamp(-data.deadband_rad, data.deadband_rad);
        let speed = self.limited(state.rate_rad_s);
        let acceleration = frequency * (frequency * corrected - 2.0 * data.damping * speed);
        // At the rate limit it cannot turn faster still.
        let limit = data.max_rate_rad_s.unwrap_or(f64::INFINITY);
        ServoState {
            angle_rad: speed,
            rate_rad_s: held(acceleration, speed <= -limit, speed >= limit),
            surface_rad: 0.0,
        }
    }

    /// The deflection of the surface in `state`: where it was left, unless the servo has taken up
    /// the play and moved it, Eq. (ACT-5).
    #[must_use]
    pub fn deflection(&self, state: &ServoState) -> f64 {
        let play = 0.5 * self.data.backlash_rad;
        let angle = state.angle_rad;
        state.surface_rad.clamp(angle - play, angle + play)
    }

    /// `state` after a step: held at a stop it reached, no faster than the rate limit, and with
    /// the surface where the servo left it, Eqs. (ACT-3) to (ACT-5). Call it once per step.
    #[must_use]
    pub fn settle(&self, state: ServoState) -> ServoState {
        let (low, high) = (self.data.min_rad, self.data.max_rad);
        let angle = state.angle_rad;
        let speed = self.limited(state.rate_rad_s);
        let stopped = ServoState {
            angle_rad: angle.clamp(low, high),
            rate_rad_s: held(speed, angle <= low, angle >= high),
            surface_rad: state.surface_rad,
        };
        ServoState {
            surface_rad: self.deflection(&stopped),
            ..stopped
        }
    }

    /// `rate` within the rate limit.
    fn limited(&self, rate_rad_s: f64) -> f64 {
        self.data
            .max_rate_rad_s
            .map_or(rate_rad_s, |limit| rate_rad_s.clamp(-limit, limit))
    }
}
