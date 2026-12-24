//! The cascade's gains, in acceleration units so that they carry over between airframes: the
//! rate loop's output is an angular acceleration and the velocity loop's an acceleration; the
//! airframe's inertia and mass turn them into moments and thrust.

use std::fmt;

use super::pid::PidGains;

/// The gains of every loop.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gains {
    /// Roll, pitch and yaw rate loops: angular acceleration, rad/s², per rad/s of rate error.
    pub rate: [PidGains; 3],
    /// Tilt: body rate, rad/s, per radian of tilt error, 1/s.
    pub tilt_p: f64,
    /// Yaw: body rate, rad/s, per radian of yaw error, 1/s.
    pub yaw_p: f64,
    /// The largest roll and pitch rate the attitude loop asks for, rad/s.
    pub max_tilt_rate_rad_s: f64,
    /// The largest yaw rate the attitude loop asks for, rad/s.
    pub max_yaw_rate_rad_s: f64,
    /// North and east velocity loops: acceleration, m/s², per m/s of velocity error.
    pub velocity_xy: PidGains,
    /// The down velocity loop.
    pub velocity_z: PidGains,
    /// North and east position: velocity, m/s, per meter of position error, 1/s.
    pub position_xy_p: f64,
    /// Down position.
    pub position_z_p: f64,
    /// The largest tilt of the thrust from the vertical, rad.
    pub max_tilt_rad: f64,
    /// The largest horizontal speed the position loop asks for, m/s.
    pub max_speed_xy_m_s: f64,
    /// The largest climb speed the position loop asks for, m/s.
    pub max_climb_m_s: f64,
    /// The largest descent speed the position loop asks for, m/s.
    pub max_descent_m_s: f64,
}

impl Default for Gains {
    /// Gains that meet the documented step-response targets on the example quadrotor, and with which
    /// it settles after large steps. A higher roll and pitch rate P is quicker, but its slow motors
    /// can then leave it rocking for good.
    fn default() -> Self {
        let roll_pitch = PidGains {
            p: 140.0,
            i: 150.0,
            d: 4.8,
            ff: 0.0,
            integral_limit: 30.0,
            d_cutoff_hz: 30.0,
        };
        let yaw = PidGains {
            p: 30.0,
            i: 20.0,
            d: 0.0,
            ff: 0.0,
            integral_limit: 5.0,
            d_cutoff_hz: 30.0,
        };
        Self {
            rate: [roll_pitch, roll_pitch, yaw],
            tilt_p: 11.0,
            yaw_p: 4.0,
            max_tilt_rate_rad_s: 3.0,
            max_yaw_rate_rad_s: 2.0,
            velocity_xy: PidGains {
                p: 4.0,
                i: 0.5,
                d: 0.0,
                ff: 0.0,
                integral_limit: 3.0,
                d_cutoff_hz: 5.0,
            },
            velocity_z: PidGains {
                p: 5.0,
                i: 1.0,
                d: 0.0,
                ff: 0.0,
                integral_limit: 3.0,
                d_cutoff_hz: 5.0,
            },
            position_xy_p: 1.5,
            position_z_p: 1.5,
            max_tilt_rad: 35.0_f64.to_radians(),
            max_speed_xy_m_s: 12.0,
            max_climb_m_s: 3.0,
            max_descent_m_s: 1.5,
        }
    }
}

/// What kind of quantity a gain is, so a file can be checked against it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GainKind {
    /// Per second, such as a proportional gain, 1/s.
    PerSecond,
    /// Per second squared, an integral gain, 1/s².
    PerSecondSquared,
    /// A pure number, such as a derivative gain.
    Pure,
    /// A frequency, Hz.
    Frequency,
    /// An angle, rad.
    Angle,
    /// An angular rate, rad/s.
    AngularRate,
    /// A speed, m/s.
    Speed,
}

/// A gain's name in the airframe file and its kind.
pub const GAIN_NAMES: [(&str, GainKind); 29] = [
    ("roll_rate_p", GainKind::PerSecond),
    ("roll_rate_i", GainKind::PerSecondSquared),
    ("roll_rate_d", GainKind::Pure),
    ("roll_rate_ff", GainKind::PerSecond),
    ("pitch_rate_p", GainKind::PerSecond),
    ("pitch_rate_i", GainKind::PerSecondSquared),
    ("pitch_rate_d", GainKind::Pure),
    ("pitch_rate_ff", GainKind::PerSecond),
    ("yaw_rate_p", GainKind::PerSecond),
    ("yaw_rate_i", GainKind::PerSecondSquared),
    ("yaw_rate_d", GainKind::Pure),
    ("yaw_rate_ff", GainKind::PerSecond),
    ("rate_d_cutoff", GainKind::Frequency),
    ("attitude_p", GainKind::PerSecond),
    ("yaw_p", GainKind::PerSecond),
    ("max_tilt_rate", GainKind::AngularRate),
    ("max_yaw_rate", GainKind::AngularRate),
    ("velocity_p", GainKind::PerSecond),
    ("velocity_i", GainKind::PerSecondSquared),
    ("velocity_d", GainKind::Pure),
    ("velocity_z_p", GainKind::PerSecond),
    ("velocity_z_i", GainKind::PerSecondSquared),
    ("velocity_z_d", GainKind::Pure),
    ("position_p", GainKind::PerSecond),
    ("position_z_p", GainKind::PerSecond),
    ("max_tilt", GainKind::Angle),
    ("max_speed", GainKind::Speed),
    ("max_climb", GainKind::Speed),
    ("max_descent", GainKind::Speed),
];

/// The kind of the gain named `name`, if there is one.
#[must_use]
pub fn gain_kind(name: &str) -> Option<GainKind> {
    GAIN_NAMES
        .iter()
        .find(|(known, _)| *known == name)
        .map(|(_, kind)| *kind)
}

/// A gain that cannot be set.
#[derive(Clone, Debug, PartialEq)]
pub enum GainError {
    /// No gain has this name.
    Unknown(String),
    /// The value is not finite, or is negative.
    Value {
        /// The gain.
        name: String,
        /// Its value.
        value: f64,
    },
}

impl fmt::Display for GainError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unknown(name) => write!(f, "`{name}` is not a gain of this controller"),
            Self::Value { name, value } => {
                write!(
                    f,
                    "gain `{name}` must be finite and not negative, not {value}"
                )
            }
        }
    }
}

impl std::error::Error for GainError {}

impl Gains {
    /// These gains with the one named `name` set to `value`, in SI units.
    ///
    /// # Errors
    ///
    /// A [`GainError`] for a name that is not in [`GAIN_NAMES`], or a value that is negative or
    /// not finite.
    pub fn with(mut self, name: &str, value: f64) -> Result<Self, GainError> {
        if !(value.is_finite() && value >= 0.0) {
            return Err(GainError::Value {
                name: name.to_owned(),
                value,
            });
        }
        let slot = self
            .slot(name)
            .ok_or_else(|| GainError::Unknown(name.to_owned()))?;
        *slot = value;
        if name == "rate_d_cutoff" {
            for axis in &mut self.rate {
                axis.d_cutoff_hz = value;
            }
        }
        Ok(self)
    }

    /// The field that holds the gain named `name`.
    fn slot(&mut self, name: &str) -> Option<&mut f64> {
        if name.contains("_rate_") {
            return self.rate_slot(name);
        }
        Some(match name {
            "rate_d_cutoff" => &mut self.rate.first_mut()?.d_cutoff_hz,
            "attitude_p" => &mut self.tilt_p,
            "yaw_p" => &mut self.yaw_p,
            "max_tilt_rate" => &mut self.max_tilt_rate_rad_s,
            "max_yaw_rate" => &mut self.max_yaw_rate_rad_s,
            "velocity_p" => &mut self.velocity_xy.p,
            "velocity_i" => &mut self.velocity_xy.i,
            "velocity_d" => &mut self.velocity_xy.d,
            "velocity_z_p" => &mut self.velocity_z.p,
            "velocity_z_i" => &mut self.velocity_z.i,
            "velocity_z_d" => &mut self.velocity_z.d,
            "position_p" => &mut self.position_xy_p,
            "position_z_p" => &mut self.position_z_p,
            "max_tilt" => &mut self.max_tilt_rad,
            "max_speed" => &mut self.max_speed_xy_m_s,
            "max_climb" => &mut self.max_climb_m_s,
            "max_descent" => &mut self.max_descent_m_s,
            _ => return None,
        })
    }

    /// The rate-loop field named `name`, such as `pitch_rate_i`.
    fn rate_slot(&mut self, name: &str) -> Option<&mut f64> {
        let (axis, term) = name.split_once("_rate_")?;
        let index = ["roll", "pitch", "yaw"]
            .iter()
            .position(|known| *known == axis)?;
        let gains = self.rate.get_mut(index)?;
        Some(match term {
            "p" => &mut gains.p,
            "i" => &mut gains.i,
            "d" => &mut gains.d,
            "ff" => &mut gains.ff,
            _ => return None,
        })
    }
}
