//! How a fixed-wing aircraft gets into the air
//! ([#58](https://github.com/MatthewK84/MJKPhysics/issues/58)): the `[launch]` table of a route.

use mjk_core::{EngineError, FieldPath};
use serde::Deserialize;

/// The steepest launch a file may ask for, degrees.
const MAX_CLIMB_DEG: f64 = 60.0;

/// The longest throw a file may ask for, s: far longer than an arm can push.
const MAX_THROW_S: f64 = 5.0;

/// The longest a file may keep the motor off after the release, s.
const MAX_DELAY_S: f64 = 10.0;

/// The longest a file may keep the aircraft waiting for the push, s.
const MAX_WAIT_S: f64 = 600.0;

/// The `[launch]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaunchConfig {
    /// What pushes the aircraft.
    pub push: PushConfig,
    /// How steeply it leaves, degrees above the horizontal.
    pub climb_deg: f64,
    /// The heading in which it leaves, degrees clockwise from north; that of the first leg if absent.
    pub heading_deg: Option<f64>,
    /// How long after the release the motor may start, s; at once if absent.
    #[serde(default)]
    pub motor_delay_s: f64,
    /// How long the aircraft lies in the launcher before the push, s; not at all if absent. An autopilot
    /// outside the engine takes a while to be ready.
    #[serde(default)]
    pub wait_s: f64,
}

/// What pushes the aircraft: one key naming its kind.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum PushConfig {
    /// A throw by hand.
    Hand {
        /// The impulse of the hand's push, N·s: about the aircraft's mass times the speed it leaves
        /// with.
        impulse_n_s: f64,
        /// How long the hand pushes, s.
        duration_s: f64,
    },
    /// A stretched cord.
    Bungee {
        /// The cord's pull at the start, N.
        force_n: f64,
        /// Its pull at the end of the stroke, where it lets go, N; zero if absent.
        #[serde(default)]
        end_force_n: f64,
        /// How far it pulls, m.
        stroke_m: f64,
    },
}

/// A launch, checked, in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Launch {
    /// What pushes the aircraft.
    pub push: PushConfig,
    /// How steeply it leaves, rad above the horizontal.
    pub climb_rad: f64,
    /// The heading in which it leaves, rad; that of the first leg if none.
    pub heading_rad: Option<f64>,
    /// How long after the release the motor may start, s.
    pub motor_delay_s: f64,
    /// When the push starts, s.
    pub wait_s: f64,
}

impl LaunchConfig {
    /// The launch, checked.
    pub(super) fn resolve(&self, document: &str) -> Result<Launch, EngineError> {
        let own = FieldPath::root().key("launch");
        let within = |path: FieldPath, value: f64, most: f64| {
            if (0.0..=most).contains(&value) {
                return Ok(());
            }
            let reason = format!("must be from 0 to {most}; found {value}");
            Err(EngineError::config(document, path, reason))
        };
        within(own.key("climb_deg"), self.climb_deg, MAX_CLIMB_DEG)?;
        within(own.key("motor_delay_s"), self.motor_delay_s, MAX_DELAY_S)?;
        within(own.key("wait_s"), self.wait_s, MAX_WAIT_S)?;
        if !self.heading_deg.is_none_or(f64::is_finite) {
            let path = own.key("heading_deg");
            return Err(EngineError::config(document, path, "must be finite"));
        }
        self.push.check(document, &own.key("push"))?;
        Ok(Launch {
            push: self.push,
            climb_rad: self.climb_deg.to_radians(),
            heading_rad: self.heading_deg.map(f64::to_radians),
            motor_delay_s: self.motor_delay_s,
            wait_s: self.wait_s,
        })
    }
}

impl PushConfig {
    /// Refuses a push that is not one.
    fn check(&self, document: &str, path: &FieldPath) -> Result<(), EngineError> {
        let positive = |field: FieldPath, value: f64| {
            if value.is_finite() && value > 0.0 {
                return Ok(());
            }
            let reason = format!("must be positive and finite; found {value}");
            Err(EngineError::config(document, field, reason))
        };
        match *self {
            Self::Hand {
                impulse_n_s,
                duration_s,
            } => {
                let own = path.key("hand");
                positive(own.key("impulse_n_s"), impulse_n_s)?;
                positive(own.key("duration_s"), duration_s)?;
                if duration_s <= MAX_THROW_S {
                    return Ok(());
                }
                let reason = format!("must be at most {MAX_THROW_S} s; found {duration_s}");
                Err(EngineError::config(document, own.key("duration_s"), reason))
            }
            Self::Bungee {
                force_n,
                end_force_n,
                stroke_m,
            } => {
                let own = path.key("bungee");
                positive(own.key("force_n"), force_n)?;
                positive(own.key("stroke_m"), stroke_m)?;
                if (0.0..=force_n).contains(&end_force_n) {
                    return Ok(());
                }
                let reason = format!("must be from 0 to `force_n`; found {end_force_n}");
                Err(EngineError::config(
                    document,
                    own.key("end_force_n"),
                    reason,
                ))
            }
        }
    }
}
