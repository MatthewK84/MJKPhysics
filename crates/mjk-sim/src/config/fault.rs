//! Parts that fail at a time ([#76](https://github.com/MatthewK84/MJKPhysics/issues/76)): what a
//! scenario's `[[events]]` say of motors, propellers, ESCs and battery cells.

use std::fmt;

use mjk_core::{EngineError, FieldPath};
use serde::Deserialize;

use super::scenario::tick_at_or_after;
use super::sensor_fault::SensorFault;

/// The worst imbalance a propeller can be given, g·mm: 10 g a meter from its axis.
const MAX_IMBALANCE_G_MM: f64 = 10_000.0;

/// Kilogram meters in a gram millimeter.
const KG_M_PER_G_MM: f64 = 1e-6;

/// A motor whose windings open: it turns freely from then on.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotorFailureConfig {
    /// When, s.
    pub time_s: f64,
    /// The rotor's number, from 0, in the order of the airframe file.
    pub rotor: usize,
}

/// A propeller that loses a part of its blades, or all of them.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PropellerDamageConfig {
    /// When, s.
    pub time_s: f64,
    /// The rotor's number, from 0, in the order of the airframe file.
    pub rotor: usize,
    /// The share of its thrust and torque that it still gives, from 0 to 1; 0 if it is gone.
    pub remaining: f64,
    /// Its imbalance from then on, g·mm; as before if absent.
    pub imbalance_g_mm: Option<f64>,
}

/// An ESC that loses track of its motor's turning, and drives it again after a while.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EscDesyncConfig {
    /// When, s.
    pub time_s: f64,
    /// The rotor's number, from 0, in the order of the airframe file.
    pub rotor: usize,
    /// How long the motor is not driven, s.
    pub duration_s: f64,
}

/// Cells of the battery that short: they give no voltage from then on.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CellFailureConfig {
    /// When, s.
    pub time_s: f64,
    /// How many more cells fail.
    pub cells: u32,
}

/// What fails.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fault {
    /// A motor is never driven again.
    Motor {
        /// The rotor's number.
        rotor: usize,
    },
    /// A propeller gives less than it did.
    Propeller {
        /// The rotor's number.
        rotor: usize,
        /// The share of its loads that it still gives; 0 if it is gone.
        remaining: f64,
        /// Its imbalance from then on, kg·m, if it changes.
        imbalance_kg_m: Option<f64>,
    },
    /// An ESC does not drive its motor for a while.
    Esc {
        /// The rotor's number.
        rotor: usize,
        /// How long, in ticks.
        ticks: u64,
    },
    /// Cells of the battery give no voltage.
    Cells {
        /// How many more of them.
        failed: u32,
    },
    /// A sensor gives out something else than it reads.
    Sensor(SensorFault),
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Motor { rotor } => write!(f, "the motor of rotor {rotor} fails"),
            Self::Propeller {
                rotor, remaining, ..
            } if *remaining <= 0.0 => write!(f, "rotor {rotor} loses its propeller"),
            Self::Propeller {
                rotor, remaining, ..
            } => write!(
                f,
                "the propeller of rotor {rotor} is damaged and keeps {remaining} of its thrust"
            ),
            Self::Esc { rotor, ticks } => {
                write!(f, "the ESC of rotor {rotor} loses its motor for {ticks} ms")
            }
            Self::Cells { failed } => write!(f, "{failed} of the battery's cells fail"),
            Self::Sensor(own) => write!(f, "{own}"),
        }
    }
}

impl PropellerDamageConfig {
    /// The fault it describes.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for a share or an imbalance out of range.
    pub(super) fn fault(&self, document: &str, path: &FieldPath) -> Result<Fault, EngineError> {
        within(document, &path.key("remaining"), self.remaining, 1.0)?;
        if let Some(given) = self.imbalance_g_mm {
            let at = path.key("imbalance_g_mm");
            within(document, &at, given, MAX_IMBALANCE_G_MM)?;
        }
        let given = self.imbalance_g_mm.map(|own| own * KG_M_PER_G_MM);
        let is_gone = self.remaining <= 0.0;
        Ok(Fault::Propeller {
            rotor: self.rotor,
            remaining: self.remaining,
            imbalance_kg_m: if is_gone { Some(0.0) } else { given },
        })
    }
}

impl EscDesyncConfig {
    /// The fault it describes.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for a duration that is not positive.
    pub(super) fn fault(&self, document: &str, path: &FieldPath) -> Result<Fault, EngineError> {
        Ok(Fault::Esc {
            rotor: self.rotor,
            ticks: lasting(document, path, self.duration_s)?,
        })
    }
}

/// The ticks of a fault at `path` that lasts `duration_s`.
pub(super) fn lasting(
    document: &str,
    path: &FieldPath,
    duration_s: f64,
) -> Result<u64, EngineError> {
    let ticks = tick_at_or_after(duration_s).filter(|ticks| *ticks > 0);
    ticks.ok_or_else(|| {
        let reason = format!("must be positive; found {duration_s}");
        EngineError::config(document, path.key("duration_s"), reason)
    })
}

/// An error unless `value` is from 0 to `most`.
fn within(document: &str, path: &FieldPath, value: f64, most: f64) -> Result<(), EngineError> {
    if (0.0..=most).contains(&value) {
        return Ok(());
    }
    let reason = format!("must be from 0 to {most}; found {value}");
    Err(EngineError::config(document, path.clone(), reason))
}
