//! Control-surface actuators ([#45](https://github.com/MatthewK84/MJKPhysics/issues/45)),
//! Eqs. (ACT-1) to (ACT-7).
//!
//! - [`Servo`]: a second-order response with rate and position limits, a deadband and backlash.
//! - [`Mixer`]: elevator, aileron and rudder to the surfaces an aircraft has, such as elevons or a
//!   V-tail, and back.
//!
//! The book's *Control-surface actuators* page gives the equations.

mod mixer;
mod servo;

use std::fmt;

pub use mixer::{MAX_SURFACES, Mixer};
pub use servo::{Servo, ServoData, ServoState};

/// Why an actuator's data are not usable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ActuatorError {
    /// A value outside its allowed range.
    Parameter {
        /// What the value is.
        name: &'static str,
        /// The value.
        value: f64,
    },
    /// Too few surfaces, or too many.
    Surfaces {
        /// How many there are.
        count: usize,
    },
    /// The surfaces' deflections do not say what the controls are: two controls move the same
    /// surfaces in the same proportions.
    Ambiguous,
}

impl fmt::Display for ActuatorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Parameter { name, value } => {
                write!(f, "{name} must be finite and in range; found {value}")
            }
            Self::Surfaces { count } => {
                write!(
                    f,
                    "there must be 1 to {MAX_SURFACES} surfaces; found {count}"
                )
            }
            Self::Ambiguous => f.write_str(
                "two of elevator, aileron and rudder move the same surfaces in the same \
                 proportions",
            ),
        }
    }
}

impl std::error::Error for ActuatorError {}
