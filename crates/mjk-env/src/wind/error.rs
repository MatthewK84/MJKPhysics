//! Why a wind cannot be built.

use std::fmt;

/// Why a wind cannot be built.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WindError {
    /// A number is not finite, or lies outside what the model accepts.
    Value {
        /// What the number is.
        name: &'static str,
        /// The number.
        value: f64,
        /// What it must be.
        need: &'static str,
    },
    /// The physics rate is too low for the turbulence filters.
    Rate {
        /// The rate, Hz.
        physics_hz: u32,
    },
}

impl fmt::Display for WindError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Value { name, value, need } => {
                write!(f, "a {name} of {value} is not usable: it must be {need}")
            }
            Self::Rate { physics_hz } => write!(
                f,
                "turbulence needs a physics rate of at least {} Hz, not {physics_hz} Hz",
                super::MIN_PHYSICS_HZ
            ),
        }
    }
}

impl std::error::Error for WindError {}

/// `value` if `ok` and finite, else the error that says what it must be.
pub(super) fn checked(
    name: &'static str,
    value: f64,
    ok: bool,
    need: &'static str,
) -> Result<f64, WindError> {
    if ok && value.is_finite() {
        Ok(value)
    } else {
        Err(WindError::Value { name, value, need })
    }
}
