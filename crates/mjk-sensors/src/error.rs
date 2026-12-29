//! Why a sensor cannot be built.

use std::fmt;

/// A number of a sensor that is not finite, or lies outside what the model accepts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorError {
    /// What the number is.
    pub name: &'static str,
    /// The number.
    pub value: f64,
    /// What it must be.
    pub need: &'static str,
}

impl fmt::Display for SensorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self { name, value, need } = self;
        write!(f, "a {name} of {value} is not usable: it must be {need}")
    }
}

impl std::error::Error for SensorError {}

/// Refuses `value` unless it is finite and `ok`.
pub(crate) fn check(
    name: &'static str,
    value: f64,
    ok: bool,
    need: &'static str,
) -> Result<(), SensorError> {
    if ok && value.is_finite() {
        Ok(())
    } else {
        Err(SensorError { name, value, need })
    }
}

/// Refuses `value` unless it is finite and zero or more.
pub(crate) fn check_size(name: &'static str, value: f64) -> Result<(), SensorError> {
    check(name, value, value >= 0.0, "zero or more")
}
