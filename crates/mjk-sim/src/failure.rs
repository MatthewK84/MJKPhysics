//! What kind of failure an error is, for front ends in languages whose errors have names: `ConfigError`
//! and so on.

use mjk_core::EngineError;

use crate::scenario::FlyError;

/// What kind of failure an error reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FailureKind {
    /// A scenario or airframe is malformed, or not one a scenario can fly, or a pilot's command is
    /// out of range.
    Config,
    /// The state stopped being finite, or left its physical range.
    Numerical,
    /// A solver did not converge.
    Convergence,
    /// The vehicle could not be built or trimmed, or the run failed in another way.
    Simulation,
}

impl FailureKind {
    /// The name of its exception.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Config => "ConfigError",
            Self::Numerical => "NumericalError",
            Self::Convergence => "ConvergenceError",
            Self::Simulation => "SimulationError",
        }
    }
}

impl From<&EngineError> for FailureKind {
    fn from(error: &EngineError) -> Self {
        match error {
            EngineError::Config { .. } => Self::Config,
            EngineError::Numerical { .. } => Self::Numerical,
            EngineError::Convergence { .. } => Self::Convergence,
            // The error may gain kinds that this crate does not know yet.
            _ => Self::Simulation,
        }
    }
}

impl From<&FlyError> for FailureKind {
    fn from(error: &FlyError) -> Self {
        match error {
            FlyError::State(state) => state.into(),
            FlyError::Rotors { .. }
            | FlyError::Aircraft(_)
            | FlyError::Wind(_)
            | FlyError::Ground(_)
            | FlyError::Outblown { .. }
            | FlyError::Unsensed
            | FlyError::Sensors(_)
            | FlyError::Fault(_)
            | FlyError::Command(_)
            | FlyError::Output(_) => Self::Config,
            FlyError::Flight(_)
            | FlyError::Rate(_)
            | FlyError::Record(_)
            | FlyError::Log(_)
            | FlyError::Unpiloted
            | FlyError::Piloted => Self::Simulation,
        }
    }
}
