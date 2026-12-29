//! Engine errors as JavaScript exceptions.

use std::fmt;

use mjk_core::EngineError;
use mjk_sim::scenario::FlyError;
use wasm_bindgen::JsValue;
use wasm_bindgen::prelude::wasm_bindgen;

#[wasm_bindgen]
extern "C" {
    /// JavaScript's `Error`.
    type Error;

    #[wasm_bindgen(constructor)]
    fn new(message: &str) -> Error;

    #[wasm_bindgen(method, setter)]
    fn set_name(this: &Error, name: &str);
}

/// What kind of failure an exception reports: its `name` in JavaScript.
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
    /// The exception's `name`.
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

/// A failure on its way to JavaScript: the engine's message and its kind.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Failure {
    /// What kind of failure.
    pub kind: FailureKind,
    /// The engine's message.
    pub message: String,
}

impl fmt::Display for Failure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.kind.name(), self.message)
    }
}

impl From<EngineError> for Failure {
    fn from(error: EngineError) -> Self {
        let kind = match error {
            EngineError::Config { .. } => FailureKind::Config,
            EngineError::Numerical { .. } => FailureKind::Numerical,
            EngineError::Convergence { .. } => FailureKind::Convergence,
            // The engine may gain kinds this crate does not know yet.
            _ => FailureKind::Simulation,
        };
        Self {
            kind,
            message: error.to_string(),
        }
    }
}

impl From<FlyError> for Failure {
    fn from(error: FlyError) -> Self {
        let kind = match error {
            FlyError::State(state) => return state.into(),
            FlyError::Rotors { .. }
            | FlyError::Aircraft(_)
            | FlyError::Wind(_)
            | FlyError::Ground(_)
            | FlyError::Outblown { .. }
            | FlyError::Unsensed
            | FlyError::Sensors(_)
            | FlyError::Fault(_)
            | FlyError::Command(_) => FailureKind::Config,
            FlyError::Flight(_)
            | FlyError::Rate(_)
            | FlyError::Record(_)
            | FlyError::Log(_)
            | FlyError::Unpiloted => FailureKind::Simulation,
        };
        Self {
            kind,
            message: error.to_string(),
        }
    }
}

/// An `Error` with the failure's kind as its `name`. Only JavaScript can make one, so this
/// panics in a native build.
impl From<Failure> for JsValue {
    fn from(failure: Failure) -> Self {
        let error = Error::new(&failure.message);
        error.set_name(failure.kind.name());
        error.into()
    }
}
