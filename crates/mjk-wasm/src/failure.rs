//! Engine errors as JavaScript exceptions.

use std::fmt;

use mjk_core::EngineError;
use mjk_sim::failure::FailureKind;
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
        Self {
            kind: FailureKind::from(&error),
            message: error.to_string(),
        }
    }
}

impl From<FlyError> for Failure {
    fn from(error: FlyError) -> Self {
        Self {
            kind: FailureKind::from(&error),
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
