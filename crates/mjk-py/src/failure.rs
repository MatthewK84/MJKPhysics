//! Engine errors as Python exceptions.

use mjk_core::EngineError;
use mjk_sim::failure::FailureKind;
use mjk_sim::scenario::FlyError;
use pyo3::PyErr;
use pyo3::exceptions::{PyArithmeticError, PyRuntimeError, PyValueError};

pyo3::create_exception!(
    mjkphysics,
    ConfigError,
    PyValueError,
    "A scenario or airframe is malformed, or not one that can fly together, or a pilot's command is out of range."
);
pyo3::create_exception!(
    mjkphysics,
    NumericalError,
    PyArithmeticError,
    "The state stopped being finite, or left its physical range."
);
pyo3::create_exception!(
    mjkphysics,
    ConvergenceError,
    PyArithmeticError,
    "A solver did not converge."
);
pyo3::create_exception!(
    mjkphysics,
    SimulationError,
    PyRuntimeError,
    "The vehicle could not be built or trimmed, or the run failed in another way."
);

/// The exception for a failure of `kind`.
pub fn raise(kind: FailureKind, message: String) -> PyErr {
    match kind {
        FailureKind::Config => ConfigError::new_err(message),
        FailureKind::Numerical => NumericalError::new_err(message),
        FailureKind::Convergence => ConvergenceError::new_err(message),
        FailureKind::Simulation => SimulationError::new_err(message),
    }
}

/// The exception for an error of the engine.
pub fn engine(error: &EngineError) -> PyErr {
    raise(FailureKind::from(error), error.to_string())
}

/// The exception for a flight that failed.
pub fn flight(error: &FlyError) -> PyErr {
    raise(FailureKind::from(error), error.to_string())
}
