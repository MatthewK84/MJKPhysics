//! Python bindings of the engine ([#78](https://github.com/MatthewK84/MJKPhysics/issues/78)).
//!
//! A front end, not part of the engine. The classes and functions here only convert, and the Python
//! package in `python/mjkphysics` wraps them: it reads files and makes `NumPy` arrays. What they fly is
//! [`mjk_sim::flyable::AnySession`], which `mjk run` flies too, so both end with the same fingerprint.
//! `PyO3`'s macros write the unsafe code at the boundary; this crate contains none of its own.

mod engine;
mod failure;

/// What Python imports as `mjkphysics._engine`.
#[pyo3::pymodule]
mod _engine {
    #[pymodule_export]
    use crate::engine::{Engine, airframe_file, snapshot_fields, telemetry_fields, terrain_file};
    #[pymodule_export]
    use crate::failure::{ConfigError, ConvergenceError, NumericalError, SimulationError};
}
