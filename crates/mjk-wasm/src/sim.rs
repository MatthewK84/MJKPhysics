//! A scenario flown from JavaScript.

use mjk_sim::config::{load_airframe, load_scenario};
use mjk_sim::run_log::hex;
use mjk_sim::scenario::Session;
use mjk_sim::snapshot::{Snapshot, fields};
use wasm_bindgen::prelude::wasm_bindgen;

use crate::failure::Failure;

/// What errors call the scenario, whose own file name the engine never sees.
pub(crate) const SCENARIO_NAME: &str = "scenario";

/// A scenario in flight, with a copy of its state for JavaScript to read in place.
#[wasm_bindgen]
pub struct Sim {
    session: Session,
    /// On the heap, so its address holds for as long as the `Sim` lives.
    snapshot: Box<Snapshot>,
}

#[wasm_bindgen]
impl Sim {
    /// Starts a scenario from the text of its file and of the airframe file it names
    /// (`airframe_file` says which).
    ///
    /// # Errors
    ///
    /// Throws a `ConfigError` if either text is malformed or the airframe is not a quadrotor, and
    /// a `SimulationError` if the vehicle cannot be built or trimmed in hover.
    #[wasm_bindgen(constructor)]
    pub fn new(scenario_toml: &str, airframe_toml: &str) -> Result<Self, Failure> {
        let scenario = load_scenario(SCENARIO_NAME, scenario_toml)?;
        let airframe = load_airframe(&scenario.airframe, airframe_toml)?.airframe;
        let session = Session::new(&scenario, &airframe)?;
        let snapshot = Box::new(session.snapshot());
        Ok(Self { session, snapshot })
    }

    /// Advances by `ticks` milliseconds of flight, or by as many as are left, updates the
    /// snapshot, and returns how many were flown. Allocates nothing.
    ///
    /// # Errors
    ///
    /// Throws a `NumericalError` naming the quantity if the state stops being finite; the
    /// snapshot then shows the state at that tick.
    pub fn step(&mut self, ticks: u32) -> Result<u32, Failure> {
        let flown = self.session.step(ticks);
        *self.snapshot = self.session.snapshot();
        Ok(flown?)
    }

    /// The address of the snapshot in WebAssembly memory: 64-bit floats, one for each of
    /// `snapshot_fields`, in that order. It holds until `free`.
    #[must_use]
    pub fn snapshot_ptr(&self) -> *const f64 {
        self.snapshot.as_ptr()
    }

    /// True at the scenario's end.
    #[must_use]
    pub fn finished(&self) -> bool {
        self.session.finished()
    }

    /// The fingerprint of the state now, as `mjk run` prints it.
    #[must_use]
    pub fn state_hash(&self) -> String {
        hex(self.session.state_hash())
    }
}

/// The airframe file a scenario names, relative to the scenario's own file.
///
/// # Errors
///
/// Throws a `ConfigError` if the scenario is malformed.
#[wasm_bindgen]
pub fn airframe_file(scenario_toml: &str) -> Result<String, Failure> {
    Ok(load_scenario(SCENARIO_NAME, scenario_toml)?.airframe)
}

/// The names of the snapshot's fields, in order.
#[wasm_bindgen]
#[must_use]
pub fn snapshot_fields() -> Vec<String> {
    fields().map(|field| field.name.to_owned()).collect()
}
