//! A flight stepped from Python.

use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_core::EngineError;
use mjk_sim::config;
use mjk_sim::failure::FailureKind;
use mjk_sim::flyable::{self, AnySession, Flyable};
use mjk_sim::run_log::{ScenarioSource, TerrainSource, hex, record_session};
use mjk_sim::snapshot::fields;
use mjk_sim::telemetry::TELEMETRY_FIELDS;
use pyo3::{Bound, PyResult, Python, pyclass, pyfunction, pymethods, types::PyBytes};

use crate::failure;

/// A scenario or a route in flight.
#[pyclass(module = "mjkphysics._engine")]
pub struct Engine {
    source: ScenarioSource,
    flyable: Flyable,
    session: AnySession,
}

#[pymethods]
impl Engine {
    /// Starts a scenario or a route from the names and the texts of its file and of the airframe file, and the
    /// contents of its terrain file, if it names one. `seed` replaces the scenario's own.
    #[new]
    #[pyo3(signature = (scenario_file, scenario_toml, airframe_toml, terrain=None, seed=None))]
    fn new(
        scenario_file: String,
        scenario_toml: String,
        airframe_toml: String,
        terrain: Option<Vec<u8>>,
        seed: Option<u64>,
    ) -> PyResult<Self> {
        let refused = |error: EngineError| failure::engine(&error);
        let ground = config::terrain_file(&scenario_toml).unwrap_or_default();
        let source = ScenarioSource {
            airframe_file: flyable::airframe_file(&scenario_file, &scenario_toml)
                .map_err(refused)?,
            airframe_text: airframe_toml,
            scenario_file,
            scenario_text: scenario_toml,
            design_text: None,
            terrain: terrain.map(|bytes| TerrainSource::new(ground, bytes)),
        };
        let loaded = source.load().map_err(refused)?;
        let flyable = loaded.flyable.clone().seeded(seed);
        let session = AnySession::new(&flyable, loaded.craft());
        Ok(Self {
            session: session.map_err(|error| failure::flight(&error))?,
            flyable,
            source,
        })
    }

    /// Advances by `ticks` milliseconds of flight, or by as many as are left, and returns how many were flown.
    fn step(&mut self, py: Python<'_>, ticks: u32) -> PyResult<u32> {
        let session = &mut self.session;
        let flown = py.detach(|| session.step(ticks));
        flown.map_err(|error| failure::flight(&error))
    }

    /// Hands the vehicle to a pilot, whose sticks stand like this until the next call.
    fn command(
        &mut self,
        mode: &str,
        roll: f64,
        pitch: f64,
        yaw: f64,
        throttle: f64,
    ) -> PyResult<()> {
        let sticks = Sticks {
            roll,
            pitch,
            yaw,
            throttle,
        };
        let Some(command) = PilotCommand::named(mode, sticks) else {
            let told = format!("a pilot flies acro, angle, altitude or position; found \"{mode}\"");
            return Err(failure::raise(FailureKind::Config, told));
        };
        let given = self.session.command(command);
        given.map_err(|error| failure::flight(&error))
    }

    /// The state now: a 64-bit float for each of `snapshot_fields`, as bytes in this computer's order.
    fn snapshot<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(
            py,
            self.session.snapshot().map(f64::to_ne_bytes).as_flattened(),
        )
    }

    /// What the instruments show now, one float for each of `telemetry_fields`, as `snapshot`.
    fn telemetry<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(
            py,
            self.session
                .telemetry()
                .map(f64::to_ne_bytes)
                .as_flattened(),
        )
    }

    /// The flight so far as a run log, which `mjk replay` flies again and checks.
    fn run_log(&self) -> PyResult<String> {
        let log = record_session(&self.source, &self.flyable, &self.session);
        serde_json::to_string(&log)
            .map_err(|error| failure::raise(FailureKind::Simulation, error.to_string()))
    }

    /// How fast a piloted flight was, m/s, when it came down to height 0 and so ended.
    fn touchdown_speed(&self) -> Option<f64> {
        self.session.touchdown().map(|own| own.speed_m_s)
    }

    /// The fingerprint of the state now, as `mjk run` prints it.
    fn state_hash(&self) -> String {
        hex(self.session.state_hash())
    }

    /// True at the scenario's end, or where a piloted flight came down.
    fn finished(&self) -> bool {
        self.session.finished()
    }

    /// The name in the scenario's file.
    #[getter]
    fn name(&self) -> &str {
        self.flyable.name()
    }

    /// The master seed it flies with.
    #[getter]
    const fn seed(&self) -> u64 {
        self.flyable.seed()
    }

    /// The ticks from the scenario's start to its end.
    #[getter]
    const fn length(&self) -> u64 {
        self.flyable.ticks()
    }
}

/// The airframe file that a scenario names, relative to the scenario's own.
#[pyfunction]
pub fn airframe_file(scenario_file: &str, scenario_toml: &str) -> PyResult<String> {
    flyable::airframe_file(scenario_file, scenario_toml).map_err(|error| failure::engine(&error))
}

/// The terrain file that a scenario names, relative to the scenario's own, if it names one.
#[pyfunction]
pub fn terrain_file(scenario_toml: &str) -> Option<String> {
    config::terrain_file(scenario_toml)
}

/// The names and units of the numbers in a snapshot.
#[pyfunction]
pub fn snapshot_fields() -> Vec<(&'static str, &'static str)> {
    fields().map(|own| (own.name, own.unit)).collect()
}

/// The names and units of the numbers in the telemetry.
#[pyfunction]
pub fn telemetry_fields() -> Vec<(&'static str, &'static str)> {
    let all = TELEMETRY_FIELDS.iter();
    all.map(|own| (own.name, own.unit)).collect()
}
