//! A scenario flown from JavaScript.

use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_sim::autopilot::{Actuators, MAX_SURFACES};
use mjk_sim::config::{self, load_airframe};
use mjk_sim::failure::FailureKind;
use mjk_sim::flight::Craft;
use mjk_sim::flyable::{self, AnySession, Flyable};
use mjk_sim::loading::{Carriers, LOADING_LEN, LOADING_RINGS, LOADING_SECTORS, LoadingRow, STRIPS};
use mjk_sim::run_log::{ScenarioSource, TerrainSource, hex, record_session};
use mjk_sim::scenario::ROTORS;
use mjk_sim::snapshot::{Snapshot, fields};
use mjk_sim::telemetry::{TELEMETRY_FIELDS, Telemetry};
use wasm_bindgen::prelude::wasm_bindgen;

use crate::failure::Failure;

/// What errors call the scenario, whose own file name the engine never sees.
pub(crate) const SCENARIO_NAME: &str = "scenario";

/// A scenario or a route in flight, with a copy of its state for JavaScript to read in place.
#[wasm_bindgen]
pub struct Sim {
    flyable: Flyable,
    source: ScenarioSource,
    session: AnySession,
    /// On the heap, so its address holds for as long as the `Sim` lives.
    snapshot: Box<Snapshot>,
    /// As the snapshot.
    telemetry: Box<Telemetry>,
    /// As the snapshot, but written only when asked for.
    loading: Box<LoadingRow>,
    /// The aircraft's blades and wing.
    carriers: Carriers,
}

/// The outputs `motors` and `surfaces`, if there are as many as an aircraft can have.
fn actuators(motors: &[f64], surfaces: &[f64]) -> Option<Actuators> {
    let mut outputs = Actuators {
        motors: motors.try_into().ok()?,
        ..Actuators::default()
    };
    let slots = outputs.surfaces.get_mut(..surfaces.len())?;
    slots.copy_from_slice(surfaces);
    Some(outputs)
}

#[wasm_bindgen]
impl Sim {
    /// Starts a scenario or a route from the text of its file and of the airframe file it names
    /// (`airframe_file` says which), and from the contents of the `terrain` file, if it names one
    /// (`terrain_file` says which). `seed` replaces the scenario's own, as `mjk run --seed` does. `design` is
    /// the airframe file that the controllers were designed for, if they do not know what they fly: a run
    /// log of a batch has one.
    ///
    /// # Errors
    ///
    /// Throws a `ConfigError` if either text is malformed or the airframe is not a quadrotor, or for a
    /// route not a fixed-wing aircraft, and
    /// a `SimulationError` if the vehicle cannot be built or trimmed in hover.
    #[wasm_bindgen(constructor)]
    pub fn new(
        scenario_toml: &str,
        airframe_toml: &str,
        seed: Option<u64>,
        terrain: Option<Vec<u8>>,
        design: Option<String>,
    ) -> Result<Self, Failure> {
        let mut source = source(scenario_toml, terrain);
        let flyable = source.flyable(SCENARIO_NAME)?.seeded(seed);
        flyable.airframe().clone_into(&mut source.airframe_file);
        airframe_toml.clone_into(&mut source.airframe_text);
        source.design_text = design;
        let load = |text: &str| load_airframe(flyable.airframe(), text).map(|own| own.airframe);
        let airframe = load(airframe_toml)?;
        let known = source.design_text.as_deref().map(load).transpose()?;
        let craft = Craft {
            airframe: &airframe,
            design: known.as_ref().unwrap_or(&airframe),
        };
        let session = AnySession::new(&flyable, craft)?;
        let snapshot = Box::new(session.snapshot());
        let telemetry = Box::new(session.telemetry());
        Ok(Self {
            flyable,
            source,
            session,
            snapshot,
            telemetry,
            loading: Box::new([f64::NAN; LOADING_LEN]),
            carriers: Carriers::of(&airframe),
        })
    }

    /// Advances by `ticks` milliseconds of flight, or by as many as are left, updates the
    /// snapshot and the telemetry, and returns how many were flown. Allocates nothing.
    ///
    /// # Errors
    ///
    /// Throws a `NumericalError` naming the quantity if the state stops being finite; the
    /// snapshot then shows the state at that tick.
    pub fn step(&mut self, ticks: u32) -> Result<u32, Failure> {
        let flown = self.session.step(ticks);
        *self.snapshot = self.session.snapshot();
        *self.telemetry = self.session.telemetry();
        Ok(flown?)
    }

    /// Hands the vehicle to a pilot, whose sticks stand like this until the next call: each from −1
    /// to 1, positive to the right, back for `pitch` and up for `throttle`. `mode` is `"angle"`,
    /// `"altitude"` or `"position"`, or `"acro"`, in which `roll`, `pitch` and `yaw` are body rates
    /// in rad/s instead. The engine reads them every 20 ticks and records what it reads.
    ///
    /// # Errors
    ///
    /// Throws a `ConfigError` for another mode or a value out of range, and a `SimulationError` if the airframe's
    /// controller has no pilot's modes or a route is flown.
    pub fn command(
        &mut self,
        mode: &str,
        roll: f64,
        pitch: f64,
        yaw: f64,
        throttle: f64,
    ) -> Result<(), Failure> {
        let sticks = Sticks {
            roll,
            pitch,
            yaw,
            throttle,
        };
        let Some(command) = PilotCommand::named(mode, sticks) else {
            let message =
                format!("a pilot flies acro, angle, altitude or position; found \"{mode}\"");
            let kind = FailureKind::Config;
            return Err(Failure { kind, message });
        };
        Ok(self.session.command(command)?)
    }

    /// Has the aircraft do what an autopilot outside the engine said, from now until the next call: `motors`
    /// has the command to the ESC of each rotor, from 0 to 1, and `surfaces` where each control surface
    /// goes, from −1 to 1; those left out are 0. A run log of such a flight has them.
    ///
    /// # Errors
    ///
    /// Throws a `ConfigError` for another number of motors, too many surfaces or a value out of range, and
    /// a `SimulationError` once a pilot flies.
    pub fn drive(&mut self, motors: &[f64], surfaces: &[f64]) -> Result<(), Failure> {
        let Some(outputs) = actuators(motors, surfaces) else {
            let message = format!(
                "an autopilot drives {ROTORS} motors and at most {MAX_SURFACES} surfaces; found {} and {}",
                motors.len(),
                surfaces.len()
            );
            let kind = FailureKind::Config;
            return Err(Failure { kind, message });
        };
        Ok(self.session.drive(&outputs)?)
    }

    /// How fast a piloted flight was, in m/s, when it came down to height 0 and so ended.
    #[must_use]
    pub fn touchdown_speed(&self) -> Option<f64> {
        self.session
            .touchdown()
            .map(|touchdown| touchdown.speed_m_s)
    }

    /// The flight so far as a run log, which `mjk replay` flies again and checks.
    ///
    /// # Errors
    ///
    /// Throws a `SimulationError` if the log cannot be written as JSON, which its types rule out.
    pub fn run_log(&self) -> Result<String, Failure> {
        let log = record_session(&self.source, &self.flyable, &self.session);
        serde_json::to_string(&log).map_err(|error| Failure {
            kind: FailureKind::Simulation,
            message: error.to_string(),
        })
    }

    /// The address of the snapshot in WebAssembly memory: 64-bit floats, one for each of
    /// `snapshot_fields`, in that order. It holds until `free`.
    #[must_use]
    pub fn snapshot_ptr(&self) -> *const f64 {
        self.snapshot.as_ptr()
    }

    /// The address of the telemetry, one 64-bit float for each of `telemetry_fields`, as
    /// `snapshot_ptr`. A quantity the flight does not have is NaN.
    #[must_use]
    pub fn telemetry_ptr(&self) -> *const f64 {
        self.telemetry.as_ptr()
    }

    /// Works out where the rotors and the main wing carry their thrust and lift now, and returns the
    /// address of the numbers, as `snapshot_ptr`. `loading_shape` says how many there are of what. They
    /// change only at the next call.
    pub fn loading(&mut self) -> *const f64 {
        let now = self.session.loading(&self.carriers);
        now.write(&mut self.loading);
        self.loading.as_ptr()
    }

    /// The master seed it flies with.
    #[must_use]
    pub fn seed(&self) -> u64 {
        self.flyable.seed()
    }

    /// The ticks from the scenario's start to its end.
    #[must_use]
    pub fn length(&self) -> u32 {
        u32::try_from(self.flyable.ticks()).unwrap_or(u32::MAX)
    }

    /// True at the scenario's end, or where a piloted flight came down.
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

/// The scenario in `scenario_toml` and the contents of its `terrain` file, without its airframe.
pub(crate) fn source(scenario_toml: &str, terrain: Option<Vec<u8>>) -> ScenarioSource {
    let file = config::terrain_file(scenario_toml).unwrap_or_default();
    ScenarioSource {
        scenario_file: SCENARIO_NAME.to_owned(),
        scenario_text: scenario_toml.to_owned(),
        airframe_file: String::new(),
        airframe_text: String::new(),
        design_text: None,
        terrain: terrain.map(|bytes| TerrainSource::new(file, bytes)),
    }
}

/// The terrain file a scenario names, relative to the scenario's own file, if it names one.
#[wasm_bindgen]
#[must_use]
pub fn terrain_file(scenario_toml: &str) -> Option<String> {
    config::terrain_file(scenario_toml)
}

/// The airframe file a scenario names, relative to the scenario's own file.
///
/// # Errors
///
/// Throws a `ConfigError` if the scenario is malformed.
#[wasm_bindgen]
pub fn airframe_file(scenario_toml: &str) -> Result<String, Failure> {
    Ok(flyable::airframe_file(SCENARIO_NAME, scenario_toml)?)
}

/// The name of the aircraft in an airframe file.
///
/// # Errors
///
/// Throws a `ConfigError` if the file is malformed.
#[wasm_bindgen]
pub fn airframe_name(airframe_toml: &str) -> Result<String, Failure> {
    Ok(load_airframe("airframe", airframe_toml)?.airframe.name)
}

/// What a row of `loading` holds: the numbers for rotors, for each the rings and the sectors of its
/// disk, and the strips of the main wing.
#[wasm_bindgen]
#[must_use]
pub fn loading_shape() -> Vec<usize> {
    vec![ROTORS, LOADING_RINGS, LOADING_SECTORS, STRIPS]
}

/// The names of the snapshot's fields, in order.
#[wasm_bindgen]
#[must_use]
pub fn snapshot_fields() -> Vec<String> {
    fields().map(|field| field.name.to_owned()).collect()
}

/// The names of the telemetry's fields, in order.
#[wasm_bindgen]
#[must_use]
pub fn telemetry_fields() -> Vec<String> {
    let names = TELEMETRY_FIELDS.iter().map(|field| field.name.to_owned());
    names.collect()
}
