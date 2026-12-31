//! `mjk sitl`: a scenario flown by an autopilot that runs as a program of its own
//! ([#74](https://github.com/MatthewK84/MJKPhysics/issues/74),
//! [#75](https://github.com/MatthewK84/MJKPhysics/issues/75)), software in the loop.
//!
//! The autopilot takes the place of the controller in the airframe file: the engine says how the aircraft
//! moves, the autopilot answers with its outputs, and the engine flies one step with them. Neither goes on
//! without the other, so the flight does not depend on how fast either program runs. The run log has the
//! outputs, so `mjk replay` flies the run again without the autopilot.

mod ardupilot;
mod ground;
mod mavlink;
mod px4;

use mjk_core::{EngineError, FieldPath};
use mjk_sensors::gnss::Home;
use mjk_sim::autopilot::Actuators;
use mjk_sim::config::Sensors;
use mjk_sim::flyable::AnySession;
use mjk_sim::run_log::{Loaded, ScenarioRecord, record_session};

use crate::args::{AutopilotKind, SitlOptions};
use crate::exit::{Exit, Failure};
use crate::files;
use crate::run::{conclude, fly_failure, source};

use ardupilot::ArduPilot;
use px4::Px4;

/// An autopilot that runs as a program of its own.
trait Autopilot {
    /// How to start it for a flight from `home`.
    fn invitation(&self, home: &Home) -> String;

    /// Its next outputs.
    ///
    /// # Errors
    ///
    /// An I/O failure if it is not heard in time.
    fn outputs(&mut self) -> Result<Actuators, Failure>;

    /// Tells it how the aircraft of `session` moves.
    ///
    /// # Errors
    ///
    /// An I/O failure if it has gone.
    fn tell(&mut self, session: &AnySession) -> Result<(), Failure>;
}

/// Waits for the autopilot, flies the scenario with it, writes the run log and reports the run, on
/// standard error if the log goes to standard output. A flight that the autopilot leaves is recorded up
/// to there.
///
/// # Errors
///
/// An input failure if the scenario or its airframe is malformed, cannot be flown by an autopilot or has
/// no sensors, a simulation failure if the state stops being finite, and an I/O failure if a file cannot
/// be read or written or the autopilot is not heard.
pub fn run(options: &SitlOptions) -> Result<Exit, Failure> {
    let source = source(&options.scenario)?;
    let mut loaded = source.load().map_err(|error| Failure::engine(&error))?;
    loaded.flyable = loaded.flyable.seeded(options.seed);
    let (home, sensors) = aboard(files::input_name(&options.scenario), &loaded)?;
    let mut session =
        AnySession::new(&loaded.flyable, loaded.craft()).map_err(|error| fly_failure(&error))?;
    let flight = match &options.autopilot {
        AutopilotKind::ArduPilot => {
            let autopilot = ArduPilot::listen(options.port, &session)?;
            fly(&mut session, autopilot, &home)
        }
        AutopilotKind::Px4(own) => {
            let aircraft = (&session, &sensors);
            let autopilot = Px4::listen(options.port, own, aircraft)?;
            fly(&mut session, autopilot, &home)
        }
    };
    let flown = session.flown();
    let events = source.events(flown.ticks);
    let record = ScenarioRecord {
        log: record_session(&source, &loaded.flyable, &session),
        events: events.map_err(|error| Failure::engine(&error))?,
        crashes: flown.crashes,
        verdicts: flown.verdicts,
    };
    let exit = conclude(&record, options.log.as_deref(), None)?;
    flight.map(|()| exit)
}

/// Where the scenario called `document` is on the earth, and its aircraft's sensors. They have to run,
/// since the autopilot reads them.
fn aboard(document: &str, loaded: &Loaded) -> Result<(Home, Sensors), Failure> {
    let sensors = loaded.craft().airframe.sensors;
    loaded.flyable.home().zip(sensors).ok_or_else(|| {
        let path = FieldPath::root().key("sensors");
        let reason = "an autopilot reads the aircraft's sensors, so must be true";
        Failure::engine(&EngineError::config(document, path, reason))
    })
}

/// Flies `session` to its end, each step with the outputs of the autopilot that has seen the one before.
fn fly(
    session: &mut AnySession,
    mut autopilot: impl Autopilot,
    home: &Home,
) -> Result<(), Failure> {
    eprintln!("{}", autopilot.invitation(home));
    // bound: every pass flies a step, and a session has an end.
    while !session.finished() {
        let outputs = autopilot.outputs()?;
        session
            .drive(&outputs)
            .and_then(|()| session.step(1))
            .map_err(|error| fly_failure(&error))?;
        autopilot.tell(session)?;
    }
    Ok(())
}
