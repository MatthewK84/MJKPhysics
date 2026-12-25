//! `mjk trace`: a scenario's fingerprint and state at every tick
//! ([#33](https://github.com/MatthewK84/MJKPhysics/issues/33)).
//!
//! A run log samples the state every hundredth of a second, which is enough to replay a run. To
//! find the first tick at which two builds of the engine differ, and in what, CI compares traces.

use mjk_sim::config::load_airframe;
use mjk_sim::flyable::{AnySession, Flyable};

use crate::exit::{Exit, Failure};
use crate::files;
use crate::run::{fly_failure, source};

/// Flies the scenario file at `scenario` and writes its trace to `out`: one row for each tick
/// from 0 to the end, each the fingerprint and then the fields of a snapshot
/// ([`mjk_sim::snapshot`]) and of its telemetry ([`mjk_sim::telemetry`]), all 64-bit and
/// little-endian.
///
/// # Errors
///
/// An input failure if the scenario or its airframe is malformed or the airframe is not one
/// it can fly, a simulation failure if it cannot be flown or its state stops being finite, and an
/// I/O failure if a file cannot be read or written.
pub fn run(scenario: &str, out: &str) -> Result<Exit, Failure> {
    let source = source(scenario)?;
    let loaded = Flyable::load(&source.scenario_file, &source.scenario_text)
        .map_err(|error| Failure::engine(&error))?;
    let airframe = load_airframe(&source.airframe_file, &source.airframe_text)
        .map_err(|error| Failure::engine(&error))?
        .airframe;
    let mut session = AnySession::new(&loaded, &airframe).map_err(|error| fly_failure(&error))?;
    let mut trace = Vec::new();
    push_row(&mut trace, &session);
    for _ in 0..loaded.ticks() {
        session.step(1).map_err(|error| fly_failure(&error))?;
        push_row(&mut trace, &session);
    }
    files::write_bytes(out, &trace)?;
    Ok(Exit::Success)
}

/// Appends the fingerprint, state and telemetry of `session` now.
fn push_row(trace: &mut Vec<u8>, session: &AnySession) {
    trace.extend(session.state_hash().to_le_bytes());
    for value in session.snapshot().into_iter().chain(session.telemetry()) {
        trace.extend(value.to_le_bytes());
    }
}
