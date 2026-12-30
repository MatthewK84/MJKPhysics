//! `mjk run`: flies a scenario, writes its log, and reports its assertions.
//!
//! The scenario is the built-in reference scenario of
//! [#14](https://github.com/MatthewK84/MJKPhysics/issues/14), or a scenario file
//! ([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)), which names its airframe
//! relative to itself, or a route file for a fixed-wing aircraft
//! ([#49](https://github.com/MatthewK84/MJKPhysics/issues/49)).

use std::path::Path;

use mjk_sim::batch::BatchPlan;
use mjk_sim::config::{Elevations, terrain_file};
use mjk_sim::flyable::Flyable;
use mjk_sim::log::write_csv;
use mjk_sim::run_log::{
    REFERENCE, RecordScenarioError, RunLog, ScenarioRecord, ScenarioSource, TerrainSource,
    record_loading, record_reference, record_scenario,
};
use mjk_sim::scenario::{FlyError, Verdict};
use mjk_sim::validation::determinism::MASTER_SEED;

use crate::args::RunOptions;
use crate::exit::{Exit, Failure};
use crate::files::{self, STDIO};

/// Flies the scenario, writes the requested logs, and reports the run and each assertion on
/// standard output, or on standard error when a log goes to standard output.
///
/// # Errors
///
/// An input failure if the scenario or its airframe is malformed or the airframe is not a
/// quadrotor, a simulation failure if it cannot be flown, and an I/O failure if a file cannot
/// be read or a log cannot be written.
pub fn run(options: &RunOptions) -> Result<Exit, Failure> {
    let record = if options.scenario == REFERENCE {
        let seed = options.seed.unwrap_or(MASTER_SEED);
        let log = record_reference(seed).map_err(Failure::simulation)?;
        ScenarioRecord {
            log,
            events: Vec::new(),
            crashes: Vec::new(),
            verdicts: Vec::new(),
        }
    } else {
        let (source, seed) = files_of(options)?;
        record_scenario(&source, seed).map_err(|error| recording(&error))?
    };
    if let Some(path) = &options.loading {
        files::write(path, &loading(options)?)?;
    }
    conclude(&record, options.log.as_deref(), options.csv.as_deref())
}

/// Writes the run log of `record` to `log` and its state log to `csv`, if they are wanted, and reports the
/// run and each assertion on standard output, or on standard error when a log goes there.
///
/// # Errors
///
/// An I/O failure if a log cannot be written.
pub fn conclude(
    record: &ScenarioRecord,
    log: Option<&str>,
    csv: Option<&str>,
) -> Result<Exit, Failure> {
    if let Some(path) = log {
        files::write(path, &json(&record.log)?)?;
    }
    if let Some(path) = csv {
        files::write(path, &state_table(&record.log)?)?;
    }
    let report = report(record);
    let stdout_taken = [log, csv].contains(&Some(STDIO));
    if stdout_taken {
        eprint!("{report}");
    } else {
        print!("{report}");
    }
    if record.verdicts.iter().all(Verdict::passed) {
        Ok(Exit::Success)
    } else {
        Ok(Exit::Failed)
    }
}

/// The scenario file and the airframe it names, and the seed to fly them with: as they are, or with the
/// numbers of a run of the scenario's batch.
fn files_of(options: &RunOptions) -> Result<(ScenarioSource, Option<u64>), Failure> {
    let source = source(&options.scenario)?;
    let Some(sample) = options.sample else {
        return Ok((source, options.seed));
    };
    let plan = BatchPlan::new(source, sample, options.seed);
    let drawn = plan.map_err(|error| Failure::engine(&error))?.draw(sample);
    Ok((drawn.source, Some(drawn.seed)))
}

/// A run that could not be recorded.
fn recording(error: &RecordScenarioError) -> Failure {
    match error {
        RecordScenarioError::Config(error) => Failure::engine(error),
        RecordScenarioError::Fly(error) => fly_failure(error),
    }
}

/// Where the rotors and the wing carried their thrust and lift, as CSV.
fn loading(options: &RunOptions) -> Result<String, Failure> {
    let (source, seed) = files_of(options)?;
    let log = record_loading(&source, seed).map_err(|error| recording(&error))?;
    let mut text = String::new();
    write_csv(log.channels(), &mut text).map_err(Failure::simulation)?;
    Ok(text)
}

/// The contents of the scenario file at `path` and of the airframe and terrain it names, with their
/// names.
///
/// # Errors
///
/// An input failure if the scenario is malformed, and an I/O failure if a file cannot be read.
pub fn source(path: &str) -> Result<ScenarioSource, Failure> {
    let document = files::input_name(path);
    let scenario_text = files::read(path)?;
    let terrain = terrain_file(&scenario_text)
        .map(|file| terrain(beside(path, &file)))
        .transpose()?;
    let read = terrain
        .as_ref()
        .map(|own| Elevations::read(&own.file, &own.bytes))
        .transpose()
        .map_err(|error| Failure::engine(&error))?;
    let flyable = Flyable::load_over(document, &scenario_text, read.as_ref())
        .map_err(|error| Failure::engine(&error))?;
    let airframe_file = beside(path, flyable.airframe());
    let airframe_text = files::read(&airframe_file)?;
    Ok(ScenarioSource {
        scenario_file: document.to_owned(),
        scenario_text,
        airframe_file,
        airframe_text,
        design_text: None,
        terrain,
    })
}

/// The terrain file `file` and what is in it.
///
/// # Errors
///
/// An I/O failure if it cannot be read.
pub fn terrain(file: String) -> Result<TerrainSource, Failure> {
    let bytes = files::read_bytes(&file)?;
    Ok(TerrainSource::new(file, bytes))
}

/// A scenario that could not be flown: bad input if its airframe is not a quadrotor, or for a
/// route not a fixed-wing aircraft.
#[must_use]
pub fn fly_failure(error: &FlyError) -> Failure {
    match error {
        FlyError::Rotors { .. }
        | FlyError::Aircraft(_)
        | FlyError::Ground(_)
        | FlyError::Fault(_) => Failure::new(Exit::Input, error.to_string()),
        FlyError::State(error) => Failure::engine(error),
        _ => Failure::simulation(error),
    }
}

/// The path of `file`, named relative to the scenario file at `scenario`: relative to the
/// working directory when the scenario is read from standard input, whose path has no parent.
fn beside(scenario: &str, file: &str) -> String {
    let directory = Path::new(scenario)
        .parent()
        .unwrap_or_else(|| Path::new(""));
    directory.join(file).display().to_string()
}

/// The run log as one line of JSON.
///
/// # Errors
///
/// A simulation failure if the log cannot be serialized, which its types rule out.
pub fn json(log: &RunLog) -> Result<String, Failure> {
    let mut text = serde_json::to_string(log).map_err(Failure::simulation)?;
    text.push('\n');
    Ok(text)
}

fn state_table(log: &RunLog) -> Result<String, Failure> {
    let mut text = String::new();
    write_csv(&log.channels, &mut text).map_err(Failure::simulation)?;
    Ok(text)
}

/// The run's summary, one line per event, one line per crash, then one line per assertion and a count, if it has any.
fn report(record: &ScenarioRecord) -> String {
    let log = &record.log;
    let summary = format!(
        "{} run, seed {}: {} ticks at {} Hz, {} inputs, {} checkpoints, final fingerprint {}\n",
        log.scenario,
        log.seed,
        log.ticks,
        log.physics_hz,
        log.inputs.len(),
        log.checkpoints.len(),
        log.final_hash
    );
    let crashes = record
        .crashes
        .iter()
        .map(|crash| format!("crash: {crash}\n"));
    let events = record
        .events
        .iter()
        .map(|event| format!("event: {:.3} s: {}\n", event.time_s, event.action));
    let summary = summary + &events.collect::<String>() + &crashes.collect::<String>();
    if record.verdicts.is_empty() {
        return summary;
    }
    let lines: Vec<String> = record
        .verdicts
        .iter()
        .map(|verdict| {
            let mark = if verdict.passed() { "pass" } else { "FAIL" };
            format!("{mark}: {verdict}\n")
        })
        .collect();
    let passed = record
        .verdicts
        .iter()
        .filter(|verdict| verdict.passed())
        .count();
    format!(
        "{summary}{}{passed} of {} assertions passed\n",
        lines.concat(),
        record.verdicts.len()
    )
}
