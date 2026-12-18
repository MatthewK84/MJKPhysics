//! Recorded runs ([#17](https://github.com/MatthewK84/MJKPhysics/issues/17)): what `mjk run`
//! writes and `mjk replay` reads.
//!
//! A [`RunLog`] holds what it takes to fly a run again and check it: the scenario, its seed and
//! rates, each input with the tick it was applied at, the state fingerprint at every
//! checkpoint, and the state log. Front ends write it as JSON. [`replay_run`] flies the scenario
//! again and reports the first tick at which the two runs differ.
//!
//! A run is of the built-in reference scenario of
//! [#14](https://github.com/MatthewK84/MJKPhysics/issues/14), flown with its recorded pilot
//! inputs, or of a scenario file ([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)),
//! whose log carries the text of the scenario and of its airframe so that it can be flown again
//! without either file.

use std::fmt;

use mjk_core::{EngineError, FieldPath};
use mjk_dynamics::{Checkpoint, InputLog, RecordError};
use mjk_math::Vec3;
use serde::{Deserialize, Serialize};

use crate::config::{Airframe, Scenario, load_airframe, load_scenario};
use crate::log::{ChannelLog, ColumnLog, Sample};
use crate::scenario::{FlyError, Verdict, fly};
use crate::validation::determinism::{
    self, CHANNELS, PHYSICS_HZ, PilotCommand, SAMPLE_HZ, ScenarioError, TICKS,
};

/// The format version this build writes, and the only one it reads. Version 2 added the
/// scenario source; version 1 logs, all of the reference scenario, are not read.
pub const FORMAT_VERSION: u32 = 2;

/// The name of the built-in reference scenario.
pub const REFERENCE: &str = "reference";

/// A recorded run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunLog {
    /// Format version of the log.
    pub format_version: u32,
    /// The scenario flown.
    pub scenario: String,
    /// The master seed of every random stream.
    pub seed: u64,
    /// Physics steps per second.
    pub physics_hz: u32,
    /// Physics steps in the run.
    pub ticks: u64,
    /// Rows of the state log per second.
    pub sample_hz: u32,
    /// The scenario and airframe flown, for a run of a scenario file; absent for the reference
    /// scenario.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<ScenarioSource>,
    /// The inputs applied, in order; none for a scenario file.
    pub inputs: Vec<LoggedCommand>,
    /// The state fingerprint at each checkpoint.
    pub checkpoints: Vec<LoggedCheckpoint>,
    /// The state fingerprint at the end of the run, 16 hexadecimal digits.
    pub final_hash: String,
    /// The state log, one entry per channel.
    pub channels: Vec<ChannelLog>,
}

/// The files a scenario run was flown from: the names they were read under, for messages, and
/// their text.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScenarioSource {
    /// The scenario file's name.
    pub scenario_file: String,
    /// The scenario file's text.
    pub scenario_text: String,
    /// The airframe file's name.
    pub airframe_file: String,
    /// The airframe file's text.
    pub airframe_text: String,
}

/// A pilot command and the tick it was applied at.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoggedCommand {
    /// The tick it was applied at.
    pub tick: u64,
    /// Commanded body rates, rad/s.
    pub rate_rad_s: [f64; 3],
    /// Commanded thrust along body −z, N.
    pub thrust_n: f64,
}

/// A state fingerprint at one tick.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoggedCheckpoint {
    /// The tick.
    pub tick: u64,
    /// The fingerprint, 16 hexadecimal digits.
    pub hash: String,
}

/// Flies the reference scenario seeded with `seed` and records it.
///
/// # Errors
///
/// A [`ScenarioError`], which the reference configuration never produces.
pub fn record_reference(seed: u64) -> Result<RunLog, ScenarioError> {
    let (run, inputs, log) = determinism::record_logged(seed)?;
    let commands = inputs
        .events()
        .iter()
        .map(|event| LoggedCommand {
            tick: event.tick,
            rate_rad_s: event.input.rate_rad_s.to_array(),
            thrust_n: event.input.thrust_n,
        })
        .collect();
    Ok(RunLog {
        format_version: FORMAT_VERSION,
        scenario: REFERENCE.to_owned(),
        seed,
        physics_hz: PHYSICS_HZ,
        ticks: TICKS,
        sample_hz: SAMPLE_HZ,
        source: None,
        inputs: commands,
        checkpoints: logged(&run.checkpoints),
        final_hash: hex(run.final_hash),
        channels: log.channel_logs(),
    })
}

fn logged(checkpoints: &[Checkpoint]) -> Vec<LoggedCheckpoint> {
    checkpoints
        .iter()
        .map(|checkpoint| LoggedCheckpoint {
            tick: checkpoint.tick,
            hash: hex(checkpoint.hash),
        })
        .collect()
}

/// A recorded scenario run, and how its assertions came out.
#[derive(Clone, Debug, PartialEq)]
pub struct ScenarioRecord {
    /// The run log.
    pub log: RunLog,
    /// One verdict per assertion, in the scenario's order.
    pub verdicts: Vec<Verdict>,
}

/// Why a scenario could not be recorded.
#[derive(Clone, Debug)]
pub enum RecordScenarioError {
    /// The scenario or the airframe is malformed or implausible.
    Config(EngineError),
    /// The scenario could not be flown.
    Fly(FlyError),
}

impl fmt::Display for RecordScenarioError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Config(error) => write!(f, "{error}"),
            Self::Fly(error) => write!(f, "{error}"),
        }
    }
}

/// Loads the scenario and the airframe in `source` and flies them, seeded with `seed` or else
/// with the scenario's seed, and records the run with `source` in it.
///
/// # Errors
///
/// [`RecordScenarioError::Config`] if either text does not load, naming the file and the field
/// at fault, and [`RecordScenarioError::Fly`] if the scenario cannot be flown.
pub fn record_scenario(
    source: &ScenarioSource,
    seed: Option<u64>,
) -> Result<ScenarioRecord, RecordScenarioError> {
    let (mut scenario, airframe) =
        load_source(source, &source.scenario_file, &source.airframe_file)
            .map_err(RecordScenarioError::Config)?;
    scenario.seed = seed.unwrap_or(scenario.seed);
    let flown = fly(&scenario, &airframe).map_err(RecordScenarioError::Fly)?;
    let log = RunLog {
        format_version: FORMAT_VERSION,
        scenario: scenario.name,
        seed: scenario.seed,
        physics_hz: PHYSICS_HZ,
        ticks: scenario.ticks,
        sample_hz: SAMPLE_HZ,
        source: Some(source.clone()),
        inputs: Vec::new(),
        checkpoints: logged(&flown.checkpoints),
        final_hash: hex(flown.final_hash),
        channels: flown.log.channel_logs(),
    };
    Ok(ScenarioRecord {
        log,
        verdicts: flown.verdicts,
    })
}

/// The scenario and the airframe in `source`, named in errors as given.
fn load_source(
    source: &ScenarioSource,
    scenario_name: &str,
    airframe_name: &str,
) -> Result<(Scenario, Airframe), EngineError> {
    let scenario = load_scenario(scenario_name, &source.scenario_text)?;
    let airframe = load_airframe(airframe_name, &source.airframe_text)?.airframe;
    Ok((scenario, airframe))
}

/// A fingerprint as 16 hexadecimal digits.
#[must_use]
pub fn hex(hash: u64) -> String {
    format!("{hash:016x}")
}

/// Where a replay first differed from its record.
#[derive(Clone, Debug, PartialEq)]
pub enum Divergence {
    /// A sample of the state log differs.
    Sample {
        /// The tick of the sample.
        tick: u64,
        /// The channel.
        channel: String,
        /// The recorded value.
        recorded: f64,
        /// The replayed value.
        replayed: f64,
    },
    /// A checkpoint's fingerprint differs.
    Checkpoint {
        /// The tick of the checkpoint.
        tick: u64,
        /// The recorded fingerprint.
        recorded: u64,
        /// The replayed fingerprint.
        replayed: u64,
    },
    /// The fingerprint at the end of the run differs.
    Final {
        /// The last tick.
        tick: u64,
        /// The recorded fingerprint.
        recorded: u64,
        /// The replayed fingerprint.
        replayed: u64,
    },
}

impl Divergence {
    /// The tick at which the runs differ.
    #[must_use]
    pub const fn tick(&self) -> u64 {
        match self {
            Self::Sample { tick, .. }
            | Self::Checkpoint { tick, .. }
            | Self::Final { tick, .. } => *tick,
        }
    }
}

impl fmt::Display for Divergence {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Sample {
                tick,
                channel,
                recorded,
                replayed,
            } => write!(
                f,
                "tick {tick}: {channel} was {recorded:?} and is {replayed:?} on replay"
            ),
            Self::Checkpoint {
                tick,
                recorded,
                replayed,
            } => write!(
                f,
                "tick {tick}: the checkpoint fingerprint was {} and is {} on replay",
                hex(*recorded),
                hex(*replayed)
            ),
            Self::Final {
                tick,
                recorded,
                replayed,
            } => write!(
                f,
                "tick {tick}: the final fingerprint was {} and is {} on replay",
                hex(*recorded),
                hex(*replayed)
            ),
        }
    }
}

/// What a replay found.
#[derive(Clone, Debug, PartialEq)]
pub struct ReplayReport {
    /// Physics steps flown.
    pub ticks: u64,
    /// Checkpoints compared.
    pub checkpoints: usize,
    /// Samples compared: rows times channels.
    pub samples: usize,
    /// The first difference, or `None` if the replay reproduced the record to the bit.
    pub divergence: Option<Divergence>,
}

/// Why a log could not be replayed.
#[derive(Clone, Debug)]
pub enum ReplayError {
    /// The log is malformed or describes a run this build cannot fly.
    Log(EngineError),
    /// The reference scenario could not run, which its configuration never causes.
    Scenario(ScenarioError),
    /// The scenario in the log could not be flown.
    Fly(FlyError),
}

impl fmt::Display for ReplayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Log(error) => write!(f, "{error}"),
            Self::Scenario(error) => write!(f, "{error}"),
            Self::Fly(error) => write!(f, "{error}"),
        }
    }
}

impl From<EngineError> for ReplayError {
    fn from(error: EngineError) -> Self {
        Self::Log(error)
    }
}

/// Flies the run recorded in `log` again and compares the two: every sample, every checkpoint
/// and the final fingerprint. The reference scenario is flown with its recorded inputs; a
/// scenario file, from the scenario and airframe text the log carries. `document` names the
/// log in errors.
///
/// # Errors
///
/// [`ReplayError::Log`] naming the field at fault if the log is malformed or describes a run
/// this build cannot fly: another format version, scenario, rate or length, other channels,
/// inputs out of order, a fingerprint that is not 16 hexadecimal digits, or a scenario or
/// airframe text that does not load. [`ReplayError::Fly`] if its scenario cannot be flown.
pub fn replay_run(document: &str, log: &RunLog) -> Result<ReplayReport, ReplayError> {
    check_supported(document, log)?;
    let recorded_checkpoints = checkpoints(document, &log.checkpoints)?;
    let recorded_final = parse_hash(
        document,
        FieldPath::root().key("final_hash"),
        &log.final_hash,
    )?;
    let replayed = match &log.source {
        None => replay_reference(document, log)?,
        Some(source) => replay_scenario(document, log, source)?,
    };
    check_lengths(
        document,
        log,
        &recorded_checkpoints,
        &replayed.checkpoints,
        &replayed.log,
    )?;
    let candidates = [
        first_sample_difference(&log.channels, &replayed.log),
        first_checkpoint_difference(&recorded_checkpoints, &replayed.checkpoints),
        (recorded_final != replayed.final_hash).then_some(Divergence::Final {
            tick: log.ticks,
            recorded: recorded_final,
            replayed: replayed.final_hash,
        }),
    ];
    Ok(ReplayReport {
        ticks: log.ticks,
        checkpoints: recorded_checkpoints.len(),
        samples: replayed.log.rows() * CHANNELS.len(),
        divergence: candidates
            .into_iter()
            .flatten()
            .min_by_key(Divergence::tick),
    })
}

/// A run flown again.
struct Replayed {
    checkpoints: Vec<Checkpoint>,
    final_hash: u64,
    log: ColumnLog,
}

/// The reference scenario flown again with the log's inputs.
fn replay_reference(document: &str, log: &RunLog) -> Result<Replayed, ReplayError> {
    if log.scenario != REFERENCE {
        let reason = format!(
            "this build replays only {REFERENCE}; found {}",
            log.scenario
        );
        return Err(refuse(document, "scenario", reason).into());
    }
    if log.ticks != TICKS {
        let reason = format!("this build replays only {TICKS}; found {}", log.ticks);
        return Err(refuse(document, "ticks", reason).into());
    }
    let inputs = input_log(document, &log.inputs)?;
    let (run, replayed) =
        determinism::replay_logged(log.seed, &inputs).map_err(ReplayError::Scenario)?;
    Ok(Replayed {
        checkpoints: run.checkpoints,
        final_hash: run.final_hash,
        log: replayed,
    })
}

/// The scenario in the log flown again, seeded with the log's seed.
fn replay_scenario(
    document: &str,
    log: &RunLog,
    source: &ScenarioSource,
) -> Result<Replayed, ReplayError> {
    let scenario_name = format!("{} in {document}", source.scenario_file);
    let airframe_name = format!("{} in {document}", source.airframe_file);
    let (mut scenario, airframe) = load_source(source, &scenario_name, &airframe_name)?;
    if log.scenario != scenario.name {
        let reason = format!(
            "the scenario in the log is named \"{}\"; found \"{}\"",
            scenario.name, log.scenario
        );
        return Err(refuse(document, "scenario", reason).into());
    }
    if log.ticks != scenario.ticks {
        let reason = format!(
            "the scenario in the log takes {} ticks; found {}",
            scenario.ticks, log.ticks
        );
        return Err(refuse(document, "ticks", reason).into());
    }
    if !log.inputs.is_empty() {
        let reason = format!(
            "a scenario file's run has no recorded inputs; found {}",
            log.inputs.len()
        );
        return Err(refuse(document, "inputs", reason).into());
    }
    scenario.seed = log.seed;
    let flown = fly(&scenario, &airframe).map_err(ReplayError::Fly)?;
    Ok(Replayed {
        checkpoints: flown.checkpoints,
        final_hash: flown.final_hash,
        log: flown.log,
    })
}

/// A refusal of the log's `field`, saying why.
fn refuse(document: &str, field: &str, reason: String) -> EngineError {
    EngineError::config(document, FieldPath::root().key(field), reason)
}

/// The format and rates must be this build's, and the channels the run's.
fn check_supported(document: &str, log: &RunLog) -> Result<(), EngineError> {
    let version = log.format_version;
    if version != FORMAT_VERSION {
        let reason = if version == 1 {
            "format version 1 is no longer replayed; record the run again with `mjk run`".to_owned()
        } else {
            format!("this build replays only {FORMAT_VERSION}; found {version}")
        };
        return Err(refuse(document, "format_version", reason));
    }
    let rates = [
        ("physics_hz", log.physics_hz, PHYSICS_HZ),
        ("sample_hz", log.sample_hz, SAMPLE_HZ),
    ];
    for (field, found, wanted) in rates {
        if found != wanted {
            let reason = format!("this build replays only {wanted}; found {found}");
            return Err(refuse(document, field, reason));
        }
    }
    check_channels(document, &log.channels)
}

fn check_channels(document: &str, channels: &[ChannelLog]) -> Result<(), EngineError> {
    let path = FieldPath::root().key("channels");
    if channels.len() != CHANNELS.len() {
        let reason = format!(
            "a run logs {} channels; found {}",
            CHANNELS.len(),
            channels.len()
        );
        return Err(EngineError::config(document, path, reason));
    }
    let mismatch = channels
        .iter()
        .zip(CHANNELS)
        .position(|(found, wanted)| found.name != wanted.name || found.unit != wanted.unit);
    mismatch.map_or(Ok(()), |index| {
        let wanted = CHANNELS.get(index).map_or("", |channel| channel.name);
        let reason = format!("expected channel `{wanted}` with its unit here");
        Err(EngineError::config(document, path.index(index), reason))
    })
}

fn checkpoints(
    document: &str,
    logged: &[LoggedCheckpoint],
) -> Result<Vec<Checkpoint>, EngineError> {
    logged
        .iter()
        .enumerate()
        .map(|(index, checkpoint)| {
            let path = FieldPath::root()
                .key("checkpoints")
                .index(index)
                .key("hash");
            let hash = parse_hash(document, path, &checkpoint.hash)?;
            Ok(Checkpoint {
                tick: checkpoint.tick,
                hash,
            })
        })
        .collect()
}

fn parse_hash(document: &str, path: FieldPath, text: &str) -> Result<u64, EngineError> {
    let digits = text.len() == 16 && text.bytes().all(|byte| byte.is_ascii_hexdigit());
    let parsed = u64::from_str_radix(text, 16).ok().filter(|_| digits);
    parsed.ok_or_else(|| {
        let reason = format!("a fingerprint is 16 hexadecimal digits; found \"{text}\"");
        EngineError::config(document, path, reason)
    })
}

fn input_log(
    document: &str,
    commands: &[LoggedCommand],
) -> Result<InputLog<PilotCommand>, EngineError> {
    let mut inputs = InputLog::with_capacity(commands.len());
    for (index, command) in commands.iter().enumerate() {
        let input = PilotCommand {
            rate_rad_s: Vec3::from_array(command.rate_rad_s),
            thrust_n: command.thrust_n,
        };
        inputs
            .record(command.tick, input)
            .map_err(|error| input_error(document, index, error))?;
    }
    Ok(inputs)
}

fn input_error(document: &str, index: usize, error: RecordError) -> EngineError {
    let path = FieldPath::root().key("inputs").index(index).key("tick");
    EngineError::config(document, path, error.to_string())
}

/// The record must have as many checkpoints and samples as the replay: a shorter record is a
/// truncated file, not a divergence.
fn check_lengths(
    document: &str,
    log: &RunLog,
    recorded: &[Checkpoint],
    replayed: &[Checkpoint],
    replayed_log: &ColumnLog,
) -> Result<(), EngineError> {
    if recorded.len() != replayed.len() {
        let reason = format!(
            "the run takes {} checkpoints; found {}",
            replayed.len(),
            recorded.len()
        );
        return Err(EngineError::config(
            document,
            FieldPath::root().key("checkpoints"),
            reason,
        ));
    }
    let short = log
        .channels
        .iter()
        .position(|channel| channel.values.len() != replayed_log.rows());
    short.map_or(Ok(()), |index| {
        let reason = format!("the run logs {} samples per channel", replayed_log.rows());
        let path = FieldPath::root().key("channels").index(index).key("values");
        Err(EngineError::config(document, path, reason))
    })
}

/// The earliest differing sample, by row and then by channel.
fn first_sample_difference(recorded: &[ChannelLog], replayed: &ColumnLog) -> Option<Divergence> {
    let ticks_per_row = u64::from(PHYSICS_HZ / SAMPLE_HZ);
    let differences = recorded.iter().enumerate().filter_map(|(index, channel)| {
        let column = replayed.column(index)?;
        let row = channel
            .values
            .iter()
            .zip(column)
            .position(|(logged, flown)| *logged != Sample(*flown))?;
        Some((row, index))
    });
    let (row, index) = differences.min()?;
    let channel = recorded.get(index)?;
    Some(Divergence::Sample {
        tick: u64::try_from(row).unwrap_or(u64::MAX) * ticks_per_row,
        channel: channel.name.clone(),
        recorded: channel.values.get(row)?.0,
        replayed: *replayed.column(index)?.get(row)?,
    })
}

fn first_checkpoint_difference(
    recorded: &[Checkpoint],
    replayed: &[Checkpoint],
) -> Option<Divergence> {
    recorded
        .iter()
        .zip(replayed)
        .find(|(recorded, replayed)| recorded != replayed)
        .map(|(recorded, replayed)| Divergence::Checkpoint {
            tick: recorded.tick.min(replayed.tick),
            recorded: recorded.hash,
            replayed: replayed.hash,
        })
}
