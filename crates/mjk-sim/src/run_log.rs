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
//! without either file. A terrain file is too large for that: the log has its name and fingerprint,
//! and whoever replays it reads the file again. A pilot may have taken the scenario over
//! ([#39](https://github.com/MatthewK84/MJKPhysics/issues/39)); the log then has the pilot's
//! commands, and may end before the scenario does. So may one flown by an autopilot outside the engine
//! ([#74](https://github.com/MatthewK84/MJKPhysics/issues/74)): the log has the autopilot's outputs, which
//! fly the run again without it.

use std::cmp::Ordering;
use std::fmt;

use mjk_aero::actuator::MAX_SURFACES;
use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_core::{EngineError, FieldPath};
use mjk_dynamics::{Checkpoint, InputLog, Replay};
use mjk_math::Vec3;
use serde::{Deserialize, Serialize};

use crate::autopilot::{Actuators, Input};
use crate::config::{Airframe, Elevations, Event, fingerprint, load_airframe};
use crate::flight::Craft;
use crate::flight::crash::Crash;
use crate::flyable::{AnySession, Flyable};
use crate::loading::{Carriers, LoadingLog};
use crate::log::{ChannelLog, ColumnLog, Sample};
use crate::scenario::{Flown, FlyError, ROTORS, Verdict};
use crate::validation::determinism::{self, CHANNELS, PHYSICS_HZ, SAMPLE_HZ, ScenarioError, TICKS};

/// The format version this build writes, and the only one it reads. Version 2 added the
/// scenario source, and version 3 a pilot's commands; older logs are not read.
pub const FORMAT_VERSION: u32 = 3;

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
    /// The commands applied, in order; none for a scenario nobody took over.
    pub inputs: Vec<LoggedInput>,
    /// The state fingerprint at each checkpoint.
    pub checkpoints: Vec<LoggedCheckpoint>,
    /// The state fingerprint at the end of the run, 16 hexadecimal digits.
    pub final_hash: String,
    /// The state log, one entry per channel.
    pub channels: Vec<ChannelLog>,
    /// How the ground's impulses were found, one entry per channel, in each step it took part in;
    /// none without a ground. A replay does not compare it.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub contacts: Vec<ChannelLog>,
    /// The load under the vehicle, one entry per channel, as often as the state; none without one. A
    /// replay does not compare it.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub load: Vec<ChannelLog>,
    /// What the aircraft ran into and lost, in order; none if nothing stands in its way. A replay does
    /// not compare it.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub crashes: Vec<LoggedCrash>,
}

/// A crash in a run log.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoggedCrash {
    /// When it began, s.
    pub time_s: f64,
    /// `impact`, `strike` or `loss`.
    pub kind: String,
    /// The part of the aircraft.
    pub part: String,
    /// What it hit; absent for a loss.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub against: Option<String>,
    /// The impulse on the aircraft, or that broke the part off, N·s.
    pub impulse_n_s: f64,
    /// The energy the aircraft lost, or that broke the part off, J.
    pub energy_j: f64,
}

impl From<&Crash> for LoggedCrash {
    fn from(crash: &Crash) -> Self {
        Self {
            time_s: crash.time_s,
            kind: crash.kind.name().to_owned(),
            part: crash.part.clone(),
            against: crash.against.clone(),
            impulse_n_s: crash.impulse_n_s,
            energy_j: crash.energy_j,
        }
    }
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
    /// The text of the airframe file that the controllers were designed for, in a run of a batch that
    /// varied it; absent if they know what they fly.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub design_text: Option<String>,
    /// The terrain file; absent if the scenario names none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub terrain: Option<TerrainSource>,
}

impl ScenarioSource {
    /// What the scenario did to the vehicle in the first `ticks` of a run, in order. A route does nothing
    /// to it.
    ///
    /// # Errors
    ///
    /// As [`ScenarioSource::flyable`].
    pub fn events(&self, ticks: u64) -> Result<Vec<Event>, EngineError> {
        let Flyable::Scenario(scenario) = self.flyable(&self.scenario_file)? else {
            return Ok(Vec::new());
        };
        let events = scenario.events.into_iter();
        Ok(events.filter(|event| event.tick <= ticks).collect())
    }

    /// The scenario, or route, and the airframe.
    ///
    /// # Errors
    ///
    /// As [`ScenarioSource::flyable`] and [`load_airframe`].
    pub fn load(&self) -> Result<Loaded, EngineError> {
        self.load_as(&self.scenario_file, &self.airframe_file)
    }

    /// As [`ScenarioSource::load`], with the files named in errors as given.
    fn load_as(&self, scenario_name: &str, airframe_name: &str) -> Result<Loaded, EngineError> {
        let airframe = |text: &String| load_airframe(airframe_name, text).map(|own| own.airframe);
        Ok(Loaded {
            flyable: self.flyable(scenario_name)?,
            airframe: airframe(&self.airframe_text)?,
            design: self.design_text.as_ref().map(airframe).transpose()?,
        })
    }

    /// The scenario, or route, over its terrain, called `name` in errors.
    ///
    /// # Errors
    ///
    /// As [`Elevations::read`] and [`Flyable::load_over`].
    pub fn flyable(&self, name: &str) -> Result<Flyable, EngineError> {
        let terrain = self.terrain.as_ref();
        let read = terrain
            .map(|own| Elevations::read(&own.file, &own.bytes))
            .transpose()?;
        Flyable::load_over(name, &self.scenario_text, read.as_ref())
    }
}

/// The terrain file a run was flown over.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TerrainSource {
    /// The file's name.
    pub file: String,
    /// The file's fingerprint, 16 hexadecimal digits.
    pub hash: String,
    /// The file's contents, which a log does not keep: whoever replays one reads them again.
    #[serde(skip)]
    pub bytes: Vec<u8>,
}

impl TerrainSource {
    /// The terrain file called `file` with `bytes` in it.
    #[must_use]
    pub fn new(file: String, bytes: Vec<u8>) -> Self {
        Self {
            file,
            hash: hex(fingerprint(&bytes)),
            bytes,
        }
    }
}

/// A command and the tick it was applied at.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoggedInput {
    /// The tick it was applied at.
    pub tick: u64,
    /// The command.
    pub command: LoggedCommand,
}

/// A command, by its mode.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", deny_unknown_fields)]
pub enum LoggedCommand {
    /// Body rates and thrust, which only the reference scenario takes.
    Reference {
        /// Commanded body rates, rad/s.
        rate_rad_s: [f64; 3],
        /// Commanded thrust along body −z, N.
        thrust_n: f64,
    },
    /// A pilot in acro.
    Acro {
        /// Commanded body rates, rad/s.
        rates_rad_s: [f64; 3],
        /// The throttle stick, from −1 to 1.
        throttle: f64,
    },
    /// A pilot in angle mode.
    Angle(LoggedSticks),
    /// A pilot in altitude hold.
    Altitude(LoggedSticks),
    /// A pilot in position hold.
    Position(LoggedSticks),
    /// The outputs of an autopilot outside the engine.
    Autopilot {
        /// The command to the ESC of each rotor, from 0 to 1.
        motors: [f64; ROTORS],
        /// Where each control surface is to go, from -1 to 1; left out if all are 0.
        #[serde(default, skip_serializing_if = "are_centered")]
        surfaces: [f64; MAX_SURFACES],
    },
}

/// True if no surface is asked to move, as on an aircraft without any.
fn are_centered(surfaces: &[f64; MAX_SURFACES]) -> bool {
    surfaces.iter().all(|own| own.to_bits() == 0)
}

/// The sticks, each from −1 to 1.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoggedSticks {
    /// Right is positive.
    pub roll: f64,
    /// Back is positive.
    pub pitch: f64,
    /// Right is positive.
    pub yaw: f64,
    /// Up is positive.
    pub throttle: f64,
}

impl From<Sticks> for LoggedSticks {
    fn from(sticks: Sticks) -> Self {
        Self {
            roll: sticks.roll,
            pitch: sticks.pitch,
            yaw: sticks.yaw,
            throttle: sticks.throttle,
        }
    }
}

impl From<LoggedSticks> for Sticks {
    fn from(sticks: LoggedSticks) -> Self {
        Self {
            roll: sticks.roll,
            pitch: sticks.pitch,
            yaw: sticks.yaw,
            throttle: sticks.throttle,
        }
    }
}

impl From<Input> for LoggedCommand {
    fn from(input: Input) -> Self {
        match input {
            Input::Pilot(command) => command.into(),
            Input::Autopilot(Actuators { motors, surfaces }) => {
                Self::Autopilot { motors, surfaces }
            }
        }
    }
}

impl From<PilotCommand> for LoggedCommand {
    fn from(command: PilotCommand) -> Self {
        match command {
            PilotCommand::Acro {
                rates_rad_s,
                throttle,
            } => Self::Acro {
                rates_rad_s: rates_rad_s.to_array(),
                throttle,
            },
            PilotCommand::Angle(sticks) => Self::Angle(sticks.into()),
            PilotCommand::Altitude(sticks) => Self::Altitude(sticks.into()),
            PilotCommand::Position(sticks) => Self::Position(sticks.into()),
        }
    }
}

impl LoggedCommand {
    /// What it gives a scenario, or `None` for a command of the reference scenario.
    fn given(self) -> Option<Input> {
        let command = match self {
            Self::Reference { .. } => return None,
            Self::Autopilot { motors, surfaces } => {
                return Some(Input::Autopilot(Actuators { motors, surfaces }));
            }
            Self::Acro {
                rates_rad_s,
                throttle,
            } => PilotCommand::Acro {
                rates_rad_s: Vec3::from_array(rates_rad_s),
                throttle,
            },
            Self::Angle(sticks) => PilotCommand::Angle(sticks.into()),
            Self::Altitude(sticks) => PilotCommand::Altitude(sticks.into()),
            Self::Position(sticks) => PilotCommand::Position(sticks.into()),
        };
        Some(Input::Pilot(command))
    }

    /// The reference scenario's command, or `None` for another.
    fn reference(self) -> Option<determinism::PilotCommand> {
        match self {
            Self::Reference {
                rate_rad_s,
                thrust_n,
            } => Some(determinism::PilotCommand {
                rate_rad_s: Vec3::from_array(rate_rad_s),
                thrust_n,
            }),
            _ => None,
        }
    }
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
        .map(|event| LoggedInput {
            tick: event.tick,
            command: LoggedCommand::Reference {
                rate_rad_s: event.input.rate_rad_s.to_array(),
                thrust_n: event.input.thrust_n,
            },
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
        contacts: Vec::new(),
        load: Vec::new(),
        crashes: Vec::new(),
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
    /// What the scenario did to the vehicle, in order.
    pub events: Vec<Event>,
    /// What the aircraft ran into and lost, in order.
    pub crashes: Vec<Crash>,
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

/// Loads the scenario, or route, and the airframe in `source` and flies them, seeded with `seed` or else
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
    let loaded = source.load().map_err(RecordScenarioError::Config)?;
    let craft = loaded.craft();
    let flyable = loaded.flyable.clone().seeded(seed);
    let nobody = InputLog::with_capacity(0);
    let flown = flyable
        .fly(craft, &nobody, flyable.ticks())
        .map_err(RecordScenarioError::Fly)?;
    let events = source.events(flown.ticks);
    Ok(ScenarioRecord {
        events: events.map_err(RecordScenarioError::Config)?,
        log: scenario_log(source, &flyable, &flown, Vec::new()),
        crashes: flown.crashes,
        verdicts: flown.verdicts,
    })
}

/// Flies the scenario, or route, in `source` once more and records where its rotors and its wing carry
/// their thrust and lift, at the times of the state log. `seed` is as for [`record_scenario`].
///
/// # Errors
///
/// As [`record_scenario`].
pub fn record_loading(
    source: &ScenarioSource,
    seed: Option<u64>,
) -> Result<LoadingLog, RecordScenarioError> {
    let loaded = source.load().map_err(RecordScenarioError::Config)?;
    let craft = loaded.craft();
    let flyable = loaded.flyable.clone().seeded(seed);
    let carriers = Carriers::of(craft.airframe);
    let mut session = AnySession::new(&flyable, craft).map_err(RecordScenarioError::Fly)?;
    let mut log = LoadingLog::default();
    let ticks_per_row = PHYSICS_HZ / SAMPLE_HZ;
    for _ in 0..=flyable.ticks() / u64::from(ticks_per_row) {
        let [time_s, ..] = session.snapshot();
        log.push(time_s, &session.loading(&carriers));
        session
            .step(ticks_per_row)
            .map_err(RecordScenarioError::Fly)?;
    }
    Ok(log)
}

/// The log of the flight so far of `session`, which flies the `scenario` that `source` loads.
#[must_use]
pub fn record_session(source: &ScenarioSource, flyable: &Flyable, session: &AnySession) -> RunLog {
    let events = session.inputs().events().iter();
    let inputs = events
        .map(|event| LoggedInput {
            tick: event.tick,
            command: event.input.into(),
        })
        .collect();
    scenario_log(source, flyable, &session.flown(), inputs)
}

fn scenario_log(
    source: &ScenarioSource,
    flyable: &Flyable,
    flown: &Flown,
    inputs: Vec<LoggedInput>,
) -> RunLog {
    RunLog {
        format_version: FORMAT_VERSION,
        scenario: flyable.name().to_owned(),
        seed: flyable.seed(),
        physics_hz: PHYSICS_HZ,
        ticks: flown.ticks,
        sample_hz: SAMPLE_HZ,
        source: Some(source.clone()),
        inputs,
        checkpoints: logged(&flown.checkpoints),
        final_hash: hex(flown.final_hash),
        channels: flown.log.channel_logs(),
        contacts: flown
            .contacts
            .iter()
            .flat_map(ColumnLog::channel_logs)
            .collect(),
        load: flown
            .load
            .iter()
            .flat_map(ColumnLog::channel_logs)
            .collect(),
        crashes: flown.crashes.iter().map(LoggedCrash::from).collect(),
    }
}

/// What a [`ScenarioSource`] says, loaded.
#[derive(Clone, Debug)]
pub struct Loaded {
    /// The scenario or route.
    pub flyable: Flyable,
    airframe: Airframe,
    design: Option<Airframe>,
}

impl Loaded {
    /// The aircraft, and the one its controllers were designed for.
    #[must_use]
    pub fn craft(&self) -> Craft<'_> {
        Craft {
            airframe: &self.airframe,
            design: self.design.as_ref().unwrap_or(&self.airframe),
        }
    }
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
/// and the final fingerprint. Both the reference scenario and a scenario file, which is flown from
/// the scenario and airframe text the log carries, are flown with their recorded inputs.
/// `document` names the log in errors.
///
/// # Errors
///
/// [`ReplayError::Log`] naming the field at fault if the log is malformed or describes a run
/// this build cannot fly: another format version, scenario, rate or length, other channels,
/// inputs out of order, out of range or of another kind of run, a fingerprint that is not 16 hexadecimal digits, or a scenario or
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
    let on_the_way = [
        first_sample_difference(&log.channels, &replayed.log),
        first_checkpoint_difference(&recorded_checkpoints, &replayed.checkpoints),
    ];
    // A piloted flight that differs may also come down at another time, and so be shorter.
    if on_the_way.iter().all(Option::is_none) {
        check_lengths(
            document,
            log,
            &recorded_checkpoints,
            &replayed.checkpoints,
            &replayed.log,
        )?;
    }
    let [sample, checkpoint] = on_the_way;
    let candidates = [
        sample,
        checkpoint,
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
    let inputs = input_log(document, &log.inputs, LoggedCommand::reference)?;
    let (run, replayed) =
        determinism::replay_logged(log.seed, &inputs).map_err(ReplayError::Scenario)?;
    Ok(Replayed {
        checkpoints: run.checkpoints,
        final_hash: run.final_hash,
        log: replayed,
    })
}

/// A scenario or route run as a log has it, checked and ready to fly again.
struct Recorded {
    loaded: Loaded,
    inputs: InputLog<Input>,
}

/// The run of `log`, from the scenario and airframe text of its `source`.
fn recorded(
    document: &str,
    log: &RunLog,
    source: &ScenarioSource,
) -> Result<Recorded, EngineError> {
    let scenario_name = format!("{} in {document}", source.scenario_file);
    let airframe_name = format!("{} in {document}", source.airframe_file);
    check_terrain(document, source)?;
    let mut loaded = source.load_as(&scenario_name, &airframe_name)?;
    loaded.flyable = loaded.flyable.seeded(Some(log.seed));
    let flyable = &loaded.flyable;
    if log.scenario != flyable.name() {
        let reason = format!(
            "the scenario in the log is named \"{}\"; found \"{}\"",
            flyable.name(),
            log.scenario
        );
        return Err(refuse(document, "scenario", reason));
    }
    let inputs = input_log(document, &log.inputs, LoggedCommand::given)?;
    check_commands(document, &inputs)?;
    if matches!(flyable, Flyable::Route(_)) {
        check_unpiloted(document, &inputs)?;
    }
    let possible = match log.ticks.cmp(&flyable.ticks()) {
        // A pilot's flight may have come down, and a given one have been recorded before its end.
        Ordering::Less => !log.inputs.is_empty(),
        Ordering::Equal => true,
        Ordering::Greater => false,
    };
    if !possible {
        let reason = format!(
            "the scenario in the log takes {} ticks; found {}",
            flyable.ticks(),
            log.ticks
        );
        return Err(refuse(document, "ticks", reason));
    }
    Ok(Recorded { loaded, inputs })
}

/// The scenario in the log flown again, seeded with the log's seed.
fn replay_scenario(
    document: &str,
    log: &RunLog,
    source: &ScenarioSource,
) -> Result<Replayed, ReplayError> {
    let run = recorded(document, log, source)?;
    let loaded = &run.loaded;
    let flown = loaded
        .flyable
        .fly(loaded.craft(), &run.inputs, log.ticks)
        .map_err(ReplayError::Fly)?;
    Ok(Replayed {
        checkpoints: flown.checkpoints,
        final_hash: flown.final_hash,
        log: flown.log,
    })
}

/// Flies the scenario or route recorded in `log` again and shows `watch` the flight before every tick
/// and at its end, for what a log does not hold, such as the sensors' readings.
///
/// # Errors
///
/// As [`replay_run`], and [`ReplayError::Log`] if the run is the reference scenario, which has no
/// vehicle to watch, or if the flight does not end as it did when it was recorded.
pub fn watch_run(
    document: &str,
    log: &RunLog,
    watch: &mut impl FnMut(&AnySession),
) -> Result<(), ReplayError> {
    check_supported(document, log)?;
    let Some(source) = &log.source else {
        let reason = format!("{REFERENCE} has no vehicle to watch");
        return Err(refuse(document, "scenario", reason).into());
    };
    let run = recorded(document, log, source)?;
    let mut session =
        AnySession::new(&run.loaded.flyable, run.loaded.craft()).map_err(ReplayError::Fly)?;
    let mut inputs = Replay::new(&run.inputs);
    for tick in 0..log.ticks {
        for event in inputs.due(tick) {
            session.give(event.input).map_err(ReplayError::Fly)?;
        }
        watch(&session);
        session.step(1).map_err(ReplayError::Fly)?;
    }
    watch(&session);
    let ended = hex(session.state_hash());
    if ended == log.final_hash {
        return Ok(());
    }
    let reason = format!(
        "the flight ended with the fingerprint {} and does with {ended} when it is flown again; \
         `mjk replay` finds where they part",
        log.final_hash
    );
    Err(refuse(document, "final_hash", reason).into())
}

/// The terrain read for a replay must be the terrain that was flown over.
fn check_terrain(document: &str, source: &ScenarioSource) -> Result<(), EngineError> {
    let Some(own) = &source.terrain else {
        return Ok(());
    };
    let found = hex(fingerprint(&own.bytes));
    if found == own.hash {
        return Ok(());
    }
    let path = FieldPath::root().key("source").key("terrain").key("hash");
    let reason = format!(
        "the run was flown over {} with fingerprint {}; the file read has {found}",
        own.file, own.hash
    );
    Err(EngineError::config(document, path, reason))
}

/// A refusal of the log's `field`, saying why.
fn refuse(document: &str, field: &str, reason: String) -> EngineError {
    EngineError::config(document, FieldPath::root().key(field), reason)
}

/// The format and rates must be this build's, and the channels the run's.
fn check_supported(document: &str, log: &RunLog) -> Result<(), EngineError> {
    let version = log.format_version;
    let unsupported = match version.cmp(&FORMAT_VERSION) {
        Ordering::Less => Some(format!(
            "format version {version} is no longer replayed; record the run again"
        )),
        Ordering::Equal => None,
        Ordering::Greater => Some(format!(
            "this build replays only {FORMAT_VERSION}; found {version}"
        )),
    };
    if let Some(reason) = unsupported {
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

/// The logged commands as `kind` reads them; a command it does not know is refused.
fn input_log<I: Copy>(
    document: &str,
    logged: &[LoggedInput],
    kind: impl Fn(LoggedCommand) -> Option<I>,
) -> Result<InputLog<I>, EngineError> {
    let mut inputs = InputLog::with_capacity(logged.len());
    for (index, input) in logged.iter().enumerate() {
        let command = kind(input.command).ok_or_else(|| {
            input_error(
                document,
                index,
                "command",
                "this scenario takes other commands",
            )
        })?;
        inputs
            .record(input.tick, command)
            .map_err(|error| input_error(document, index, "tick", error))?;
    }
    Ok(inputs)
}

/// Every command must be one that [`Session::give`] takes.
fn check_commands(document: &str, inputs: &InputLog<Input>) -> Result<(), EngineError> {
    for (index, event) in inputs.events().iter().enumerate() {
        match event.input {
            Input::Pilot(command) => command
                .check()
                .map_err(|error| input_error(document, index, "command", error))?,
            Input::Autopilot(outputs) => outputs
                .check()
                .map_err(|error| input_error(document, index, "command", error))?,
        }
    }
    Ok(())
}

/// A route takes no pilot's command.
fn check_unpiloted(document: &str, inputs: &InputLog<Input>) -> Result<(), EngineError> {
    let mut given = inputs.events().iter();
    given
        .position(|event| matches!(event.input, Input::Pilot(_)))
        .map_or(Ok(()), |index| {
            Err(input_error(
                document,
                index,
                "command",
                "a route has no pilot",
            ))
        })
}

fn input_error(
    document: &str,
    index: usize,
    field: &str,
    reason: impl fmt::Display,
) -> EngineError {
    let path = FieldPath::root().key("inputs").index(index).key(field);
    EngineError::config(document, path, reason.to_string())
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
