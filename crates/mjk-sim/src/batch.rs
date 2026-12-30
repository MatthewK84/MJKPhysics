//! Many runs of one scenario or route with its numbers varied
//! ([#77](https://github.com/MatthewK84/MJKPhysics/issues/77)), Eqs. (MC-1) to (MC-4).
//!
//! A [`BatchPlan`] says what varies: every number of the airframe file with an `uncertainty`, and
//! what the scenario's `[dispersions]` list. Each run has a seed of its own, made from the batch's and
//! the run's number, and draws every number from its own stream, so a run is the same whichever
//! thread flies it and whatever else is in the batch. The aircraft varies; its controllers go on
//! taking it for the one in the airframe file.

use core::num::NonZeroUsize;
use core::sync::atomic::{AtomicU32, Ordering};
use std::fmt;
use std::thread;

use mjk_core::{EngineError, FieldPath};
use mjk_math::Xoshiro256StarStar;

use crate::config::{
    Assertion, DispersionsConfig, DocumentKind, RouteConfig, ScenarioConfig, is_kind,
    parse_document,
};
use crate::flyable::AnySession;
use crate::log::Channel;
use crate::run_log::ScenarioSource;
use crate::scenario::{FlyError, ROTORS, Verdict};
use crate::validation::determinism::{CHANNELS, PHYSICS_HZ};

mod dispersion;
mod statistics;

pub use dispersion::{CUT, VariedFile, VariedNumber};
pub use statistics::{PERCENTILES, chance};

use dispersion::{Document, rewritten};
use statistics::percentiles;

/// The most runs a batch has.
pub const MAX_RUNS: u32 = 100_000;

/// How often a flight is looked at for its envelope, Hz.
pub const ENVELOPE_HZ: u32 = 10;
/// The steps between two moments.
const ENVELOPE_STEPS: u32 = PHYSICS_HZ / ENVELOPE_HZ;

/// What an envelope is of.
pub const ENVELOPE: [Channel; 9] = [
    quantity("north", "m"),
    quantity("east", "m"),
    quantity("down", "m"),
    quantity("ground_speed", "m/s"),
    quantity("climb_rate", "m/s"),
    quantity("roll", "rad"),
    quantity("pitch", "rad"),
    quantity("bus_voltage", "V"),
    quantity("battery_current", "A"),
];

const fn quantity(name: &'static str, unit: &'static str) -> Channel {
    Channel { name, unit }
}

/// One moment of a flight, in the order of [`ENVELOPE`].
type Moment = [f64; ENVELOPE.len()];

/// The [`PERCENTILES`] of a quantity.
pub type Percentiles = [f64; PERCENTILES.len()];

/// What a batch flies.
#[derive(Clone, Debug, PartialEq)]
pub struct BatchPlan {
    source: ScenarioSource,
    seed: u64,
    runs: u32,
    varied: Vec<VariedNumber>,
    assertions: Vec<Assertion>,
}

/// One run of a batch, ready to fly on its own.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawn {
    /// Its files, with its numbers in them.
    pub source: ScenarioSource,
    /// Its seed.
    pub seed: u64,
    /// Its numbers, in the order of [`BatchPlan::varied`].
    pub values: Vec<f64>,
}

/// How a run ended.
#[derive(Clone, Debug, PartialEq)]
pub struct Ended {
    /// The fingerprint of its last state.
    pub final_hash: u64,
    /// One verdict per assertion, in the scenario's order.
    pub verdicts: Vec<Verdict>,
    /// How many times it ran into something or lost a part.
    pub crashes: usize,
    /// Where it was: north, east, down, m.
    pub position_m: [f64; 3],
}

impl Ended {
    /// True if every assertion held.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.verdicts.iter().all(Verdict::passed)
    }
}

/// A run of a batch.
#[derive(Clone, Debug)]
pub struct RunOutcome {
    /// Its number, from 1.
    pub run: u32,
    /// Its seed.
    pub seed: u64,
    /// Its numbers, in the order of [`BatchPlan::varied`].
    pub values: Vec<f64>,
    /// How it ended, or why it could not be flown.
    pub ended: Result<Ended, FlyError>,
}

impl RunOutcome {
    /// True if it was flown and every assertion held.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.ended.as_ref().is_ok_and(Ended::passed)
    }
}

/// How an assertion came out over a batch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CheckSummary {
    /// The assertion, as the scenario has it.
    pub assertion: Assertion,
    /// How many runs it held in.
    pub passed: u32,
    /// The percentiles of its worst value; none if no run was flown.
    pub worst: Option<Percentiles>,
}

/// Where the runs of a batch were at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EnvelopeRow {
    /// The time, s.
    pub time_s: f64,
    /// The percentiles of each quantity in [`ENVELOPE`]; none for one that the aircraft does not have.
    pub quantities: [Option<Percentiles>; ENVELOPE.len()],
}

/// What came of a batch.
#[derive(Clone, Debug)]
pub struct BatchSummary {
    /// Every run, in order.
    pub runs: Vec<RunOutcome>,
    /// How many passed.
    pub passed: u32,
    /// Each assertion.
    pub checks: Vec<CheckSummary>,
    /// Each moment, [`ENVELOPE_HZ`] to the second.
    pub envelope: Vec<EnvelopeRow>,
}

/// Why a batch could not be flown.
#[derive(Clone, Debug)]
pub enum BatchError {
    /// The numbers of a run make a file that does not load.
    Drawn {
        /// The run.
        run: u32,
        /// What is wrong with the file.
        error: EngineError,
    },
    /// A thread stopped before its runs were flown.
    Thread,
}

impl fmt::Display for BatchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Drawn { run, error } => {
                write!(
                    f,
                    "the numbers drawn for run {run} cannot be flown: {error}"
                )
            }
            Self::Thread => f.write_str("a thread stopped before its runs were flown"),
        }
    }
}

impl std::error::Error for BatchError {}

/// The `[dispersions]` of the scenario or route in `source`.
fn dispersions(source: &ScenarioSource) -> Result<DispersionsConfig, EngineError> {
    let (name, text) = (&source.scenario_file, &source.scenario_text);
    let written = if is_kind(text, DocumentKind::Route) {
        parse_document::<RouteConfig>(name, text, DocumentKind::Route)?.dispersions
    } else {
        parse_document::<ScenarioConfig>(name, text, DocumentKind::Scenario)?.dispersions
    };
    Ok(written.unwrap_or_default())
}

impl BatchPlan {
    /// `runs` flights of the scenario or route in `source`, seeded with `seed`, or else with the
    /// scenario's own.
    ///
    /// # Errors
    ///
    /// An [`EngineError`] if a file does not load, if a number that is to vary is not there, or for a
    /// number of runs outside 1 to [`MAX_RUNS`].
    pub fn new(source: ScenarioSource, runs: u32, seed: Option<u64>) -> Result<Self, EngineError> {
        if !(1..=MAX_RUNS).contains(&runs) {
            let reason = format!("a batch has from 1 to {MAX_RUNS} runs; found {runs}");
            return Err(EngineError::config(
                "the batch",
                FieldPath::root().key("runs"),
                reason,
            ));
        }
        let loaded = source.load()?;
        let assertions = loaded.flyable.assertions().to_vec();
        let varied = varied(&source)?;
        Ok(Self {
            seed: seed.unwrap_or_else(|| loaded.flyable.seed()),
            source,
            runs,
            varied,
            assertions,
        })
    }

    /// How many runs there are.
    #[must_use]
    pub const fn runs(&self) -> u32 {
        self.runs
    }

    /// The batch's seed.
    #[must_use]
    pub const fn seed(&self) -> u64 {
        self.seed
    }

    /// What varies.
    #[must_use]
    pub fn varied(&self) -> &[VariedNumber] {
        &self.varied
    }

    /// Run number `run`, Eq. (MC-1). It does not depend on how many runs the batch has.
    #[must_use]
    pub fn draw(&self, run: u32) -> Drawn {
        let mut random = Xoshiro256StarStar::named(self.seed, &format!("run {run} of a batch"));
        // A program that keeps every number as a 64-bit float reads it back exactly.
        let seed = random.next_u64() >> 11;
        let values: Vec<f64> = self.varied.iter().map(|own| own.draw(seed)).collect();
        let mut source = self.source.clone();
        let changed = |text: &str, file| rewritten(text, file, &self.varied, &values);
        if let Some(text) = changed(&source.scenario_text, VariedFile::Scenario) {
            source.scenario_text = text;
        }
        if let Some(text) = changed(&source.airframe_text, VariedFile::Airframe) {
            source.design_text = Some(core::mem::replace(&mut source.airframe_text, text));
        }
        Drawn {
            source,
            seed,
            values,
        }
    }
}

/// Every number that varies in the files of `source`.
fn varied(source: &ScenarioSource) -> Result<Vec<VariedNumber>, EngineError> {
    let own = dispersions(source)?;
    let document = |name, text, file| Document {
        name,
        scenario: &source.scenario_file,
        file,
        text,
    };
    let airframe = document(
        &source.airframe_file,
        &source.airframe_text,
        VariedFile::Airframe,
    );
    let scenario = document(
        &source.scenario_file,
        &source.scenario_text,
        VariedFile::Scenario,
    );
    let mut all = Vec::new();
    if own.uncertainties {
        // What the scenario says about a number goes before what the airframe file says.
        all = airframe.uncertain(|path| own.airframe.contains_key(path))?;
    }
    for (file, spreads) in [(&airframe, &own.airframe), (&scenario, &own.scenario)] {
        for (path, spread) in spreads {
            all.extend(file.varied(path, spread)?);
        }
    }
    all.retain(|number| number.deviation > 0.0);
    all.sort_by(|one, other| (one.file, &one.path).cmp(&(other.file, &other.path)));
    Ok(all)
}

/// A run and the moments of its flight.
struct Flight {
    outcome: RunOutcome,
    moments: Vec<Moment>,
}

/// What `session` shows now.
fn moment(session: &AnySession) -> Moment {
    let all = session.snapshot();
    let [_, north, east, down, v_north, v_east, v_down, ..] = all;
    let [roll, pitch, ..] = session.telemetry();
    // The battery comes after the state, the rotors' speeds and their commands.
    let mut battery = all.into_iter().skip(CHANNELS.len() + 2 * ROTORS);
    let mut next = || battery.next().unwrap_or(f64::NAN);
    let (bus_voltage, battery_current) = (next(), next());
    [
        north,
        east,
        down,
        libm::hypot(v_north, v_east),
        -v_down,
        roll,
        pitch,
        bus_voltage,
        battery_current,
    ]
}

/// Flies `session` to its end, and gives how it ended and its moments.
fn fly_out(session: &mut AnySession, moments: &mut Vec<Moment>) -> Result<Ended, FlyError> {
    moments.push(moment(session));
    // bound: the flight has a last tick, and a step that flies none ends the loop
    while session.step(ENVELOPE_STEPS)? != 0 {
        moments.push(moment(session));
    }
    let flown = session.flown();
    let [_, north, east, down, ..] = session.snapshot();
    Ok(Ended {
        final_hash: flown.final_hash,
        verdicts: flown.verdicts,
        crashes: flown.crashes.len(),
        position_m: [north, east, down],
    })
}

/// Flies run number `run` of `plan`.
fn fly_one(plan: &BatchPlan, run: u32) -> Result<Flight, BatchError> {
    let drawn = plan.draw(run);
    let refuse = |error| BatchError::Drawn { run, error };
    let loaded = drawn.source.load().map_err(refuse)?;
    let craft = loaded.craft();
    let flyable = loaded.flyable.clone().seeded(Some(drawn.seed));
    let mut moments = Vec::new();
    let ended = AnySession::new(&flyable, craft)
        .and_then(|mut session| fly_out(&mut session, &mut moments));
    let outcome = RunOutcome {
        run,
        seed: drawn.seed,
        values: drawn.values,
        ended,
    };
    Ok(Flight { outcome, moments })
}

/// Flies runs of `plan` until `next` has given out the last of them.
fn fly_some(plan: &BatchPlan, next: &AtomicU32) -> Vec<Result<Flight, BatchError>> {
    let taken = (0..plan.runs).map(|_| next.fetch_add(1, Ordering::Relaxed));
    let own = taken.take_while(|run| *run <= plan.runs);
    own.map(|run| fly_one(plan, run)).collect()
}

/// Flies every run of `plan` on up to `threads` threads. The summary does not depend on how many there
/// are.
///
/// # Errors
///
/// [`BatchError::Drawn`] for the first run with numbers that a file cannot have, such as a mass below
/// zero. A run that loads and then cannot be flown is an outcome, which did not pass.
pub fn fly_batch(plan: &BatchPlan, threads: NonZeroUsize) -> Result<BatchSummary, BatchError> {
    let next = AtomicU32::new(1);
    let flown = thread::scope(|scope| {
        // This thread flies too. Where there are no others, as in WebAssembly, it flies them all.
        let others: Vec<_> = (1..threads.get())
            .map_while(|_| {
                let own = || fly_some(plan, &next);
                thread::Builder::new().spawn_scoped(scope, own).ok()
            })
            .collect();
        let mut all = fly_some(plan, &next);
        for other in others {
            all.extend(other.join().map_err(|_| BatchError::Thread)?);
        }
        Ok(all)
    })?;
    let mut flights = Vec::with_capacity(flown.len());
    let mut refused = Vec::new();
    for own in flown {
        match own {
            Ok(flight) => flights.push(flight),
            Err(error) => refused.push(error),
        }
    }
    let number = |error: &BatchError| match error {
        BatchError::Drawn { run, .. } => *run,
        BatchError::Thread => 0,
    };
    if let Some(first) = refused.into_iter().min_by_key(number) {
        return Err(first);
    }
    flights.sort_by_key(|flight| flight.outcome.run);
    Ok(summary(plan, flights))
}

fn count(runs: impl Iterator<Item = bool>) -> u32 {
    runs.map(u32::from).sum()
}

fn summary(plan: &BatchPlan, flights: Vec<Flight>) -> BatchSummary {
    let envelope = envelope(&flights);
    let runs: Vec<RunOutcome> = flights.into_iter().map(|own| own.outcome).collect();
    let checks = plan.assertions.iter().enumerate();
    let checks = checks.map(|(index, assertion)| {
        let ended = runs.iter().filter_map(|own| own.ended.as_ref().ok());
        let verdicts: Vec<&Verdict> = ended.filter_map(|own| own.verdicts.get(index)).collect();
        let mut worst: Vec<f64> = verdicts.iter().map(|own| own.worst).collect();
        CheckSummary {
            assertion: *assertion,
            passed: count(verdicts.iter().map(|own| own.passed())),
            worst: percentiles(&mut worst),
        }
    });
    BatchSummary {
        passed: count(runs.iter().map(RunOutcome::passed)),
        checks: checks.collect(),
        envelope,
        runs,
    }
}

/// The percentiles of every moment over the runs that were flown to their end.
fn envelope(flights: &[Flight]) -> Vec<EnvelopeRow> {
    let whole = flights.iter().filter(|own| own.outcome.ended.is_ok());
    let whole: Vec<&[Moment]> = whole.map(|own| own.moments.as_slice()).collect();
    let rows = whole.iter().map(|own| own.len()).max().unwrap_or(0);
    let mut all = Vec::with_capacity(rows);
    for (row, tenths) in (0..rows).zip(0_u32..) {
        let time_s = f64::from(tenths) / f64::from(ENVELOPE_HZ);
        let now: Vec<&Moment> = whole.iter().filter_map(|own| own.get(row)).collect();
        let mut quantities = [None; ENVELOPE.len()];
        for (index, own) in quantities.iter_mut().enumerate() {
            let each = now.iter().filter_map(|moment| moment.get(index));
            *own = percentiles(&mut each.copied().collect::<Vec<f64>>());
        }
        all.push(EnvelopeRow { time_s, quantities });
    }
    all
}
