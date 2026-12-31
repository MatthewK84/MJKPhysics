//! The command line, parsed into a [`Command`].

use std::num::NonZeroU32;

use mjk_sim::run_log::REFERENCE;

use crate::exit::Failure;
use crate::files::STDIO;

/// What `mjk --help` prints, and what follows a usage error.
pub const USAGE: &str = "\
usage: mjk --version | --help
       mjk validate [all] [--out <dir>]
       mjk validate (integrators [--timing] | determinism | atmosphere | analytic | motor
                     | battery | propeller | rotor-drag | dynamic-inflow | rotor-tiers
                     | body-aero | flight-control | geometric-control | wing-routes
                     | skywalker-x8 | aerosonde | turbulence | inertial-sensors | contact
                     | tier-mission)
       mjk validate --suite multirotor
       mjk run (reference | <scenario.toml>) [--seed <n>] [--log <file.json>] [--csv <file.csv>]
               [--loading <file.csv>] [--sample <n>]
       mjk batch <scenario.toml> --runs <n> [--seed <n>] [--threads <n>] [--out <dir>]
       mjk sitl ardupilot <scenario.toml> [--port <n>] [--seed <n>] [--log <file.json>]
       mjk sitl px4 <scenario.toml> [--mission <file.waypoints>] [--speed <n>] [--port <n>]
                [--ground-port <n>] [--seed <n>] [--log <file.json>]
       mjk replay <file.json>
       mjk export <file.json> (<file.mcap> | --csv <dir>)
       mjk trace <scenario.toml> <file>
       mjk airframe <file.toml>
       mjk modes <airframe.toml> <m/s> [<m/s>]
       mjk terrain import <survey.tif> <out.terrain>
       mjk random <seed> <name>... --bytes <n>
A file named - is standard input or output.";

/// Where `mjk validate` writes the tables: the book's validation pages, from the repository root.
pub const DEFAULT_OUT: &str = "docs/src/validation";

/// A validation study.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Study {
    /// RK4 against RKMK4 on a tumbling body (#12).
    Integrators,
    /// The reference scenario's fingerprints beside a replay of its inputs (#14).
    Determinism,
    /// The atmosphere model beside the 1976 standard's tables (#15).
    Atmosphere,
    /// The simulation loop against closed-form solutions (#16).
    Analytic,
    /// The motor and ESC against their closed forms (#19).
    Motor,
    /// The battery against its closed forms (#20).
    Battery,
    /// The propeller beside the UIUC measurements (#21).
    Propeller,
    /// A rotor's in-plane drag against edgewise speed (#22).
    RotorDrag,
    /// A rotor whose induced flow is a state, beside the quasi-steady solve (#109).
    DynamicInflow,
    /// The rotor fidelity tiers at the hover calibration and along three sweeps (#23).
    RotorTiers,
    /// The body's drag in a free fall and its rotors' ground effect (#24).
    BodyAero,
    /// The cascaded controller's step responses and windup (#26).
    FlightControl,
    /// The geometric controller's figure-eight and recovery (#27).
    GeometricControl,
    /// Both fixed-wing aircraft on a rectangle and through changes of airspeed (#49).
    WingRoutes,
    /// The Skywalker X8 against the equations, linear model and poles of its papers (#51).
    SkywalkerX8,
    /// The Aerosonde against a reference written apart from the engine (#50).
    Aerosonde,
    /// The turbulence's spectra and intensity beside the published ones (#53).
    Turbulence,
    /// An accelerometer's and a gyro's noise, recovered from its Allan deviation (#72).
    InertialSensors,
    /// Textbook scenes of bodies in contact and on joints (#61).
    Contact,
    /// One mission flown at each rotor fidelity tier (#108).
    TierMission,
    /// The multirotor validation report, a suite (#31).
    Multirotor,
}

impl Study {
    /// Every study, in the order `mjk validate` runs them; it leaves out the slow ones.
    pub const ALL: [Self; 21] = [
        Self::Integrators,
        Self::Determinism,
        Self::Atmosphere,
        Self::Analytic,
        Self::Motor,
        Self::Battery,
        Self::Propeller,
        Self::RotorDrag,
        Self::DynamicInflow,
        Self::RotorTiers,
        Self::BodyAero,
        Self::FlightControl,
        Self::GeometricControl,
        Self::WingRoutes,
        Self::SkywalkerX8,
        Self::Aerosonde,
        Self::Turbulence,
        Self::InertialSensors,
        Self::Contact,
        Self::TierMission,
        Self::Multirotor,
    ];

    /// Its name on the command line.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Integrators => "integrators",
            Self::Determinism => "determinism",
            Self::Atmosphere => "atmosphere",
            Self::Analytic => "analytic",
            Self::Motor => "motor",
            Self::Battery => "battery",
            Self::Propeller => "propeller",
            Self::RotorDrag => "rotor-drag",
            Self::DynamicInflow => "dynamic-inflow",
            Self::RotorTiers => "rotor-tiers",
            Self::BodyAero => "body-aero",
            Self::FlightControl => "flight-control",
            Self::GeometricControl => "geometric-control",
            Self::WingRoutes => "wing-routes",
            Self::SkywalkerX8 => "skywalker-x8",
            Self::Aerosonde => "aerosonde",
            Self::Turbulence => "turbulence",
            Self::InertialSensors => "inertial-sensors",
            Self::Contact => "contact",
            Self::TierMission => "tier-mission",
            Self::Multirotor => "multirotor",
        }
    }

    /// The file its table is written to.
    #[must_use]
    pub const fn file(self) -> &'static str {
        match self {
            Self::Integrators => "integrator-study.md",
            Self::Determinism => "determinism.md",
            Self::Atmosphere => "atmosphere.md",
            Self::Analytic => "analytic.md",
            Self::Motor => "motor.md",
            Self::Battery => "battery.md",
            Self::Propeller => "propeller.md",
            Self::RotorDrag => "rotor-drag.md",
            Self::DynamicInflow => "dynamic-inflow.md",
            Self::RotorTiers => "rotor-tiers.md",
            Self::BodyAero => "body-aero.md",
            Self::FlightControl => "flight-control.md",
            Self::GeometricControl => "geometric-control.md",
            Self::WingRoutes => "wing-routes.md",
            Self::SkywalkerX8 => "skywalker-x8.md",
            Self::Aerosonde => "aerosonde.md",
            Self::Turbulence => "turbulence.md",
            Self::InertialSensors => "inertial-sensors.md",
            Self::Contact => "contact.md",
            Self::TierMission => "tier-mission.md",
            Self::Multirotor => "multirotor.md",
        }
    }

    /// True for a suite, a report over many checks, which `--suite` names.
    const fn is_suite(self) -> bool {
        matches!(self, Self::Multirotor)
    }

    /// True for a study that takes minutes, which `mjk validate` runs only when it is named.
    #[must_use]
    pub const fn is_slow(self) -> bool {
        matches!(self, Self::TierMission)
    }

    /// The study, or the suite if `suite`, called `name`.
    fn named(name: &str, suite: bool) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|study| study.is_suite() == suite && study.name() == name)
    }
}

/// Options of `mjk run`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RunOptions {
    /// The scenario: `reference`, or a scenario file.
    pub scenario: String,
    /// The master seed, if given: it replaces the scenario's.
    pub seed: Option<u64>,
    /// Where to write the run log as JSON.
    pub log: Option<String>,
    /// Where to write the state log as CSV.
    pub csv: Option<String>,
    /// Where to write, as CSV, where the rotors and the wing carried their thrust and lift.
    pub loading: Option<String>,
    /// The number of the run to fly out of the scenario's batch, if one of those.
    pub sample: Option<u32>,
}

/// Options of `mjk batch`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BatchOptions {
    /// The scenario file.
    pub scenario: String,
    /// How many runs.
    pub runs: NonZeroU32,
    /// The batch's seed, if given: it replaces the scenario's.
    pub seed: Option<u64>,
    /// How many threads fly them; one for each processor if absent.
    pub threads: Option<NonZeroU32>,
    /// The directory for a table of the runs and one of the envelope, if any.
    pub out: Option<String>,
}

/// The port that `ArduPilot` talks to if it is not told another.
const ARDUPILOT_PORT: u16 = 9002;

/// The port on which PX4 looks for a simulator.
const PX4_PORT: u16 = 4560;
/// The port on which PX4 hears a ground station.
const PX4_GROUND_PORT: u16 = 18570;

/// The autopilot of `mjk sitl`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AutopilotKind {
    /// `ArduPilot`.
    ArduPilot,
    /// PX4.
    Px4(Px4Options),
}

/// What PX4 is told besides the flight.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Px4Options {
    /// The file with a mission for it.
    pub mission: Option<String>,
    /// The UDP port on which it hears a ground station.
    pub ground_port: u16,
    /// The most times faster than time that the flight may go.
    pub speed: Option<NonZeroU32>,
}

impl Default for Px4Options {
    fn default() -> Self {
        Self {
            mission: None,
            ground_port: PX4_GROUND_PORT,
            speed: None,
        }
    }
}

/// Options of `mjk sitl`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SitlOptions {
    /// Which autopilot flies.
    pub autopilot: AutopilotKind,
    /// The scenario file.
    pub scenario: String,
    /// The port to listen on.
    pub port: u16,
    /// The master seed, if given: it replaces the scenario's.
    pub seed: Option<u64>,
    /// Where to write the run log as JSON.
    pub log: Option<String>,
}

/// An airspeed as written on the command line, checked to be a number: comparing the text keeps
/// commands comparable.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Airspeed(String);

impl Airspeed {
    fn parse(word: &str) -> Result<Self, Failure> {
        let number: Result<f64, _> = word.parse();
        number
            .map(|_| Self(word.to_owned()))
            .map_err(|_| Failure::usage(format!("an airspeed is a number in m/s; found `{word}`")))
    }

    /// Its value, m/s.
    #[must_use]
    pub fn value(&self) -> f64 {
        self.0.parse().unwrap_or(f64::NAN)
    }
}

/// What `mjk export` writes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Export {
    /// One MCAP file.
    Mcap(String),
    /// A directory with a CSV file for each topic.
    Csv(String),
}

/// A parsed command line.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Command {
    /// Print the usage.
    Help,
    /// Print the version.
    Version,
    /// Run every study but the slow ones and write each table into a directory.
    ValidateAll {
        /// The directory.
        out: String,
        /// Run the slow ones too, and write the report.
        whole: bool,
    },
    /// Run one study and print its table.
    Validate(Study),
    /// Time each integration method.
    Timing,
    /// Fly a scenario.
    Run(RunOptions),
    /// Fly a scenario many times with its numbers varied.
    Batch(BatchOptions),
    /// Fly a scenario with an autopilot that runs as a program of its own.
    Sitl(SitlOptions),
    /// Fly a recorded run again and compare.
    Replay {
        /// The run log.
        log: String,
    },
    /// Write a recorded run for other programs.
    Export {
        /// The run log.
        log: String,
        /// What to write.
        to: Export,
    },
    /// Fly a scenario and write its state at every tick.
    Trace {
        /// The scenario file.
        scenario: String,
        /// Where to write the trace.
        out: String,
    },
    /// Load an airframe and print its page.
    Airframe {
        /// The airframe file.
        file: String,
    },
    /// Print a fixed-wing airframe's natural motions, or a root locus.
    Modes {
        /// The airframe file.
        file: String,
        /// Airspeed, m/s.
        from: Airspeed,
        /// The other end of a root locus, m/s.
        to: Option<Airspeed>,
    },
    /// Turn a survey of real ground into a terrain file.
    ImportTerrain {
        /// The survey, a `GeoTIFF`.
        survey: String,
        /// The terrain file to write.
        out: String,
    },
    /// Write random streams.
    Random(Vec<String>),
}

/// Parses the arguments after the program name.
///
/// # Errors
///
/// A usage failure saying what is wrong.
pub fn parse(words: &[&str]) -> Result<Command, Failure> {
    match words {
        [] | ["--help" | "-h"] => Ok(Command::Help),
        ["--version" | "-V"] => Ok(Command::Version),
        ["validate", rest @ ..] => validate(rest),
        ["run", rest @ ..] => run(rest).map(Command::Run),
        ["batch", rest @ ..] => batch(rest).map(Command::Batch),
        ["sitl", rest @ ..] => sitl(rest).map(Command::Sitl),
        ["replay", log] => Ok(Command::Replay {
            log: (*log).to_owned(),
        }),
        ["replay", ..] => Err(Failure::usage("name one run log to replay")),
        ["export", rest @ ..] => export(rest),
        ["trace", scenario, out] => Ok(Command::Trace {
            scenario: (*scenario).to_owned(),
            out: (*out).to_owned(),
        }),
        ["trace", ..] => Err(Failure::usage(
            "name a scenario file, then the file to write",
        )),
        ["airframe", file] => Ok(Command::Airframe {
            file: (*file).to_owned(),
        }),
        ["airframe", ..] => Err(Failure::usage("name one airframe file")),
        ["modes", file, rest @ ..] => modes(file, rest),
        ["modes"] => Err(Failure::usage(MODES_TAKES)),
        ["terrain", "import", survey, out] => Ok(Command::ImportTerrain {
            survey: (*survey).to_owned(),
            out: (*out).to_owned(),
        }),
        ["terrain", ..] => Err(Failure::usage(
            "`terrain import` takes a survey, then the file to write",
        )),
        ["random", rest @ ..] => Ok(Command::Random(
            rest.iter().map(|word| (*word).to_owned()).collect(),
        )),
        _ => Err(Failure::usage(format!(
            "unknown arguments `{}`",
            words.join(" ")
        ))),
    }
}

fn export(words: &[&str]) -> Result<Command, Failure> {
    let (log, to) = match words {
        [log, "--csv", dir] => (log, Export::Csv((*dir).to_owned())),
        [log, out] if *out != "--csv" => (log, Export::Mcap((*out).to_owned())),
        _ => {
            return Err(Failure::usage(
                "name one run log, then the MCAP file to write, or --csv and a directory",
            ));
        }
    };
    Ok(Command::Export {
        log: (*log).to_owned(),
        to,
    })
}

/// What `mjk modes` wants.
const MODES_TAKES: &str = "name one airframe file, then one or two airspeeds in m/s";

fn modes(file: &str, airspeeds: &[&str]) -> Result<Command, Failure> {
    let (from, to) = match airspeeds {
        [one] => (Airspeed::parse(one)?, None),
        [one, other] => (Airspeed::parse(one)?, Some(Airspeed::parse(other)?)),
        _ => return Err(Failure::usage(MODES_TAKES)),
    };
    Ok(Command::Modes {
        file: file.to_owned(),
        from,
        to,
    })
}

/// Every study, or with `whole` the slow ones and the report too, into `out`.
fn every_study(out: &str, whole: bool) -> Command {
    Command::ValidateAll {
        out: out.to_owned(),
        whole,
    }
}

fn validate(words: &[&str]) -> Result<Command, Failure> {
    match words {
        [] => Ok(every_study(DEFAULT_OUT, false)),
        ["all"] => Ok(every_study(DEFAULT_OUT, true)),
        ["--out", dir] => Ok(every_study(dir, false)),
        ["all", "--out", dir] => Ok(every_study(dir, true)),
        ["--out"] | ["all", "--out"] => Err(Failure::usage("--out takes a directory")),
        ["--suite", name] => Study::named(name, true)
            .map(Command::Validate)
            .ok_or_else(|| {
                Failure::usage(format!("unknown suite `{name}`: the suite is multirotor"))
            }),
        ["--suite"] => Err(Failure::usage("--suite takes a suite: multirotor")),
        ["integrators", "--timing"] => Ok(Command::Timing),
        [name] => Study::named(name, false)
            .map(Command::Validate)
            .ok_or_else(|| {
                Failure::usage(format!(
                    "unknown study `{name}`: the studies are integrators, determinism, atmosphere, \
                 analytic, motor, battery, propeller, rotor-drag, dynamic-inflow, rotor-tiers, \
                 body-aero, flight-control, geometric-control, wing-routes, skywalker-x8, \
                 aerosonde, turbulence, inertial-sensors, contact and tier-mission"
                ))
            }),
        _ => Err(Failure::usage(format!(
            "unknown arguments to validate: `{}`",
            words.join(" ")
        ))),
    }
}

fn run(words: &[&str]) -> Result<RunOptions, Failure> {
    let Some((scenario, rest)) = words.split_first() else {
        return Err(Failure::usage(format!(
            "name a scenario file, or `{REFERENCE}` for the built-in scenario"
        )));
    };
    let mut options = RunOptions {
        scenario: (*scenario).to_owned(),
        seed: None,
        log: None,
        csv: None,
        loading: None,
        sample: None,
    };
    for pair in rest.chunks(2) {
        match pair {
            ["--seed", value] => options.seed = Some(seed(value)?),
            ["--sample", value] => options.sample = Some(whole("--sample", value)?.get()),
            ["--log", path] => options.log = Some((*path).to_owned()),
            ["--csv", path] => options.csv = Some((*path).to_owned()),
            ["--loading", path] => options.loading = Some((*path).to_owned()),
            _ => {
                let option = pair.join(" ");
                return Err(Failure::usage(format!("unknown option to run: `{option}`")));
            }
        }
    }
    check(&options)?;
    Ok(options)
}

/// Whether the options go together.
fn check(options: &RunOptions) -> Result<(), Failure> {
    let files = [&options.log, &options.csv, &options.loading];
    let to_stdout = files.iter().filter(|file| file.as_deref() == Some(STDIO));
    if to_stdout.count() > 1 {
        return Err(Failure::usage(
            "only one of --log, --csv and --loading can write to standard output",
        ));
    }
    if options.scenario == REFERENCE && options.loading.is_some() {
        return Err(Failure::usage(
            "the reference run has no rotors and no wing: --loading takes a scenario file",
        ));
    }
    if options.scenario == REFERENCE && options.sample.is_some() {
        return Err(Failure::usage(
            "nothing varies in the reference run: --sample takes a scenario file",
        ));
    }
    Ok(())
}

fn batch(words: &[&str]) -> Result<BatchOptions, Failure> {
    let takes = || Failure::usage("name a scenario file, then --runs and how many");
    let (scenario, rest) = words.split_first().ok_or_else(takes)?;
    let mut runs = None;
    let mut options = BatchOptions {
        scenario: (*scenario).to_owned(),
        runs: NonZeroU32::MIN,
        seed: None,
        threads: None,
        out: None,
    };
    for pair in rest.chunks(2) {
        match pair {
            ["--runs", value] => runs = Some(whole("--runs", value)?),
            ["--seed", value] => options.seed = Some(seed(value)?),
            ["--threads", value] => options.threads = Some(whole("--threads", value)?),
            ["--out", dir] => options.out = Some((*dir).to_owned()),
            _ => {
                let option = pair.join(" ");
                return Err(Failure::usage(format!(
                    "unknown option to batch: `{option}`"
                )));
            }
        }
    }
    options.runs = runs.ok_or_else(takes)?;
    Ok(options)
}

fn sitl(words: &[&str]) -> Result<SitlOptions, Failure> {
    let (mut autopilot, port, scenario, rest) = match words {
        ["ardupilot", scenario, rest @ ..] => {
            (AutopilotKind::ArduPilot, ARDUPILOT_PORT, scenario, rest)
        }
        ["px4", scenario, rest @ ..] => {
            let own = Px4Options::default();
            (AutopilotKind::Px4(own), PX4_PORT, scenario, rest)
        }
        _ => {
            let takes = "name the autopilot, `ardupilot` or `px4`, then a scenario file";
            return Err(Failure::usage(takes));
        }
    };
    let (mut log, mut master, mut own_port) = (None, None, port);
    for pair in rest.chunks(2) {
        match (pair, &mut autopilot) {
            (["--port", value], _) => own_port = numbered_port("--port", value)?,
            (["--seed", value], _) => master = Some(seed(value)?),
            (["--log", path], _) => log = Some((*path).to_owned()),
            (["--mission", path], AutopilotKind::Px4(own)) => {
                own.mission = Some((*path).to_owned());
            }
            (["--ground-port", value], AutopilotKind::Px4(own)) => {
                own.ground_port = numbered_port("--ground-port", value)?;
            }
            (["--speed", value], AutopilotKind::Px4(own)) => {
                own.speed = Some(whole("--speed", value)?);
            }
            _ => {
                let option = pair.join(" ");
                let unknown = format!("unknown option to sitl: `{option}`");
                return Err(Failure::usage(unknown));
            }
        }
    }
    Ok(SitlOptions {
        autopilot,
        scenario: (*scenario).to_owned(),
        port: own_port,
        seed: master,
        log,
    })
}

fn numbered_port(option: &str, value: &str) -> Result<u16, Failure> {
    value.parse().map_err(|_| {
        Failure::usage(format!(
            "{option} takes a whole number from 0 to {}; found `{value}`",
            u16::MAX
        ))
    })
}

/// The whole number from 1 up that `option` was given as `value`.
fn whole(option: &str, value: &str) -> Result<NonZeroU32, Failure> {
    value.parse().map_err(|_| {
        Failure::usage(format!(
            "{option} takes a whole number from 1 up; found `{value}`"
        ))
    })
}

fn seed(value: &str) -> Result<u64, Failure> {
    value.parse().map_err(|_| {
        Failure::usage(format!(
            "--seed takes a whole number from 0 to {}; found `{value}`",
            u64::MAX
        ))
    })
}
