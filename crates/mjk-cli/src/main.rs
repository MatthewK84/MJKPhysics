//! The `mjk` command-line tool ([#17](https://github.com/MatthewK84/MJKPhysics/issues/17)).
//!
//! A front end, not part of the engine: it reads and writes files, and turns engine errors into
//! messages and exit codes. The book's *Command-line tool* page describes every command, the
//! exit codes and the log format.
//!
//! - `mjk validate` runs every validation study and writes the tables the book includes;
//!   `mjk validate <study>` prints one.
//! - `mjk run` flies the reference scenario or a scenario file
//!   ([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)), writes its log, and reports
//!   the scenario's assertions.
//! - `mjk batch` flies a scenario many times with its numbers varied, and reports how often its
//!   assertions hold ([#77](https://github.com/MatthewK84/MJKPhysics/issues/77)).
//! - `mjk sitl ardupilot` flies a scenario with an autopilot that runs as a program of its own
//!   ([#74](https://github.com/MatthewK84/MJKPhysics/issues/74)).
//! - `mjk replay <log>` flies a recorded run again and checks it, to the bit.
//! - `mjk export <log>` writes a recorded run, with its sensors' readings, as an MCAP file or as CSV
//!   files for other programs ([#79](https://github.com/MatthewK84/MJKPhysics/issues/79)).
//! - `mjk trace` flies a scenario file and writes its fingerprint and state at every tick, to
//!   compare builds ([#33](https://github.com/MatthewK84/MJKPhysics/issues/33)).
//! - `mjk airframe <file>` loads an airframe file and prints its page, every parameter with its
//!   source.
//! - `mjk modes <file> <m/s>` prints a fixed-wing airframe's natural motions in level flight, or
//!   its root locus between two airspeeds
//!   ([#48](https://github.com/MatthewK84/MJKPhysics/issues/48)).
//! - `mjk terrain import <survey> <file>` turns a survey of real ground into a terrain file
//!   ([#62](https://github.com/MatthewK84/MJKPhysics/issues/62)).
//! - `mjk random` writes named random streams for statistical test suites.

mod airframe;
mod args;
mod batch;
mod exit;
mod export;
mod files;
mod modes;
mod random;
mod replay;
mod run;
mod sitl;
mod terrain;
mod trace;
mod validate;

use std::process::ExitCode;

use args::{Command, USAGE};
use exit::{Exit, Failure};

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let words: Vec<&str> = args.iter().map(String::as_str).collect();
    args::parse(&words)
        .and_then(execute)
        .unwrap_or_else(|failure| report(&failure))
        .into()
}

fn execute(command: Command) -> Result<Exit, Failure> {
    match command {
        Command::Help => {
            println!("{USAGE}");
            Ok(Exit::Success)
        }
        Command::Version => {
            println!("mjk {}", env!("CARGO_PKG_VERSION"));
            Ok(Exit::Success)
        }
        Command::ValidateAll { out, whole } => validate::all(&out, whole),
        Command::Validate(study) => validate::one(study),
        Command::Timing => validate::timing(),
        Command::Run(options) => run::run(&options),
        Command::Batch(options) => batch::run(&options),
        Command::Sitl(options) => sitl::run(&options),
        Command::Replay { log } => replay::run(&log),
        Command::Export { log, to } => export::run(&log, &to),
        Command::Trace { scenario, out } => trace::run(&scenario, &out),
        Command::Airframe { file } => airframe::run(&file),
        Command::Modes {
            file,
            from,
            to: None,
        } => modes::table(&file, from.value()),
        Command::Modes {
            file,
            from,
            to: Some(to),
        } => modes::locus(&file, from.value(), to.value()),
        Command::ImportTerrain { survey, out } => terrain::import(&survey, &out),
        Command::Random(rest) => random::run(&rest),
    }
}

/// Prints the failure, and the usage after a command-line mistake.
fn report(failure: &Failure) -> Exit {
    eprintln!("error: {}", failure.message);
    if failure.exit == Exit::Usage {
        eprintln!("{USAGE}");
    }
    failure.exit
}
