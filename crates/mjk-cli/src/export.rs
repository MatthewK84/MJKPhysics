//! `mjk export`: a recorded run for other programs
//! ([#79](https://github.com/MatthewK84/MJKPhysics/issues/79)).
//!
//! The run is flown again for what its log does not hold: the rotors, what the controller asked for,
//! and what each sensor read. It goes into one MCAP file, which Foxglove and `PlotJuggler` open, or into
//! a CSV file for each topic.

mod foxglove;
mod recording;
mod table;

use std::path::Path;

use crate::args::Export;
use crate::exit::{Exit, Failure};
use crate::files;
use crate::replay::read;

/// Writes the run log at `path`, or on standard input for `-`, as `to` asks.
///
/// # Errors
///
/// As [`crate::replay::run`], an input failure if the run does not end as it did when it was recorded,
/// and an I/O failure if a file cannot be written.
pub fn run(path: &str, to: &Export) -> Result<Exit, Failure> {
    let recording = recording::of(files::input_name(path), &read(path)?)?;
    match to {
        Export::Mcap(out) => files::write_bytes(out, &foxglove::mcap(&recording)?)?,
        Export::Csv(dir) => {
            let dir = Path::new(dir);
            files::create_dir(dir)?;
            for (name, text) in recording.csv() {
                files::write(&dir.join(name).display().to_string(), &text)?;
            }
        }
    }
    Ok(Exit::Success)
}
