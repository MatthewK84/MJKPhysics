//! `mjk modes`: the steady level flight of a fixed-wing airframe and its natural motions
//! ([#48](https://github.com/MatthewK84/MJKPhysics/issues/48)), at one airspeed as a table or
//! between two as the points of a root locus, in the standard's sea-level air.

use mjk_core::EngineError;
use mjk_sim::analysis::{LOCUS_HEADER, Trim, TrimTarget, linearize, locus_points, modes, trim};
use mjk_sim::config::{load_airframe, sea_level};
use mjk_sim::flight::fixed_wing::{FixedWingPlant, PropulsorChoice};

use crate::exit::{Exit, Failure};
use crate::files::{self, STDIO};

/// The physics rate the ESC's delays are rounded to, as in a scenario, Hz.
const PHYSICS_HZ: u32 = 1000;

/// How many equal steps a root locus takes from the first airspeed to the last.
const LOCUS_STEPS: u32 = 20;

/// Loads the airframe at `path` as a fixed-wing aircraft.
fn load(path: &str) -> Result<FixedWingPlant, Failure> {
    let text = files::read(path)?;
    let loaded = load_airframe(files::input_name(path), &text);
    let airframe = loaded.map_err(|error| Failure::engine(&error))?.airframe;
    let choice = PropulsorChoice::default();
    FixedWingPlant::from_airframe(&airframe, choice, sea_level(), PHYSICS_HZ)
        .map_err(|error| Failure::new(Exit::Input, error.to_string()))
}

const fn level(airspeed_m_s: f64) -> TrimTarget {
    TrimTarget {
        airspeed_m_s,
        climb_rad: 0.0,
        turn_radius_m: None,
    }
}

/// `angle_rad` in degrees with a true minus sign, as the table has.
fn degrees(angle_rad: f64) -> String {
    format!("{:.2}°", angle_rad.to_degrees()).replace('-', "−")
}

/// The steady flight in a sentence.
fn sentence(at: &Trim) -> String {
    let deflections = at.controls.deflections;
    format!(
        "Level flight at {} m/s in sea-level air: angle of attack {}, sideslip {}, roll {}, \
         elevator {}, aileron {}, rudder {}, throttle {:.3}.\n\n",
        at.target.airspeed_m_s,
        degrees(at.alpha_rad),
        degrees(at.beta_rad),
        degrees(at.attitude.roll_rad),
        degrees(deflections.elevator_rad),
        degrees(deflections.aileron_rad),
        degrees(deflections.rudder_rad),
        at.controls.throttle,
    )
}

/// Prints the natural motions of the airframe at `path` in level flight at `airspeed_m_s`.
///
/// # Errors
///
/// An I/O failure if the file cannot be read, an input failure if it is not a fixed-wing
/// aircraft, and a simulation failure if it cannot fly level at that airspeed.
pub fn table(path: &str, airspeed_m_s: f64) -> Result<Exit, Failure> {
    let plant = load(path)?;
    let report = || -> Result<String, EngineError> {
        let at = trim(&plant, level(airspeed_m_s))?;
        Ok(sentence(&at) + &modes(&linearize(&plant, &at)?)?.table())
    };
    let text = report().map_err(|error| Failure::engine(&error))?;
    files::write(STDIO, &text)?;
    Ok(Exit::Success)
}

/// Prints the root locus of the airframe at `path` in level flight from the airspeed `from` to
/// `to`, m/s, as CSV.
///
/// # Errors
///
/// As [`table`], at the first airspeed that cannot be flown.
pub fn locus(path: &str, from: f64, to: f64) -> Result<Exit, Failure> {
    let plant = load(path)?;
    let mut text = LOCUS_HEADER.to_owned();
    for step in 0..=LOCUS_STEPS {
        let share = f64::from(step) / f64::from(LOCUS_STEPS);
        let airspeed = from + (to - from) * share;
        let points = locus_points(&plant, level(airspeed))
            .map_err(|error| Failure::new(Exit::of(&error), format!("{airspeed} m/s: {error}")))?;
        text.push_str(&points);
    }
    files::write(STDIO, &text)?;
    Ok(Exit::Success)
}
