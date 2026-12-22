//! The studies of the single models a multirotor is made of, for their verdicts.

use std::fmt;

use super::MultirotorError;
use crate::validation::battery::{self, battery_study};
use crate::validation::body_aero::{self, body_aero_study};
use crate::validation::flight_control::{self, flight_control_study};
use crate::validation::geometric_control::{self, geometric_control_study};
use crate::validation::motor::{self, motor_study};
use crate::validation::propeller::{self, propeller_study};
use crate::validation::rotor_drag::{self, rotor_drag_study};
use crate::validation::rotor_tiers::{self, rotor_tiers_study};

/// One study's verdict.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelVerdict {
    /// The study's name on the command line.
    pub name: &'static str,
    /// What it checks.
    pub about: &'static str,
    /// The page it is on, from the validation pages.
    pub page: &'static str,
    /// True if it passed.
    pub passed: bool,
}

/// The verdict on `results`, or why the study could not run.
fn verdict<T, E: fmt::Display>(
    [name, about, page]: [&'static str; 3],
    results: Result<T, E>,
    passed: impl Fn(&T) -> bool,
) -> Result<ModelVerdict, MultirotorError> {
    let results = results.map_err(|error| MultirotorError::Study {
        name,
        reason: error.to_string(),
    })?;
    Ok(ModelVerdict {
        name,
        about,
        page,
        passed: passed(&results),
    })
}

/// The verdicts of the studies of motors, batteries and rotors.
fn propulsion() -> Result<[ModelVerdict; 5], MultirotorError> {
    Ok([
        verdict(
            [
                "motor",
                "The motor and ESC against closed forms",
                "../models/motor.md",
            ],
            motor_study(),
            |checks| motor::passed(checks),
        )?,
        verdict(
            [
                "battery",
                "The battery against closed forms",
                "../models/battery.md",
            ],
            battery_study(),
            |checks| battery::passed(checks),
        )?,
        verdict(
            [
                "propeller",
                "The propeller against UIUC's wind tunnel",
                "../models/propeller.md",
            ],
            propeller_study(),
            propeller::passed,
        )?,
        verdict(
            [
                "rotor-drag",
                "Rotor drag's linearity on the UIUC blade",
                "../models/rotor-oblique.md",
            ],
            rotor_drag_study(),
            rotor_drag::passed,
        )?,
        verdict(
            [
                "rotor-tiers",
                "The four rotor tiers at hover",
                "../models/rotor-tiers.md",
            ],
            rotor_tiers_study(),
            rotor_tiers::passed,
        )?,
    ])
}

/// The verdicts of the studies of the body and the controllers.
fn vehicle() -> Result<[ModelVerdict; 3], MultirotorError> {
    Ok([
        verdict(
            [
                "body-aero",
                "Body drag and ground effect",
                "../models/body-aero.md",
            ],
            body_aero_study(),
            body_aero::passed,
        )?,
        verdict(
            [
                "flight-control",
                "The example's step responses and windup",
                "../models/flight-control.md",
            ],
            flight_control_study(),
            flight_control::passed,
        )?,
        verdict(
            [
                "geometric-control",
                "The geometric controller's tracking and recovery",
                "../models/flight-control.md",
            ],
            geometric_control_study(),
            geometric_control::passed,
        )?,
    ])
}

/// Runs every study and gives its verdict.
///
/// # Errors
///
/// [`MultirotorError::Study`] if one could not run, which tests rule out.
pub fn verdicts() -> Result<Vec<ModelVerdict>, MultirotorError> {
    let mut verdicts = propulsion()?.to_vec();
    verdicts.extend(vehicle()?);
    Ok(verdicts)
}
