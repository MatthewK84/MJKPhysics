//! What an aircraft is given from outside the engine ([#74](https://github.com/MatthewK84/MJKPhysics/issues/74)):
//! a pilot's commands, or the outputs of an autopilot that takes the place of the built-in controllers.
//!
//! An autopilot such as `ArduPilot` or PX4 runs as a program of its own. A front end tells it how the
//! aircraft moves and gives its outputs to the flight, tick by tick; the engine knows no program and no
//! protocol. A flight records what it is given, so it can be flown again without the autopilot.

use std::fmt;

use mjk_control::multirotor::PilotCommand;

use crate::scenario::ROTORS;

/// An autopilot's outputs, held until the next ones.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Actuators {
    /// The command to the ESC of each rotor, in the airframe's order, from 0 to 1.
    pub motors: [f64; ROTORS],
}

impl Actuators {
    /// Checks that every output is in its range.
    ///
    /// # Errors
    ///
    /// An [`OutputError`] naming the first that is not.
    pub fn check(&self) -> Result<(), OutputError> {
        let mut motors = self.motors.iter().enumerate();
        let wrong = motors.find(|(_, value)| !(0.0..=1.0).contains(*value));
        wrong.map_or(Ok(()), |(motor, value)| {
            Err(OutputError {
                motor,
                value: *value,
            })
        })
    }
}

/// An autopilot's output is out of range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutputError {
    /// The motor, counted from 0.
    pub motor: usize,
    /// The output.
    pub value: f64,
}

impl fmt::Display for OutputError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self { motor, value } = self;
        write!(
            f,
            "an autopilot's output for a motor is from 0 to 1; found {value} for motor {motor}"
        )
    }
}

impl core::error::Error for OutputError {}

/// One thing that a flight was given.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Input {
    /// A pilot's command.
    Pilot(PilotCommand),
    /// An autopilot's outputs.
    Autopilot(Actuators),
}
