//! What an aircraft is given from outside the engine ([#74](https://github.com/MatthewK84/MJKPhysics/issues/74)):
//! a pilot's commands, or the outputs of an autopilot that takes the place of the built-in controllers.
//!
//! An autopilot such as `ArduPilot` or PX4 runs as a program of its own. A front end tells it how the
//! aircraft moves and gives its outputs to the flight, tick by tick; the engine knows no program and no
//! protocol. A flight records what it is given, so it can be flown again without the autopilot.

use std::fmt;

pub use mjk_aero::actuator::MAX_SURFACES;
use mjk_control::multirotor::PilotCommand;
use mjk_dynamics::InputLog;

use crate::scenario::{FlyError, ROTORS};

/// An autopilot's outputs, held until the next ones. Those for what an aircraft lacks do nothing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Actuators {
    /// The command to the ESC of each rotor, in the airframe's order, from 0 to 1.
    pub motors: [f64; ROTORS],
    /// Where each control surface of a fixed-wing aircraft is to go, in the airframe's order: −1 for its
    /// least deflection, 0 for none and 1 for its most.
    pub surfaces: [f64; MAX_SURFACES],
}

impl Actuators {
    /// Checks that every output is in its range.
    ///
    /// # Errors
    ///
    /// An [`OutputError`] naming the first that is not.
    pub fn check(&self) -> Result<(), OutputError> {
        let first = |values: &[f64], least: f64| {
            let mut numbered = values.iter().copied().enumerate();
            numbered.find(|(_, value)| !(least..=1.0).contains(value))
        };
        if let Some((index, value)) = first(&self.motors, 0.0) {
            return Err(OutputError::Motor { index, value });
        }
        if let Some((index, value)) = first(&self.surfaces, -1.0) {
            return Err(OutputError::Surface { index, value });
        }
        Ok(())
    }
}

/// An autopilot's output is out of range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OutputError {
    /// One for a motor.
    Motor {
        /// The motor, counted from 0.
        index: usize,
        /// The output.
        value: f64,
    },
    /// One for a control surface.
    Surface {
        /// The surface, counted from 0.
        index: usize,
        /// The output.
        value: f64,
    },
}

impl fmt::Display for OutputError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Motor { index, value } => write!(
                f,
                "an autopilot's output for a motor is from 0 to 1; found {value} for motor {index}"
            ),
            Self::Surface { index, value } => write!(
                f,
                "an autopilot's output for a control surface is from -1 to 1; found {value} for \
                 surface {index}"
            ),
        }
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

/// Records in `inputs` that an autopilot has given `outputs` at `tick` of a flight of `ticks`; of several at
/// a tick, the last count. After the flight's end it does nothing.
///
/// # Errors
///
/// [`FlyError::Output`] if one of them is out of range, and [`FlyError::Piloted`] once a pilot flies.
pub(crate) fn record_outputs(
    inputs: &mut InputLog<Input>,
    (tick, ticks): (u64, u64),
    outputs: &Actuators,
) -> Result<(), FlyError> {
    outputs.check().map_err(FlyError::Output)?;
    let given = Input::Autopilot(*outputs);
    match inputs.events().last().map(|event| event.input) {
        Some(Input::Pilot(_)) => return Err(FlyError::Piloted),
        Some(last) if last == given => return Ok(()),
        Some(Input::Autopilot(_)) => {}
        None => {
            // Room for other outputs at every tick, and for a pilot's command at the last.
            let room = usize::try_from(ticks).unwrap_or(usize::MAX);
            *inputs = InputLog::with_capacity(room.saturating_add(1));
        }
    }
    if tick >= ticks {
        return Ok(());
    }
    Ok(inputs.record_held(tick, given)?)
}
