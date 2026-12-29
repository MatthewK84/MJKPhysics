//! Parts that fail in flight ([#76](https://github.com/MatthewK84/MJKPhysics/issues/76)), Eqs. (FLT-1)
//! to (FLT-4).
//!
//! The controller is told nothing: it goes on with the allocation it has, as a real one does.

use std::fmt;

use mjk_aero::propulsion::Braking;

use super::plant::VehiclePlant;
use super::sensing::Sensing;
use crate::config::Fault;

/// A fault in a part that the aircraft does not have.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaultError {
    /// There is no such rotor.
    Rotor {
        /// The number given.
        rotor: usize,
        /// The rotors there are.
        rotors: usize,
    },
    /// There are not so many cells.
    Cells {
        /// The number given.
        failed: u32,
        /// The cells there are.
        cells: u32,
    },
}

impl fmt::Display for FaultError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Rotor { rotor, rotors } => write!(
                f,
                "there is no rotor {rotor}: the airframe has {rotors}, counted from 0"
            ),
            Self::Cells { failed, cells } => {
                write!(f, "{failed} cells cannot fail in a battery of {cells}")
            }
        }
    }
}

impl std::error::Error for FaultError {}

/// Which motors are not driven, and until when.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Faults<const N: usize> {
    /// The tick from which each motor is driven again.
    driven_from: [u64; N],
}

impl<const N: usize> Default for Faults<N> {
    fn default() -> Self {
        Self {
            driven_from: [0; N],
        }
    }
}

impl<const N: usize> Faults<N> {
    /// Checks that `plant` has what `fault` breaks.
    ///
    /// # Errors
    ///
    /// A [`FaultError`] if it does not.
    pub fn check(plant: &VehiclePlant<N>, fault: &Fault) -> Result<(), FaultError> {
        let cells = plant.power().pack().cells();
        match *fault {
            Fault::Motor { rotor } | Fault::Propeller { rotor, .. } | Fault::Esc { rotor, .. }
                if rotor >= N =>
            {
                Err(FaultError::Rotor { rotor, rotors: N })
            }
            Fault::Cells { failed } if failed > cells => Err(FaultError::Cells { failed, cells }),
            _ => Ok(()),
        }
    }

    /// Breaks what `fault` says at `tick`.
    pub fn apply(
        &mut self,
        fault: &Fault,
        tick: u64,
        plant: &mut VehiclePlant<N>,
        sensing: Option<&mut Sensing>,
    ) {
        match *fault {
            Fault::Motor { rotor } => self.stop_driving(rotor, u64::MAX),
            Fault::Esc { rotor, ticks } => self.stop_driving(rotor, tick.saturating_add(ticks)),
            Fault::Propeller {
                rotor,
                remaining,
                imbalance_kg_m,
            } => {
                plant.damage(rotor, remaining);
                if let Some((sensing, imbalance_kg_m)) = sensing.zip(imbalance_kg_m) {
                    sensing.unbalance(rotor, imbalance_kg_m);
                }
            }
            Fault::Cells { failed } => plant.fail_cells(failed),
        }
    }

    /// Leaves the motor of `rotor` alone until `tick`, or for as long as it already is.
    fn stop_driving(&mut self, rotor: usize, tick: u64) {
        if let Some(from) = self.driven_from.get_mut(rotor) {
            *from = tick.max(*from);
        }
    }

    /// Whether each motor is driven in the step that begins at `tick`, Eq. (FLT-1).
    #[must_use]
    pub fn driven(&self, tick: u64) -> [bool; N] {
        self.driven_from.map(|from| tick >= from)
    }
}

/// The braking of a motor that nothing drives.
pub(super) const FREE: Braking = Braking::None;
