//! Flying a multirotor.
//!
//! [`plant`] couples the rigid body, the battery, the motors and the rotors into one system the
//! world loop advances ([#114](https://github.com/MatthewK84/MJKPhysics/issues/114)). The
//! cascaded flight controller that closes the loop around it arrives with
//! [#26](https://github.com/MatthewK84/MJKPhysics/issues/26).

pub mod breakage;
pub mod contacts;
pub mod crash;
pub mod falling;
pub mod faults;
pub mod fixed_wing;
pub mod launch;
mod malfunctions;
pub mod plant;
pub mod sensing;
pub mod slung;
pub mod vehicle;

use crate::config::Airframe;

/// An aircraft in flight: what it is, and what its controllers take it for. The two differ in a batch
/// ([#77](https://github.com/MatthewK84/MJKPhysics/issues/77)), where the numbers of the aircraft vary
/// and its controllers do not know.
#[derive(Clone, Copy, Debug)]
pub struct Craft<'a> {
    /// The aircraft that flies.
    pub airframe: &'a Airframe,
    /// The aircraft that its controllers, their gains and their allocation were designed for.
    pub design: &'a Airframe,
}

impl<'a> From<&'a Airframe> for Craft<'a> {
    /// An aircraft that is as designed.
    fn from(airframe: &'a Airframe) -> Self {
        Self {
            airframe,
            design: airframe,
        }
    }
}
