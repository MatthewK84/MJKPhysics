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
