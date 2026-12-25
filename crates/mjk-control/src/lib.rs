//! Control allocation, flight controllers and guidance.
//!
//! Builds on [`mjk_dynamics`]. Holds control allocation ([`allocation`],
//! [#25](https://github.com/MatthewK84/MJKPhysics/issues/25)) and the multirotor controllers
//! ([`multirotor`]): the cascade ([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)) and
//! the geometric controller ([#27](https://github.com/MatthewK84/MJKPhysics/issues/27)), with
//! missions flown as minimum-snap trajectories
//! ([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)). The fixed-wing controller is
//! [`fixed_wing`] ([#49](https://github.com/MatthewK84/MJKPhysics/issues/49)).

pub mod allocation;
pub mod fixed_wing;
pub mod multirotor;
