//! Control allocation, flight controllers and guidance.
//!
//! Builds on [`mjk_dynamics`]. Holds control allocation ([`allocation`],
//! [#25](https://github.com/MatthewK84/MJKPhysics/issues/25)) and the multirotor controllers
//! ([`multirotor`]): the cascade ([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)) and
//! the geometric controller ([#27](https://github.com/MatthewK84/MJKPhysics/issues/27)), with
//! missions flown as minimum-snap trajectories
//! ([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)). Will hold control-surface
//! actuators ([#45](https://github.com/MatthewK84/MJKPhysics/issues/45)) and the fixed-wing
//! autopilot ([#49](https://github.com/MatthewK84/MJKPhysics/issues/49)).

pub mod allocation;
pub mod multirotor;
