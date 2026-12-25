//! Rotor, propulsion and fixed-wing aerodynamic models.
//!
//! Builds on [`mjk_dynamics`] and [`mjk_env`]. Holds the brushless motor, ESC and battery models
//! in [`propulsion`] ([#19](https://github.com/MatthewK84/MJKPhysics/issues/19),
//! [#20](https://github.com/MatthewK84/MJKPhysics/issues/20)), and blade element momentum theory in axial and
//! oblique flow, with blade flapping and dynamic inflow, in [`rotor`]
//! ([#21](https://github.com/MatthewK84/MJKPhysics/issues/21), [#22](https://github.com/MatthewK84/MJKPhysics/issues/22)), with the rotor fidelity
//! tiers ([#23](https://github.com/MatthewK84/MJKPhysics/issues/23)). The airframe's drag and the
//! rotors' ground effect are in [`body`] ([#24](https://github.com/MatthewK84/MJKPhysics/issues/24)).
//! The aerodynamics of fixed-wing aircraft are in [`fixed_wing`]
//! ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43), [#44](https://github.com/MatthewK84/MJKPhysics/issues/44)),
//! and their servos and mixing in [`actuator`]
//! ([#45](https://github.com/MatthewK84/MJKPhysics/issues/45)). Their propulsion will join
//! these ([#46](https://github.com/MatthewK84/MJKPhysics/issues/46)).

pub mod actuator;
pub mod body;
pub mod fixed_wing;
pub mod propulsion;
pub mod rotor;
