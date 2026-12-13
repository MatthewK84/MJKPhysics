//! Rotor, propulsion and fixed-wing aerodynamic models.
//!
//! Builds on [`mjk_dynamics`] and [`mjk_env`]. Holds the brushless motor, ESC and battery models
//! in [`propulsion`] ([#19](https://github.com/MatthewK84/MJKPhysics/issues/19),
//! [#20](https://github.com/MatthewK84/MJKPhysics/issues/20)), and blade element momentum theory in axial flow in
//! [`rotor`] ([#21](https://github.com/MatthewK84/MJKPhysics/issues/21)). It will hold the forward-flight extensions
//! ([#22](https://github.com/MatthewK84/MJKPhysics/issues/22)–[#24](https://github.com/MatthewK84/MJKPhysics/issues/24)), and the fixed-wing
//! coefficient model and propulsion ([#44](https://github.com/MatthewK84/MJKPhysics/issues/44), [#46](https://github.com/MatthewK84/MJKPhysics/issues/46)).

pub mod propulsion;
pub mod rotor;
