//! Fixed-wing aircraft: the coefficients of their aerodynamics
//! ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)) and the force and moment they give
//! ([#44](https://github.com/MatthewK84/MJKPhysics/issues/44)), Eqs. (FWA-1) to (FWA-9).
//!
//! An airframe file gives the coefficients, each with its source; the book's *Configuration
//! files* page lists them, and *Fixed-wing aerodynamics* gives the equations. [`LiftSpread`] says where
//! along a wing the lift is ([#68](https://github.com/MatthewK84/MJKPhysics/issues/68)).

mod coefficients;
mod lifting_line;
mod loads;

pub use coefficients::{
    Coefficients, DragTerms, ForceAxes, Lateral, Longitudinal, Reference, Stall,
};
pub use lifting_line::{LiftSpread, STRIPS};
pub use loads::{
    AeroLoads, AirData, Deflections, FixedWingAero, FixedWingError, FlightPoint,
    MIN_RATE_AIRSPEED_M_S, Totals,
};
