//! Fixed-wing aircraft: the coefficients of their aerodynamics
//! ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)) and the force and moment they give
//! ([#44](https://github.com/MatthewK84/MJKPhysics/issues/44)), Eqs. (FWA-1) to (FWA-9).
//!
//! An airframe file gives the coefficients, each with its source; the book's *Configuration
//! files* page lists them, and *Fixed-wing aerodynamics* gives the equations.

mod coefficients;
mod loads;

pub use coefficients::{
    Coefficients, DragTerms, ForceAxes, Lateral, Longitudinal, Reference, Stall,
};
pub use loads::{
    AeroLoads, AirData, Deflections, FixedWingAero, FixedWingError, FlightPoint,
    MIN_RATE_AIRSPEED_M_S, Totals,
};
