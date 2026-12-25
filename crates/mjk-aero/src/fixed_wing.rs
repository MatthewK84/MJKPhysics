//! Fixed-wing aircraft: the coefficients of their aerodynamics
//! ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)).
//!
//! An airframe file gives the coefficients, each with its source; the book's *Configuration
//! files* page lists them.

mod coefficients;

pub use coefficients::{
    Coefficients, DragTerms, ForceAxes, Lateral, Longitudinal, Reference, Stall,
};
