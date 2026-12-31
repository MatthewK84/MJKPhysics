//! Validation studies whose results are published in the book, run by `mjk validate <study>`.
//!
//! Each study returns its results as data and formats them as Markdown; the book includes the
//! generated tables, and a test fails if a committed table no longer matches the code.

pub mod aerosonde;
pub mod analytic;
pub mod atmosphere;
pub mod battery;
pub mod body_aero;
pub mod check;
pub mod contact;
pub mod determinism;
pub mod dynamic_inflow;
pub mod flight_control;
pub mod geometric_control;
pub mod inertial_sensors;
pub mod integrators;
pub mod motor;
pub mod multirotor;
pub mod plot;
pub mod propeller;
pub mod report;
pub mod rotor_drag;
pub mod rotor_tiers;
pub mod skywalker_x8;
pub mod tier_mission;
pub mod turbulence;
pub mod wing_routes;
