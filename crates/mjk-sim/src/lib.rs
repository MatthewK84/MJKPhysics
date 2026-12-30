//! World composition, scheduling, airframes and scenarios.
//!
//! The top engine crate: it may depend on every other engine crate, and nothing in the engine may
//! depend on it. It holds configuration loading and the airframe format ([`config`],
//! [#18](https://github.com/MatthewK84/MJKPhysics/issues/18)), the columnar log writer
//! ([`log`]), recorded runs and their replay ([`run_log`]), the built-in airfoil polars
//! ([`airfoils`]), a multirotor's aerodynamic loads on its body ([`vehicle`],
//! [#24](https://github.com/MatthewK84/MJKPhysics/issues/24)), its control allocation from the
//! airframe file ([`allocator`], [#25](https://github.com/MatthewK84/MJKPhysics/issues/25)),
//! scenario files and their runner ([`config::load_scenario`], [`scenario`],
//! [#28](https://github.com/MatthewK84/MJKPhysics/issues/28)), a flight's state as one row of
//! numbers ([`snapshot`]), where its lift and thrust are carried ([`loading`],
//! [#68](https://github.com/MatthewK84/MJKPhysics/issues/68)), an airframe's shape for whoever draws it ([`drawing`],
//! [#36](https://github.com/MatthewK84/MJKPhysics/issues/36)), a fixed-wing aircraft as one system
//! ([`flight::fixed_wing`], [#46](https://github.com/MatthewK84/MJKPhysics/issues/46)) and its
//! steady flight ([`analysis`], [#47](https://github.com/MatthewK84/MJKPhysics/issues/47)), many runs
//! of one flight ([`batch`], [#77](https://github.com/MatthewK84/MJKPhysics/issues/77)), what an autopilot
//! outside the engine gives an aircraft ([`autopilot`],
//! [#74](https://github.com/MatthewK84/MJKPhysics/issues/74)), and the
//! validation studies ([`validation`]).

pub mod airfoils;
pub mod allocator;
pub mod analysis;
pub mod autopilot;
pub mod batch;
pub mod config;
pub mod drawing;
pub mod failure;
pub mod flight;
pub mod flyable;
pub mod loading;
pub mod log;
pub mod rotor_inflow;
pub mod route;
pub mod run_log;
pub mod scenario;
pub mod snapshot;
pub mod telemetry;
pub mod validation;
pub mod vehicle;
