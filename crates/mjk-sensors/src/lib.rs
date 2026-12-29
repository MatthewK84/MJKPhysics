//! Inertial, GNSS, barometric, magnetic, range and airspeed sensor models.
//!
//! [`inertial`] has the accelerometer and the gyro
//! ([#72](https://github.com/MatthewK84/MJKPhysics/issues/72)), Eqs. (IMU-1) to (IMU-11), whose
//! errors that change with time are [`noise`]. [`allan`] measures that noise as it is measured on
//! real sensors. [`gnss`] has a satellite navigation receiver, and [`air`] the barometer and the
//! airspeed sensor; the remaining sensors of
//! [#73](https://github.com/MatthewK84/MJKPhysics/issues/73) are to come.
//!
//! A sensor is stepped once a physics step and allocates nothing then. Every random number comes
//! from a named stream of the run's seed, so a run repeats exactly.

pub mod air;
pub mod allan;
mod error;
mod filter;
pub mod gauge;
pub mod gnss;
pub mod inertial;
pub mod noise;

pub use error::SensorError;
