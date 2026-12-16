//! The cascaded multirotor flight controller ([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)),
//! Eqs. (MRC-1) to (MRC-8), shaped like PX4's multicopter controller: position P → velocity
//! PID → thrust vector and attitude → tilt-prioritized attitude P → body-rate PID → moment.
//!
//! Every loop works in acceleration units, so its gains are bandwidths that carry over between
//! airframes; the vehicle's mass and inertia turn the result into thrust and moment for the
//! [allocator](crate::allocation). The loops read the true state; sensors and estimators arrive
//! with M7.

mod attitude;
mod cascade;
mod gains;
mod modes;
mod pid;
mod position;
mod rate;
mod velocity;

pub use attitude::{AttitudeGains, attitude_for_thrust, attitude_rates, split_error};
pub use cascade::{Cascade, Feedback, VehicleLimits};
pub use gains::{GAIN_NAMES, GainError, GainKind, Gains, gain_kind};
pub use modes::{Mission, Mode, Setpoint, Waypoint};
pub use pid::{Pid, PidGains};
pub use position::{PositionGains, velocity_for_position};
pub use rate::RateLoop;
pub use velocity::{MIN_THRUST_FRACTION, ThrustLimits, ThrustVector, VelocityLoop, thrust_vector};
