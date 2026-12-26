//! The multirotor flight controllers. The cascade
//! ([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)), Eqs. (MRC-1) to (MRC-8), is
//! shaped like PX4's multicopter controller: position P → velocity PID → thrust vector and
//! attitude → tilt-prioritized attitude P → body-rate PID → moment. The geometric controller
//! ([#27](https://github.com/MatthewK84/MJKPhysics/issues/27)), Eqs. (MRC-9) to (MRC-17), tracks
//! a trajectory on SE(3) in one loop, with the attitude, body rates and angular acceleration of
//! its flat outputs fed forward. Under either a slung load's swing can be damped, Eqs.
//! (MRC-18) and (MRC-19)
//! ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)).
//!
//! Every loop works in acceleration units, so its gains are bandwidths that carry over between
//! airframes; the vehicle's mass and inertia turn the result into thrust and moment for the
//! [allocator](crate::allocation). The loops read the true state; sensors and estimators arrive
//! with M7.

mod attitude;
mod cascade;
mod flat;
mod gains;
mod geometric;
mod modes;
mod pid;
mod pilot;
mod position;
mod rate;
mod swing;
mod trajectory;
mod velocity;

pub use attitude::{AttitudeGains, attitude_for_thrust, attitude_rates, split_error};
pub use cascade::{Cascade, Feedback, VehicleLimits};
pub use flat::{Axes, FlatOutput, FlatState, axes_for, flat_state};
pub use gains::{GAIN_NAMES, GainError, GainKind, Gains, gain_kind};
pub use geometric::{
    GEOMETRIC_GAIN_NAMES, Geometric, GeometricGains, attitude_error, correction_rate,
    desired_attitude, geometric_gain_kind, reference_for, tilt_capped, tracks,
};
pub use modes::{Mission, Mode, Setpoint, Waypoint};
pub use pid::{Pid, PidGains};
pub use pilot::{MAX_ACRO_RATE_RAD_S, Pilot, PilotCommand, PilotError, STOPPED_M_S, Sticks};
pub use position::{PositionGains, velocity_for_position};
pub use rate::RateLoop;
pub use swing::{SlungLoad, damp_swing};
pub use trajectory::{
    AxisRun, FigureEight, HERMITE, MAX_POINTS, MAX_TURNS, MIN_SEGMENT_S, ORBIT_STEP_RAD,
    Polynomial7, Primitive, SNAP_COST, STOP_FACTOR, SnapError, Trajectory, TrajectoryError,
    YAW_RATE_RAD_S, minimum_snap,
};
pub use velocity::{MIN_THRUST_FRACTION, ThrustLimits, ThrustVector, VelocityLoop, thrust_vector};
