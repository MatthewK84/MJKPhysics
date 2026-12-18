//! Trajectories for the geometric controller to track, Eqs. (TRAJ-1) to (TRAJ-11): a closed-form
//! figure-eight for tracking tests, and missions flown as minimum-snap trajectories
//! ([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)).
//!
//! A mission's [`Primitive`]s become points to pass through or stop at. Each run between two
//! stops is solved once, before the flight, for the seventh-degree segments that minimize the
//! integral of squared snap ([`minimum_snap`]); sampling a [`Trajectory`] then evaluates one
//! segment and allocates nothing.

mod figure_eight;
mod minimum_snap;
mod plan;
mod polynomial;

pub use figure_eight::FigureEight;
pub use minimum_snap::{AxisRun, SnapError, minimum_snap};
pub use plan::{
    MAX_POINTS, MAX_TURNS, MIN_SEGMENT_S, ORBIT_STEP_RAD, Primitive, STOP_FACTOR, Trajectory,
    TrajectoryError, YAW_RATE_RAD_S,
};
pub use polynomial::{HERMITE, Polynomial7, SNAP_COST};
