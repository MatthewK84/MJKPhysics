//! The fixed-wing flight controller
//! ([#49](https://github.com/MatthewK84/MJKPhysics/issues/49)), Eqs. (FWC-1) to (FWC-8): roll,
//! pitch and yaw loops closed one around another, and the modes in which a pilot flies through
//! them.
//!
//! An angle's error asks for a body rate, and a rate's error for a deflection, added to the one
//! that trims the aircraft. The deflections shrink as the airspeed grows, as their effect grows
//! with it. The loops read the true state; sensors and estimators arrive with M7.

mod loops;
mod pilot;

pub use loops::{
    AttitudeDemand, AxisGains, InnerLoops, WingControls, WingFeedback, WingGains, WingLimits,
    WingState, YawGains,
};
pub use pilot::{MAX_LEAD_RAD, WingPilot, WingPilotCommand};
