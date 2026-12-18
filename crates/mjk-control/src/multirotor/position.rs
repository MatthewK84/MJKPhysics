//! The position loop, Eq. (MRC-7): a proportional gain per world axis gives a velocity
//! setpoint, held within the largest horizontal speed, climb and descent.

use mjk_math::{Vec3, World};

/// The position loop's gains and limits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionGains {
    /// North and east, 1/s.
    pub xy_p: f64,
    /// Down, 1/s.
    pub z_p: f64,
    /// The largest horizontal speed, m/s.
    pub max_speed_xy_m_s: f64,
    /// The largest climb speed, m/s.
    pub max_climb_m_s: f64,
    /// The largest descent speed, m/s.
    pub max_descent_m_s: f64,
}

/// The velocity, world axes, that drives `position_w` toward `setpoint_w`, with
/// `feedforward_w` added, Eq. (MRC-7).
#[must_use]
pub fn velocity_for_position(
    gains: &PositionGains,
    setpoint_w: Vec3<World>,
    position_w: Vec3<World>,
    feedforward_w: Vec3<World>,
) -> Vec3<World> {
    let error = setpoint_w - position_w;
    let horizontal = Vec3::<World>::new(
        gains.xy_p * error.x + feedforward_w.x,
        gains.xy_p * error.y + feedforward_w.y,
        0.0,
    );
    let speed = horizontal.norm();
    let kept = if speed > gains.max_speed_xy_m_s {
        horizontal * (gains.max_speed_xy_m_s / speed)
    } else {
        horizontal
    };
    let down = (gains.z_p * error.z + feedforward_w.z)
        .min(gains.max_descent_m_s)
        .max(-gains.max_climb_m_s);
    Vec3::new(kept.x, kept.y, down)
}
