//! Tilt-prioritized attitude control, Eqs. (MRC-3) and (MRC-4): the attitude error is split into
//! the tilt that turns the thrust axis and the turn about it, and the tilt is corrected first
//! (Brescianini, Hehn and D'Andrea).

use mjk_math::{Body, Quat, Rotation, Vec3, World};

/// The attitude loop's gains.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeGains {
    /// Body rate per radian of tilt error, 1/s.
    pub tilt_p: f64,
    /// Body rate per radian of yaw error, 1/s.
    pub yaw_p: f64,
    /// The largest roll and pitch rate, rad/s.
    pub max_tilt_rate_rad_s: f64,
    /// The largest yaw rate, rad/s.
    pub max_yaw_rate_rad_s: f64,
}

/// The error quaternion's split, Eq. (MRC-3): `(w, x, y, z) = q_tilt ⊗ q_yaw` with
/// `q_tilt = (n, b, c, 0)` and `q_yaw = (w/n, 0, 0, z/n)`, `n = √(w² + z²)`. Returns `(b, c, z/n)`.
/// For a half-turn tilt, `w = z = 0`, the yaw part is taken as none.
#[must_use]
pub fn split_error(error: Quat) -> (f64, f64, f64) {
    let Quat { w, x, y, z } = error;
    let norm = libm::hypot(w, z);
    if norm.is_nan() || norm <= 0.0 {
        return (x, y, 0.0);
    }
    ((x * w - y * z) / norm, (y * w + x * z) / norm, z / norm)
}

/// The body rates that turn `current` toward `setpoint`, tilt first, plus `yaw_rate_rad_s` fed
/// forward, Eq. (MRC-4).
#[must_use]
pub fn attitude_rates(
    gains: &AttitudeGains,
    current: Rotation<World, Body>,
    setpoint: Rotation<World, Body>,
    yaw_rate_rad_s: f64,
) -> Vec3<Body> {
    let error = (current.inverse() * setpoint).unit_quat().quat();
    // The shorter way round: q and −q are the same rotation.
    let sign = if error.w < 0.0 { -1.0 } else { 1.0 };
    let (roll, pitch, yaw) = split_error(error * sign);
    let tilt = Vec3::<Body>::new(2.0 * gains.tilt_p * roll, 2.0 * gains.tilt_p * pitch, 0.0);
    let tilt_norm = tilt.norm();
    let limited = if tilt_norm > gains.max_tilt_rate_rad_s {
        tilt * (gains.max_tilt_rate_rad_s / tilt_norm)
    } else {
        tilt
    };
    let limit = gains.max_yaw_rate_rad_s;
    let yaw_rate = (2.0 * gains.yaw_p * yaw + yaw_rate_rad_s)
        .min(limit)
        .max(-limit);
    Vec3::new(limited.x, limited.y, yaw_rate)
}

/// The attitude whose thrust axis, body `−z`, points along `thrust_w` and whose nose points as
/// near heading `yaw_rad` as that allows, Eq. (MRC-6); `None` for a thrust that is zero or not
/// finite, or that lies along the heading's right.
#[must_use]
pub fn attitude_for_thrust(thrust_w: Vec3<World>, yaw_rad: f64) -> Option<Rotation<World, Body>> {
    let down = (-thrust_w).normalized()?;
    let right = Vec3::<World>::new(-libm::sin(yaw_rad), libm::cos(yaw_rad), 0.0);
    let x = right.cross(down).normalized()?;
    let y = down.cross(x);
    Rotation::from_matrix([[x.x, y.x, down.x], [x.y, y.y, down.y], [x.z, y.z, down.z]])
}
