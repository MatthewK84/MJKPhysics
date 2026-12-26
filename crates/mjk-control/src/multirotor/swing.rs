//! Damping the swing of a load slung under a multirotor
//! ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)), Eqs. (MRC-18) and (MRC-19): the
//! setpoint drifts after the load, which takes energy out of the swing. Either controller then flies the
//! drifting setpoint as it would any other.

use mjk_math::{Vec3, World};

use super::flat::FlatOutput;
use super::modes::Setpoint;

/// A load on a taut rope.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlungLoad {
    /// From the vehicle's end of the rope to the load's center of mass, world axes, m.
    pub offset_w: Vec3<World>,
    /// Its velocity, world axes, m/s.
    pub velocity_w: Vec3<World>,
    /// Its velocity less the vehicle's, world axes, m/s.
    pub swinging_w: Vec3<World>,
    /// The length of `offset_w` when it hangs, m.
    pub length_m: f64,
}

/// The horizontal part of `own`.
const fn level(own: Vec3<World>) -> Vec3<World> {
    Vec3::new(own.x, own.y, 0.0)
}

/// `setpoint` with the drift that gives the swing of `load` the damping ratio `ratio`, Eqs. (MRC-18)
/// and (MRC-19). One that names neither a position nor a velocity has nothing to drift, and stays as it
/// is.
#[must_use]
pub fn damp_swing(setpoint: Setpoint, ratio: f64, load: &SlungLoad, gravity_m_s2: f64) -> Setpoint {
    let slowness_s2 = load.length_m / gravity_m_s2;
    let gain_1_s = 2.0 * ratio / slowness_s2.sqrt();
    let point = match setpoint {
        Setpoint::Velocity {
            velocity_m_s,
            yaw_rad,
        } => {
            return Setpoint::Velocity {
                velocity_m_s: velocity_m_s + level(load.offset_w) * gain_1_s,
                yaw_rad,
            };
        }
        Setpoint::Position {
            position_m,
            yaw_rad,
        } => FlatOutput::hold(position_m, yaw_rad),
        Setpoint::Track(point) => point,
        Setpoint::Acro { .. } | Setpoint::Angle { .. } | Setpoint::AltitudeHold { .. } => {
            return setpoint;
        }
    };
    // How the load moves beside one that follows the setpoint without swinging.
    let ahead = (point.velocity_m_s - load.velocity_w) * slowness_s2;
    let offset = load.offset_w + point.acceleration_m_s2 * slowness_s2;
    let swinging = load.swinging_w + point.jerk_m_s3 * slowness_s2;
    Setpoint::Track(FlatOutput {
        position_m: point.position_m + level(ahead) * gain_1_s,
        velocity_m_s: point.velocity_m_s + level(offset) * gain_1_s,
        acceleration_m_s2: point.acceleration_m_s2 + level(swinging) * gain_1_s,
        ..point
    })
}
