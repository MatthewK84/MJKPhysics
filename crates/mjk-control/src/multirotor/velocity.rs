//! The velocity loop and the thrust vector, Eq. (MRC-5): a PID per world axis gives an
//! acceleration; less gravity, it is the specific force the rotors must give, held within the
//! thrust available and the largest tilt, with the vertical part kept first.

use mjk_math::{Vec3, World};

use super::pid::{Pid, PidGains};

/// The least thrust the velocity loop asks for, as a fraction of the most: the rotors keep
/// turning and the attitude stays controlled.
pub const MIN_THRUST_FRACTION: f64 = 0.05;

/// What bounds the thrust vector.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThrustLimits {
    /// The vehicle's mass, kg.
    pub mass_kg: f64,
    /// The most thrust the rotors give together, N.
    pub max_thrust_n: f64,
    /// The largest tilt of the thrust from the vertical, rad.
    pub max_tilt_rad: f64,
    /// Gravity, m/s², down.
    pub gravity_m_s2: f64,
}

/// The specific force the rotors must give, and what limited it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThrustVector {
    /// Thrust over mass, world axes, m/s²; it points up for a hover.
    pub specific_force_w: Vec3<World>,
    /// The horizontal part was cut to the largest tilt or to the thrust left.
    pub tilt_limited: bool,
    /// The vertical part was cut to the thrust available.
    pub thrust_limited: bool,
}

/// The specific force for acceleration `acceleration_w`, Eq. (MRC-5): `f = a − g`, its upward
/// part held between [`MIN_THRUST_FRACTION`] of the most thrust and the most, then its
/// horizontal part held within the largest tilt and the thrust that is left.
#[must_use]
pub fn thrust_vector(acceleration_w: Vec3<World>, limits: &ThrustLimits) -> ThrustVector {
    let max_f = (limits.max_thrust_n / limits.mass_kg).max(0.0);
    let wanted_up = limits.gravity_m_s2 - acceleration_w.z;
    let up = wanted_up.min(max_f).max(MIN_THRUST_FRACTION * max_f);
    let horizontal = Vec3::<World>::new(acceleration_w.x, acceleration_w.y, 0.0);
    let by_tilt = up * libm::tan(limits.max_tilt_rad);
    let by_thrust = (max_f * max_f - up * up).max(0.0).sqrt();
    let most = by_tilt.min(by_thrust);
    let length = horizontal.norm();
    let tilt_limited = length > most;
    let kept = if tilt_limited {
        horizontal * (most / length)
    } else {
        horizontal
    };
    ThrustVector {
        specific_force_w: Vec3::new(kept.x, kept.y, -up),
        tilt_limited,
        thrust_limited: up.to_bits() != wanted_up.to_bits(),
    }
}

/// The three velocity loops' memory, and which of them to hold on the next step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VelocityLoop {
    axes: [Pid; 3],
    hold: [bool; 3],
}

impl VelocityLoop {
    /// At rest: no integral, no history and nothing held.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            axes: [Pid::new(); 3],
            hold: [false; 3],
        }
    }

    /// The integral terms, north, east and down, m/s².
    #[must_use]
    pub fn integrals(&self) -> [f64; 3] {
        self.axes.map(|axis| axis.integral())
    }

    /// The thrust vector that drives `velocity_w` toward `setpoint_w`, with `feedforward_w`
    /// added to the acceleration, Eq. (MRC-5). An axis whose output was cut on the last step
    /// keeps its integral, as does the vertical axis when `hold_vertical` says the allocator
    /// could not give the thrust asked for.
    #[expect(
        clippy::too_many_arguments,
        reason = "one loop's inputs, each used once"
    )]
    pub fn update(
        &mut self,
        gains: (&PidGains, &PidGains),
        setpoint_w: Vec3<World>,
        velocity_w: Vec3<World>,
        feedforward_w: Vec3<World>,
        dt_s: f64,
        limits: &ThrustLimits,
        hold_vertical: bool,
    ) -> ThrustVector {
        let (xy, z) = gains;
        let [hold_x, hold_y, hold_z] = self.hold;
        let holds = [hold_x, hold_y, hold_z || hold_vertical];
        let per_axis = [xy, xy, z];
        let wanted = setpoint_w.to_array();
        let measured = velocity_w.to_array();
        let mut acceleration = feedforward_w.to_array();
        let axes = acceleration
            .iter_mut()
            .zip(&mut self.axes)
            .zip(per_axis)
            .zip(wanted.into_iter().zip(measured))
            .zip(holds);
        for ((((out, pid), axis_gains), (axis_wanted, axis_measured)), axis_hold) in axes {
            *out += pid.update(axis_gains, axis_wanted, axis_measured, dt_s, axis_hold);
        }
        let thrust = thrust_vector(Vec3::from_array(acceleration), limits);
        self.hold = [
            thrust.tilt_limited,
            thrust.tilt_limited,
            thrust.thrust_limited,
        ];
        thrust
    }

    /// The vertical loop alone, for altitude hold: the acceleration down, m/s², that drives
    /// `velocity_z` toward `setpoint_z`.
    pub fn update_vertical(
        &mut self,
        gains: &PidGains,
        setpoint_z: f64,
        velocity_z: f64,
        dt_s: f64,
        hold: bool,
    ) -> f64 {
        let [_, _, previous] = self.hold;
        let [_, _, axis] = &mut self.axes;
        axis.update(gains, setpoint_z, velocity_z, dt_s, hold || previous)
    }

    /// Holds the vertical integral on the next step when `limited`.
    pub fn set_vertical_limited(&mut self, limited: bool) {
        let [_, _, hold] = &mut self.hold;
        *hold = limited;
    }
}
