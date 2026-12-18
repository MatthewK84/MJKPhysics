//! The body-rate loop, Eq. (MRC-2): a PID per axis gives an angular acceleration, which the
//! airframe's inertia turns into a moment, with the gyroscopic term `ω × Jω` fed forward.

use mjk_math::{Body, Mat3, Vec3};

use super::pid::{Pid, PidGains};

/// The three rate loops' memory.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RateLoop {
    axes: [Pid; 3],
}

impl RateLoop {
    /// At rest: no integral and no history.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            axes: [Pid::new(); 3],
        }
    }

    /// The integral terms, roll, pitch and yaw, rad/s².
    #[must_use]
    pub fn integrals(&self) -> [f64; 3] {
        self.axes.map(|axis| axis.integral())
    }

    /// The moment, body axes, N·m, that drives the body rates `omega` toward `setpoint` for a
    /// body of inertia `inertia`, Eq. (MRC-2). Each axis in `hold` keeps its integral.
    pub fn update(
        &mut self,
        gains: &[PidGains; 3],
        setpoint: Vec3<Body>,
        omega: Vec3<Body>,
        inertia: Mat3<Body>,
        dt_s: f64,
        hold: [bool; 3],
    ) -> Vec3<Body> {
        let wanted = setpoint.to_array();
        let measured = omega.to_array();
        let mut acceleration = [0.0; 3];
        let axes = acceleration
            .iter_mut()
            .zip(&mut self.axes)
            .zip(gains)
            .zip(wanted.into_iter().zip(measured))
            .zip(hold);
        for ((((out, pid), axis_gains), (axis_wanted, axis_measured)), axis_hold) in axes {
            *out = pid.update(axis_gains, axis_wanted, axis_measured, dt_s, axis_hold);
        }
        inertia * Vec3::from_array(acceleration) + omega.cross(inertia * omega)
    }
}
