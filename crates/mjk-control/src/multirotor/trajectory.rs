//! A closed-form figure-eight, Eq. (MRC-13), with its derivatives up to snap, for tracking
//! tests. Polynomial segments and scenario files arrive with
//! [#28](https://github.com/MatthewK84/MJKPhysics/issues/28).

use mjk_math::{Vec3, World};

use super::flat::FlatOutput;

/// A level lemniscate of Gerono about `center_m`: `x = A sin ωt` north, `y = B sin 2ωt` east,
/// at constant height and heading, Eq. (MRC-13). It starts at the center heading north-east.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FigureEight {
    /// The crossing point, world axes, m.
    pub center_m: Vec3<World>,
    /// `A`, half the length, north, m.
    pub half_length_m: f64,
    /// `B`, half the width, east, m.
    pub half_width_m: f64,
    /// One lap, s.
    pub period_s: f64,
    /// The heading held, rad.
    pub yaw_rad: f64,
}

impl FigureEight {
    /// The flat outputs `time_s` after the start.
    #[must_use]
    pub fn sample(&self, time_s: f64) -> FlatOutput {
        let omega = core::f64::consts::TAU / self.period_s;
        let north = harmonic(self.half_length_m, omega, time_s);
        let east = harmonic(self.half_width_m, 2.0 * omega, time_s);
        let at = |order: usize| {
            Vec3::<World>::new(
                north.get(order).copied().unwrap_or(0.0),
                east.get(order).copied().unwrap_or(0.0),
                0.0,
            )
        };
        FlatOutput {
            position_m: self.center_m + at(0),
            velocity_m_s: at(1),
            acceleration_m_s2: at(2),
            jerk_m_s3: at(3),
            snap_m_s4: at(4),
            yaw_rad: self.yaw_rad,
            yaw_rate_rad_s: 0.0,
            yaw_acceleration_rad_s2: 0.0,
        }
    }
}

/// `a sin ωt` and its first four derivatives.
fn harmonic(amplitude: f64, omega: f64, time_s: f64) -> [f64; 5] {
    let (sin, cos) = (libm::sin(omega * time_s), libm::cos(omega * time_s));
    let a1 = amplitude * omega;
    let a2 = a1 * omega;
    let a3 = a2 * omega;
    let a4 = a3 * omega;
    [amplitude * sin, a1 * cos, -a2 * sin, -a3 * cos, a4 * sin]
}
