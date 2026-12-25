//! The rates of a fixed-wing aircraft's state in body axes
//! ([#47](https://github.com/MatthewK84/MJKPhysics/issues/47)), Eq. (TRIM-1): the ones that are
//! zero in steady flight, turning or not.

use libm::{cos, sin, tan};
use mjk_dynamics::System;
use mjk_math::{Body, Vec3};

use crate::flight::fixed_wing::{FixedWingPlant, FixedWingState};

/// The rates of a fixed-wing aircraft's state, in body axes and Euler angles.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyRates {
    /// Of the velocity's body components, m/s².
    pub velocity_m_s2: Vec3<Body>,
    /// Of the body rates, rad/s².
    pub omega_rad_s2: Vec3<Body>,
    /// Of roll, rad/s.
    pub roll_rad_s: f64,
    /// Of pitch, rad/s.
    pub pitch_rad_s: f64,
    /// Of heading, rad/s: the turn, which is not zero in a steady one.
    pub yaw_rad_s: f64,
    /// Of the height above the ground, m/s: the climb, which is not zero in a steady one.
    pub climb_m_s: f64,
    /// Of the propeller's speed, rad/s²; zero where the speed is always steady.
    pub propeller_rad_s2: f64,
    /// The largest rate of a servo, rad/s or rad/s².
    pub servo: f64,
}

impl BodyRates {
    /// The largest of the rates that vanish in steady flight: all but heading's and height's.
    /// Infinite if one is not a number.
    #[must_use]
    pub fn largest(&self) -> f64 {
        let vectors = [self.velocity_m_s2, self.omega_rad_s2].map(Vec3::to_array);
        let scalars = [
            self.roll_rad_s,
            self.pitch_rad_s,
            self.propeller_rad_s2,
            self.servo,
        ];
        let all = vectors.iter().flatten().chain(&scalars);
        all.fold(0.0, |most, rate| {
            let size = if rate.is_nan() {
                f64::INFINITY
            } else {
                rate.abs()
            };
            size.max(most)
        })
    }
}

/// The rates in state `y`, Eq. (TRIM-1); none if a model refuses it.
#[must_use]
pub fn body_rates(plant: &FixedWingPlant, y: &FixedWingState) -> Option<BodyRates> {
    let state = y.body.to_state()?;
    let rate = plant.rate(0.0, y);
    let into_body = state.q_wb.inverse();
    let omega = state.omega_rad_s;
    let velocity_b = into_body.rotate(state.velocity_m_s);
    let angles = state.q_wb.to_euler();
    let (sin_roll, cos_roll) = (sin(angles.roll_rad), cos(angles.roll_rad));
    let turning = omega.y * sin_roll + omega.z * cos_roll;
    let servos = rate.servos.0.iter();
    Some(BodyRates {
        velocity_m_s2: into_body.rotate(rate.body.velocity) - omega.cross(velocity_b),
        omega_rad_s2: rate.body.angular_velocity,
        roll_rad_s: omega.x + turning * tan(angles.pitch_rad),
        pitch_rad_s: omega.y * cos_roll - omega.z * sin_roll,
        yaw_rad_s: turning / cos(angles.pitch_rad),
        climb_m_s: -rate.body.position.z,
        propeller_rad_s2: rate
            .power
            .speeds
            .iter()
            .map(|speed| speed.speed_rad_s)
            .sum(),
        servo: servos.fold(0.0, |most, servo| {
            servo.angle_rad.abs().max(servo.rate_rad_s.abs()).max(most)
        }),
    })
}
