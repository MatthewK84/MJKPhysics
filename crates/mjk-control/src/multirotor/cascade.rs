//! The cascade, PX4's multicopter structure: position → velocity → thrust vector and attitude →
//! body rates → moment, each loop at its own rate.

use mjk_dynamics::RigidBodyState;
use mjk_math::{Body, EulerAngles, Mat3, Rotation, Vec3, World};

use super::attitude::{AttitudeGains, attitude_for_thrust, attitude_rates};
use super::flat::FlatOutput;
use super::gains::Gains;
use super::modes::Setpoint;
use super::position::{PositionGains, velocity_for_position};
use super::rate::RateLoop;
use super::velocity::{MIN_THRUST_FRACTION, ThrustLimits, VelocityLoop};
use crate::allocation::Wrench;

/// What the cascade needs to know of the vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleLimits {
    /// Mass, kg.
    pub mass_kg: f64,
    /// Inertia about the center of mass, body axes, kg·m².
    pub inertia_kg_m2: Mat3<Body>,
    /// The most thrust the rotors give together now, N.
    pub max_thrust_n: f64,
    /// Gravity, m/s², down.
    pub gravity_m_s2: f64,
}

/// What the allocator could not give on its last call: the loops behind it hold their
/// integrals.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Feedback {
    /// Roll and pitch were scaled down.
    pub roll_pitch_cut: bool,
    /// Yaw was scaled down.
    pub yaw_cut: bool,
    /// The collective thrust was moved.
    pub thrust_cut: bool,
}

/// How the collective thrust is set.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Thrust {
    /// Fixed, N.
    Fixed(f64),
    /// From a specific force, world axes, m/s², projected on the body's thrust axis.
    Vector(Vec3<World>),
}

/// What the velocity loop is asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Wanted {
    /// Velocity, world axes, m/s.
    velocity_w: Vec3<World>,
    /// Acceleration fed forward, world axes, m/s².
    acceleration_w: Vec3<World>,
    /// Heading, rad.
    yaw_rad: f64,
}

/// The cascaded multirotor controller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cascade {
    gains: Gains,
    rate: RateLoop,
    velocity: VelocityLoop,
    attitude_setpoint: Option<Rotation<World, Body>>,
    yaw_rate_ff_rad_s: f64,
    rate_setpoint: Vec3<Body>,
    thrust: Thrust,
}

impl Cascade {
    /// A cascade with `gains`, at rest: no rate asked for and no thrust.
    #[must_use]
    pub const fn new(gains: Gains) -> Self {
        Self {
            gains,
            rate: RateLoop::new(),
            velocity: VelocityLoop::new(),
            attitude_setpoint: None,
            yaw_rate_ff_rad_s: 0.0,
            rate_setpoint: Vec3::new(0.0, 0.0, 0.0),
            thrust: Thrust::Fixed(0.0),
        }
    }

    /// The gains.
    #[must_use]
    pub const fn gains(&self) -> &Gains {
        &self.gains
    }

    /// The attitude the attitude loop holds, if the mode has one.
    #[must_use]
    pub const fn attitude_setpoint(&self) -> Option<Rotation<World, Body>> {
        self.attitude_setpoint
    }

    /// The body rates the rate loop holds, rad/s.
    #[must_use]
    pub const fn rate_setpoint(&self) -> Vec3<Body> {
        self.rate_setpoint
    }

    /// The rate loops' integral terms, rad/s².
    #[must_use]
    pub fn rate_integrals(&self) -> [f64; 3] {
        self.rate.integrals()
    }

    /// The velocity loops' integral terms, m/s².
    #[must_use]
    pub fn velocity_integrals(&self) -> [f64; 3] {
        self.velocity.integrals()
    }

    /// The outer loops for `setpoint` with the vehicle in `state`, every `dt_s`: the position
    /// and velocity loops, and the attitude and thrust they ask for, Eqs. (MRC-5) to (MRC-7).
    pub fn outer(
        &mut self,
        setpoint: &Setpoint,
        state: &RigidBodyState,
        limits: &VehicleLimits,
        dt_s: f64,
        feedback: Feedback,
    ) {
        match *setpoint {
            Setpoint::Acro {
                rates_rad_s,
                thrust_n,
            } => {
                self.attitude_setpoint = None;
                self.rate_setpoint = rates_rad_s;
                self.thrust = Thrust::Fixed(thrust_n);
            }
            Setpoint::Angle {
                roll_rad,
                pitch_rad,
                yaw_rate_rad_s,
                thrust_n,
            } => {
                self.level(state, roll_rad, pitch_rad, yaw_rate_rad_s);
                self.thrust = Thrust::Fixed(thrust_n);
            }
            Setpoint::AltitudeHold {
                roll_rad,
                pitch_rad,
                yaw_rate_rad_s,
                climb_m_s,
            } => {
                self.level(state, roll_rad, pitch_rad, yaw_rate_rad_s);
                self.hold_altitude(state, limits, climb_m_s, dt_s, feedback);
            }
            Setpoint::Velocity {
                velocity_m_s,
                yaw_rad,
            } => {
                let wanted = Wanted {
                    velocity_w: velocity_m_s,
                    acceleration_w: Vec3::zero(),
                    yaw_rad,
                };
                self.fly_velocity(state, limits, &wanted, dt_s, feedback);
            }
            Setpoint::Position {
                position_m,
                yaw_rad,
            } => {
                let reference = FlatOutput::hold(position_m, yaw_rad);
                self.fly_track(&reference, state, limits, dt_s, feedback);
            }
            Setpoint::Track(reference) => {
                self.fly_track(&reference, state, limits, dt_s, feedback);
            }
        }
    }

    /// The position loop toward `reference`, with its velocity and acceleration fed forward, as
    /// PX4 does, Eq. (MRC-7).
    fn fly_track(
        &mut self,
        reference: &FlatOutput,
        state: &RigidBodyState,
        limits: &VehicleLimits,
        dt_s: f64,
        feedback: Feedback,
    ) {
        let velocity_w = velocity_for_position(
            &self.position_gains(),
            reference.position_m,
            state.position_m,
            reference.velocity_m_s,
        );
        let wanted = Wanted {
            velocity_w,
            acceleration_w: reference.acceleration_m_s2,
            yaw_rad: reference.yaw_rad,
        };
        self.fly_velocity(state, limits, &wanted, dt_s, feedback);
    }

    /// The position loop's gains.
    const fn position_gains(&self) -> PositionGains {
        PositionGains {
            xy_p: self.gains.position_xy_p,
            z_p: self.gains.position_z_p,
            max_speed_xy_m_s: self.gains.max_speed_xy_m_s,
            max_climb_m_s: self.gains.max_climb_m_s,
            max_descent_m_s: self.gains.max_descent_m_s,
        }
    }

    /// The attitude loop, Eq. (MRC-4): the body rates toward the attitude setpoint, if the
    /// mode has one.
    pub fn attitude(&mut self, state: &RigidBodyState) {
        let Some(setpoint) = self.attitude_setpoint else {
            return;
        };
        let gains = AttitudeGains {
            tilt_p: self.gains.tilt_p,
            yaw_p: self.gains.yaw_p,
            max_tilt_rate_rad_s: self.gains.max_tilt_rate_rad_s,
            max_yaw_rate_rad_s: self.gains.max_yaw_rate_rad_s,
        };
        self.rate_setpoint = attitude_rates(&gains, state.q_wb, setpoint, self.yaw_rate_ff_rad_s);
    }

    /// The rate loop, every `dt_s`: the wrench for the allocator, Eqs. (MRC-2) and (MRC-8).
    pub fn rate(
        &mut self,
        state: &RigidBodyState,
        limits: &VehicleLimits,
        dt_s: f64,
        feedback: Feedback,
    ) -> Wrench {
        let hold = [
            feedback.roll_pitch_cut,
            feedback.roll_pitch_cut,
            feedback.yaw_cut,
        ];
        let moment_b = self.rate.update(
            &self.gains.rate,
            self.rate_setpoint,
            state.omega_rad_s,
            limits.inertia_kg_m2,
            dt_s,
            hold,
        );
        let wanted = match self.thrust {
            Thrust::Fixed(thrust_n) => thrust_n,
            Thrust::Vector(force_w) => {
                // Eq. (MRC-8): the part of the thrust vector along the body's thrust axis.
                let up_w = state.q_wb.rotate(Vec3::<Body>::new(0.0, 0.0, -1.0));
                limits.mass_kg * force_w.dot(up_w)
            }
        };
        Wrench {
            thrust_n: wanted.min(limits.max_thrust_n).max(0.0),
            moment_b,
        }
    }

    /// Angle mode's attitude: `roll_rad` and `pitch_rad` at the present heading, turning at
    /// `yaw_rate_rad_s`.
    fn level(
        &mut self,
        state: &RigidBodyState,
        roll_rad: f64,
        pitch_rad: f64,
        yaw_rate_rad_s: f64,
    ) {
        let heading = state.q_wb.to_euler().yaw_rad;
        self.attitude_setpoint = Some(Rotation::from_euler(EulerAngles {
            yaw_rad: heading,
            pitch_rad,
            roll_rad,
        }));
        self.yaw_rate_ff_rad_s = yaw_rate_rad_s;
    }

    /// Altitude hold's thrust: the vertical velocity loop toward `climb_m_s`, its acceleration
    /// divided by the cosine of the tilt so the vertical part is what it asks for.
    fn hold_altitude(
        &mut self,
        state: &RigidBodyState,
        limits: &VehicleLimits,
        climb_m_s: f64,
        dt_s: f64,
        feedback: Feedback,
    ) {
        let down = self.velocity.update_vertical(
            &self.gains.velocity_z,
            -climb_m_s,
            state.velocity_m_s.z,
            dt_s,
            feedback.thrust_cut,
        );
        let up_w = state.q_wb.rotate(Vec3::<Body>::new(0.0, 0.0, -1.0));
        let cos_tilt = (-up_w.z).max(0.1);
        let wanted = limits.mass_kg * (limits.gravity_m_s2 - down) / cos_tilt;
        let most = limits.max_thrust_n.max(0.0);
        let thrust_n = wanted.min(most).max(MIN_THRUST_FRACTION * most);
        self.velocity
            .set_vertical_limited(thrust_n.to_bits() != wanted.to_bits());
        self.thrust = Thrust::Fixed(thrust_n);
    }

    /// The velocity loop toward `wanted`, and the attitude and thrust it asks for, Eqs.
    /// (MRC-5) and (MRC-6). A thrust with no attitude to give it keeps the last attitude
    /// setpoint.
    fn fly_velocity(
        &mut self,
        state: &RigidBodyState,
        limits: &VehicleLimits,
        wanted: &Wanted,
        dt_s: f64,
        feedback: Feedback,
    ) {
        let thrust_limits = ThrustLimits {
            mass_kg: limits.mass_kg,
            max_thrust_n: limits.max_thrust_n,
            max_tilt_rad: self.gains.max_tilt_rad,
            gravity_m_s2: limits.gravity_m_s2,
        };
        let thrust = self.velocity.update(
            (&self.gains.velocity_xy, &self.gains.velocity_z),
            wanted.velocity_w,
            state.velocity_m_s,
            wanted.acceleration_w,
            dt_s,
            &thrust_limits,
            feedback.thrust_cut,
        );
        if let Some(attitude) = attitude_for_thrust(thrust.specific_force_w, wanted.yaw_rad) {
            self.attitude_setpoint = Some(attitude);
        }
        self.yaw_rate_ff_rad_s = 0.0;
        self.thrust = Thrust::Vector(thrust.specific_force_w);
    }
}
