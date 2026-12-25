//! The roll, pitch and yaw loops, Eqs. (FWC-1) to (FWC-6).

use libm::{cos, sin, tan};
use mjk_math::{Body, Vec3};

use crate::multirotor::{Pid, PidGains};

/// What the controller reads of the aircraft.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WingState {
    /// Roll, positive right wing down, rad.
    pub roll_rad: f64,
    /// Pitch, positive nose up, rad.
    pub pitch_rad: f64,
    /// Body rates, rad/s.
    pub omega_b: Vec3<Body>,
    /// Airspeed, m/s.
    pub airspeed_m_s: f64,
    /// Angle of attack, rad.
    pub alpha_rad: f64,
    /// Sideslip, positive with the wind from the right, rad.
    pub beta_rad: f64,
}

/// Deflections, with the signs of the conventions, and throttle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WingControls {
    /// Elevator, positive trailing edge down, rad.
    pub elevator_rad: f64,
    /// Aileron, positive to roll right, rad.
    pub aileron_rad: f64,
    /// Rudder, positive trailing edge left, rad.
    pub rudder_rad: f64,
    /// Throttle, from 0 to 1.
    pub throttle: f64,
}

/// The attitude to hold.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AttitudeDemand {
    /// Roll, rad.
    pub roll_rad: f64,
    /// Pitch, rad.
    pub pitch_rad: f64,
    /// Sideslip, rad; an aircraft without a rudder cannot hold one.
    pub sideslip_rad: f64,
    /// Rudder on top of the yaw loop's, rad.
    pub rudder_rad: f64,
    /// Throttle, from 0 to 1.
    pub throttle: f64,
}

/// An angle's loop around a rate's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisGains {
    /// Rate asked for per radian of the angle's error, 1/s.
    pub angle_p: f64,
    /// Deflection per rad/s at the design airspeed; signed, as the surface's effect is.
    pub rate: PidGains,
    /// The largest rate the angle's loop asks for, rad/s.
    pub max_rate_rad_s: f64,
}

/// The yaw loop of an aircraft with a rudder.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct YawGains {
    /// Yaw rate asked for per radian of sideslip, 1/s.
    pub sideslip_p: f64,
    /// Rudder per rad/s at the design airspeed; signed, as the rudder's effect is.
    pub rate: PidGains,
}

/// The envelope the controller keeps to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WingLimits {
    /// The steepest bank asked for, rad.
    pub max_bank_rad: f64,
    /// The highest pitch asked for, rad.
    pub max_pitch_rad: f64,
    /// The lowest pitch asked for, rad.
    pub min_pitch_rad: f64,
    /// The angle of attack at which the pitch loop asks for no more, rad.
    pub max_alpha_rad: f64,
}

/// Every gain of the inner loops.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WingGains {
    /// The airspeed the gains are for, m/s.
    pub airspeed_m_s: f64,
    /// The controls that trim the aircraft there.
    pub trim: WingControls,
    /// The pitch that trims it, rad.
    pub trim_pitch_rad: f64,
    /// Roll, with the aileron.
    pub roll: AxisGains,
    /// Pitch, with the elevator.
    pub pitch: AxisGains,
    /// Yaw, with the rudder, if there is one.
    pub yaw: Option<YawGains>,
    /// The envelope.
    pub limits: WingLimits,
    /// Gravity, m/s².
    pub gravity_m_s2: f64,
}

/// Which controls the surfaces could not give in full on the last step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WingFeedback {
    /// The elevator.
    pub elevator_cut: bool,
    /// The aileron.
    pub aileron_cut: bool,
    /// The rudder.
    pub rudder_cut: bool,
}

/// The loops with their memory.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InnerLoops {
    gains: WingGains,
    roll: Pid,
    pitch: Pid,
    yaw: Pid,
    rate_setpoint: Vec3<Body>,
}

/// The slowest airspeed the deflections are scaled for, as a part of the design airspeed.
const SLOWEST: f64 = 0.5;

/// One rate loop's deflection, Eq. (FWC-5): feedforward as `scale`, feedback as its square.
fn deflection(
    pid: &mut Pid,
    gains: &PidGains,
    (wanted, found): (f64, f64),
    (scale, dt_s): (f64, f64),
    hold: bool,
) -> f64 {
    let feedback = PidGains { ff: 0.0, ..*gains };
    let correction = pid.update(&feedback, wanted, found, dt_s, hold);
    scale * gains.ff * wanted + scale * scale * correction
}

impl InnerLoops {
    /// The loops at rest.
    #[must_use]
    pub const fn new(gains: WingGains) -> Self {
        Self {
            gains,
            roll: Pid::new(),
            pitch: Pid::new(),
            yaw: Pid::new(),
            rate_setpoint: Vec3::zero(),
        }
    }

    /// The gains.
    #[must_use]
    pub const fn gains(&self) -> &WingGains {
        &self.gains
    }

    /// The body rates last asked for, rad/s.
    #[must_use]
    pub const fn rate_setpoint(&self) -> Vec3<Body> {
        self.rate_setpoint
    }

    /// The body rates that bring the aircraft to `demand`, Eqs. (FWC-1) to (FWC-4).
    fn rates_for(&self, demand: &AttitudeDemand, state: &WingState) -> Vec3<Body> {
        let WingGains {
            roll,
            pitch,
            yaw,
            limits,
            ..
        } = &self.gains;
        let bank = demand
            .roll_rad
            .clamp(-limits.max_bank_rad, limits.max_bank_rad);
        let nose = demand
            .pitch_rad
            .clamp(limits.min_pitch_rad, limits.max_pitch_rad);
        let limited = |gains: &AxisGains, error: f64| {
            (gains.angle_p * error).clamp(-gains.max_rate_rad_s, gains.max_rate_rad_s)
        };
        let roll_rate = limited(roll, bank - state.roll_rad);
        let below_stall = pitch.angle_p * (limits.max_alpha_rad - state.alpha_rad);
        let pitch_rate = limited(pitch, nose - state.pitch_rad).min(below_stall);
        // Eq. (FWC-3): the heading rate of a coordinated turn at the present bank.
        let held = state
            .roll_rad
            .clamp(-limits.max_bank_rad, limits.max_bank_rad);
        let turn = self.gains.gravity_m_s2 * tan(held) / self.airspeed(state);
        let slip = yaw.map_or(0.0, |gains| {
            gains.sideslip_p * (state.beta_rad - demand.sideslip_rad)
        });
        let (sin_roll, cos_roll) = (sin(state.roll_rad), cos(state.roll_rad));
        let level = turn * cos(state.pitch_rad);
        Vec3::new(
            roll_rate - turn * sin(state.pitch_rad),
            pitch_rate * cos_roll + level * sin_roll,
            level * cos_roll - pitch_rate * sin_roll + slip,
        )
    }

    /// The airspeed, no slower than the slowest the loops work for, Eq. (FWC-6), m/s.
    fn airspeed(&self, state: &WingState) -> f64 {
        state.airspeed_m_s.max(SLOWEST * self.gains.airspeed_m_s)
    }

    /// The controls that bring the aircraft to `demand` after `dt_s`, Eqs. (FWC-1) to (FWC-6).
    pub fn update(
        &mut self,
        demand: &AttitudeDemand,
        state: &WingState,
        feedback: WingFeedback,
        dt_s: f64,
    ) -> WingControls {
        let wanted = self.rates_for(demand, state);
        self.rate_setpoint = wanted;
        let gains = &self.gains;
        let by = (gains.airspeed_m_s / self.airspeed(state), dt_s);
        let found = state.omega_b;
        let aileron = deflection(
            &mut self.roll,
            &gains.roll.rate,
            (wanted.x, found.x),
            by,
            feedback.aileron_cut,
        );
        let elevator = deflection(
            &mut self.pitch,
            &gains.pitch.rate,
            (wanted.y, found.y),
            by,
            feedback.elevator_cut,
        );
        let rudder = gains.yaw.map_or(0.0, |yaw| {
            let rates = (wanted.z, found.z);
            deflection(&mut self.yaw, &yaw.rate, rates, by, feedback.rudder_cut)
        });
        WingControls {
            elevator_rad: gains.trim.elevator_rad + elevator,
            aileron_rad: gains.trim.aileron_rad + aileron,
            rudder_rad: gains.trim.rudder_rad + rudder + demand.rudder_rad,
            throttle: demand.throttle.clamp(0.0, 1.0),
        }
    }
}
