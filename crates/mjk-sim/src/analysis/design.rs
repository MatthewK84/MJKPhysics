//! Gains of the inner loops from an aircraft's linear model, Eqs. (FWC-9) to (FWC-11), and of the
//! autopilot from its steady climbs, Eq. (FWC-21).

use mjk_control::fixed_wing::{
    AxisGains, EnergyGains, GuidanceGains, TurnLimits, WingControls, WingGains, WingLimits,
    YawGains,
};
use mjk_control::multirotor::PidGains;
use mjk_core::EngineError;

use super::linear::{LinearModel, StateName, linearize};
use super::trim::{TrimTarget, trim};
use crate::flight::fixed_wing::{ControlInputs, FixedWingPlant};

/// Damping the rate loops add to the airframe's own, 1/s.
pub const ADDED_DAMPING_PER_S: f64 = 8.0;

/// How quickly a rate's lasting error is taken out, 1/s.
pub const INTEGRAL_PER_S: f64 = 3.0;

/// How quickly an angle's error is closed, 1/s.
pub const ANGLE_PER_S: f64 = 4.0;

/// Deflection the integral may hold, rad.
const INTEGRAL_LIMIT_RAD: f64 = 0.2;

/// The weakest effect of a control that counts as one, rad/s² per rad.
const LEAST_EFFECT: f64 = 1e-6;

/// How far short of the stall the pitch loop stops, rad.
const STALL_MARGIN_RAD: f64 = 0.052_359_877_559_829_88;

/// The largest angle of attack asked for where the airframe gives no stall, rad.
const UNKNOWN_STALL_RAD: f64 = 0.261_799_387_799_149_4;

/// Elevator, aileron and rudder, by their columns in the whole linear model.
const ELEVATOR: usize = 0;
const AILERON: usize = 1;
const RUDDER: usize = 2;

/// Looks up the whole linear model by the names of its states.
struct Table<'a>(&'a LinearModel);

impl Table<'_> {
    fn place(&self, name: StateName) -> Option<usize> {
        let mut states = self.0.whole.states.iter();
        states.position(|state| *state == name)
    }

    /// The effect of state `of` on the rate of `on`.
    fn state(&self, on: StateName, of: StateName) -> Option<f64> {
        self.0.whole.a.get(self.place(on)?, self.place(of)?)
    }

    /// The effect of a control on the rate of `on`.
    fn control(&self, on: StateName, control: usize) -> Option<f64> {
        self.0.whole.b.get(self.place(on)?, control)
    }

    /// Aileron per rad/s of steady roll, Eq. (FWC-9).
    fn steady_roll(&self) -> Option<f64> {
        let damping = self.state(StateName::P, StateName::P)?;
        Some(-damping / self.control(StateName::P, AILERON)?)
    }

    /// Elevator per rad/s of steady pitching, once the angle of attack has settled, Eq. (FWC-10).
    fn steady_pitch(&self) -> Option<f64> {
        let (heave, turn) = (StateName::W, StateName::Q);
        let own = self.state(heave, heave)? * self.state(turn, turn)?;
        let across = self.state(heave, turn)? * self.state(turn, heave)?;
        let lifting = self.state(turn, heave)? * self.control(heave, ELEVATOR)?;
        let turning = self.state(heave, heave)? * self.control(turn, ELEVATOR)?;
        Some((own - across) / (lifting - turning))
    }
}

/// A rate loop for a control of this effect, Eq. (FWC-11); none if it has none.
fn rate_loop(effect: f64, feedforward: f64) -> Option<PidGains> {
    let found = (LEAST_EFFECT..f64::INFINITY).contains(&effect.abs()) && feedforward.is_finite();
    found.then(|| PidGains {
        p: ADDED_DAMPING_PER_S / effect,
        i: ADDED_DAMPING_PER_S * INTEGRAL_PER_S / effect,
        d: 0.0,
        ff: feedforward,
        integral_limit: INTEGRAL_LIMIT_RAD,
        d_cutoff_hz: 0.0,
    })
}

/// An angle's loop around `rate`.
fn axis(rate: PidGains, max_rate_deg_s: f64) -> AxisGains {
    AxisGains {
        angle_p: ANGLE_PER_S,
        rate,
        max_rate_rad_s: max_rate_deg_s.to_radians(),
    }
}

/// The envelope of the aircraft: a bank of 45°, a pitch from −20° to 25°, and the stall.
fn limits(plant: &FixedWingPlant) -> WingLimits {
    let stall = plant.aero().coefficients().stall;
    WingLimits {
        max_bank_rad: 45.0_f64.to_radians(),
        max_pitch_rad: 25.0_f64.to_radians(),
        min_pitch_rad: -20.0_f64.to_radians(),
        max_alpha_rad: stall.map_or(UNKNOWN_STALL_RAD, |found| {
            found.angle_rad - STALL_MARGIN_RAD
        }),
    }
}

/// `inputs` as the controller names them.
pub(crate) const fn wing_controls(inputs: &ControlInputs) -> WingControls {
    WingControls {
        elevator_rad: inputs.deflections.elevator_rad,
        aileron_rad: inputs.deflections.aileron_rad,
        rudder_rad: inputs.deflections.rudder_rad,
        throttle: inputs.throttle,
    }
}

/// The three rate loops, the last only for an aircraft with a rudder.
fn rate_loops(model: &LinearModel) -> Option<(PidGains, PidGains, Option<PidGains>)> {
    let table = Table(model);
    let roll = rate_loop(table.control(StateName::P, AILERON)?, table.steady_roll()?)?;
    let pitch = rate_loop(
        table.control(StateName::Q, ELEVATOR)?,
        table.steady_pitch()?,
    )?;
    let yaw = rate_loop(table.control(StateName::R, RUDDER)?, 0.0);
    Some((roll, pitch, yaw))
}

/// The inner loops' gains for `plant` in level flight at `airspeed_m_s`, from its linear model
/// there, Eqs. (FWC-9) to (FWC-11).
///
/// # Errors
///
/// An [`EngineError`] if the aircraft cannot fly level at that airspeed, or if its elevator or
/// ailerons do nothing there.
pub fn design(plant: &FixedWingPlant, airspeed_m_s: f64) -> Result<WingGains, EngineError> {
    let level = trim(
        plant,
        TrimTarget {
            airspeed_m_s,
            climb_rad: 0.0,
            turn_radius_m: None,
        },
    )?;
    let model = linearize(plant, &level)?;
    let Some((roll, pitch, yaw)) = rate_loops(&model) else {
        return Err(EngineError::Numerical {
            sim_time_s: None,
            quantity: "the effect of the elevator or the ailerons",
            value: 0.0,
        });
    };
    Ok(WingGains {
        airspeed_m_s,
        trim: wing_controls(&level.controls),
        trim_pitch_rad: level.attitude.pitch_rad,
        roll: axis(roll, 90.0),
        pitch: axis(pitch, 45.0),
        yaw: yaw.map(|rate| YawGains {
            sideslip_p: ANGLE_PER_S / 2.0,
            rate,
        }),
        limits: limits(plant),
        gravity_m_s2: plant.gravity_m_s2().norm(),
    })
}

/// The slope of the climb the throttle's effect is found from.
const TEST_CLIMB_RAD: f64 = 0.02;

/// The gains of the energy loops for `plant` at `airspeed_m_s`, from its level flight and a slight
/// descent there, Eq. (FWC-21).
///
/// # Errors
///
/// An [`EngineError`] if the aircraft cannot fly level at that airspeed.
pub fn design_energy(
    plant: &FixedWingPlant,
    airspeed_m_s: f64,
) -> Result<EnergyGains, EngineError> {
    let along = |climb_rad: f64| {
        trim(
            plant,
            TrimTarget {
                airspeed_m_s,
                climb_rad,
                turn_radius_m: None,
            },
        )
    };
    let (level, down) = (along(0.0)?, along(-TEST_CLIMB_RAD)?);
    let aero = plant.aero();
    let slope = aero.coefficients().lift.alpha;
    Ok(EnergyGains {
        trim: wing_controls(&level.controls),
        trim_pitch_rad: level.attitude.pitch_rad,
        lift_rad: aero.steady_lift(level.alpha_rad) / slope,
        throttle_per_slope: (level.controls.throttle - down.controls.throttle) / TEST_CLIMB_RAD,
        height_per_s: 0.4,
        speed_per_s: 0.4,
        p: 1.0,
        i: 0.4,
        max_slope: 0.2,
        min_airspeed_m_s: 0.8 * airspeed_m_s,
        max_airspeed_m_s: 1.25 * airspeed_m_s,
        gravity_m_s2: plant.gravity_m_s2().norm(),
    })
}

/// How a route is followed in this gravity.
#[must_use]
pub const fn guidance(gravity_m_s2: f64) -> GuidanceGains {
    GuidanceGains {
        lead_s: 2.5,
        switch_s: 0.4,
        gravity_m_s2,
    }
}

/// How sharply a route may turn in this gravity: arcs banked by 30° and circles by at most 40°.
#[must_use]
pub const fn turn_limits(gravity_m_s2: f64) -> TurnLimits {
    TurnLimits {
        arc_bank_rad: 30.0_f64.to_radians(),
        max_bank_rad: 40.0_f64.to_radians(),
        gravity_m_s2,
    }
}
