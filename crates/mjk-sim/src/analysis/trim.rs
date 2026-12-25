//! Steady flight of a fixed-wing aircraft
//! ([#47](https://github.com/MatthewK84/MJKPhysics/issues/47)), Eqs. (TRIM-1) to (TRIM-8): the
//! attitude and controls that hold an airspeed, a climb and a turn.
//!
//! The unknowns are the angle of attack, the bank, elevator, aileron and throttle, and the rudder
//! that holds the sideslip at zero, or, without one, the sideslip itself. A propeller whose speed
//! is a state adds that speed. There are as many rates to bring to zero. A damped least-squares
//! iteration with a fixed bound does so, within the controls' limits.

use libm::{atan, atan2, cos, sin};
use mjk_aero::fixed_wing::Deflections;
use mjk_aero::propulsion::{MotorSpeed, PowerState};
use mjk_core::EngineError;
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState};
use mjk_math::{Cholesky, DenseMatrix, EulerAngles, Rotation, Vec3};

use super::jacobian::{STEP, jacobian};
use super::rates::{BodyRates, body_rates};
use crate::flight::fixed_wing::{
    ControlInputs, FixedWingPlant, FixedWingState, HeldInputs, SpeedTier,
};

/// The largest rate left in a trimmed state, m/s² or rad/s², the propeller's as a part of
/// [`SPEED_SCALE_RAD_S`].
pub const TOLERANCE: f64 = 1e-11;

/// The scale of the propeller's speed, rad/s, beside angles of order 1.
pub const SPEED_SCALE_RAD_S: f64 = 1000.0;

/// The most steps the solver tries.
pub const MAX_ITERATIONS: u32 = 100;

/// The largest angle of attack, sideslip and rudder tried, rad.
const MAX_FLOW_ANGLE_RAD: f64 = 0.6;

/// The steepest bank tried, rad.
const MAX_BANK_RAD: f64 = 1.5;

/// The fastest propeller tried, rad/s.
const MAX_SPEED_RAD_S: f64 = 1e4;

/// The advance ratio the propeller's speed starts from.
const FIRST_ADVANCE_RATIO: f64 = 0.5;

/// The steady flight to find.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TrimTarget {
    /// Airspeed, m/s.
    pub airspeed_m_s: f64,
    /// Climb angle of the velocity above the horizon, rad.
    pub climb_rad: f64,
    /// Radius of the turn over the ground, m, positive to the right; none for straight flight.
    pub turn_radius_m: Option<f64>,
}

/// An aircraft in steady flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Trim {
    /// What was asked for.
    pub target: TrimTarget,
    /// The state, heading north at the origin.
    pub state: FixedWingState,
    /// Elevator, aileron, rudder and throttle.
    pub controls: ControlInputs,
    /// The same as the plant holds them.
    pub held: HeldInputs,
    /// Angle of attack, rad.
    pub alpha_rad: f64,
    /// Sideslip, rad.
    pub beta_rad: f64,
    /// Roll and pitch, with no yaw, rad.
    pub attitude: EulerAngles,
    /// The heading's rate, rad/s.
    pub turn_rate_rad_s: f64,
    /// The propeller's speed, rad/s.
    pub propeller_rad_s: f64,
    /// The rates left over.
    pub rates: BodyRates,
    /// Steps taken.
    pub iterations: u32,
}

/// The unknowns in the order the solver holds them.
#[derive(Clone, Copy, Debug)]
struct Unknowns {
    alpha: f64,
    /// Rudder, or the sideslip of an aircraft without one.
    lateral: f64,
    roll: f64,
    elevator: f64,
    aileron: f64,
    throttle: f64,
    speed: f64,
}

/// Seven unknowns: `[α, δr or β, φ, δe, δa, δt, Ω]`.
type Row = [f64; 7];

impl Unknowns {
    /// The unknowns in `values`; the propeller's speed is left out where it is always steady.
    fn new(values: &[f64]) -> Self {
        let mut row: Row = [0.0; 7];
        for (slot, value) in row.iter_mut().zip(values) {
            *slot = *value;
        }
        let [alpha, lateral, roll, elevator, aileron, throttle, speed] = row;
        Self {
            alpha,
            lateral,
            roll,
            elevator,
            aileron,
            throttle,
            speed,
        }
    }
}

/// The scale of each unknown, for its derivative's step.
const SCALES: Row = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, SPEED_SCALE_RAD_S];

/// The problem of one trim.
struct Problem<'a> {
    plant: &'a FixedWingPlant,
    target: TrimTarget,
    /// The heading's rate, Eq. (TRIM-2), rad/s.
    turn_rate: f64,
    has_rudder: bool,
    /// Six unknowns, or seven where the propeller's speed is a state.
    count: usize,
    lowest: Row,
    highest: Row,
}

/// A target that cannot be flown because of `value`.
const fn unusable(quantity: &'static str, value: f64) -> EngineError {
    EngineError::Numerical {
        sim_time_s: None,
        quantity,
        value,
    }
}

/// The heading's rate of `target`, Eq. (TRIM-2), rad/s.
fn turn_rate(target: &TrimTarget) -> Result<f64, EngineError> {
    let (speed, climb) = (target.airspeed_m_s, target.climb_rad);
    if !(speed.is_finite() && speed > 0.0) {
        return Err(unusable("the trim's airspeed", speed));
    }
    if climb.is_nan() || climb.abs() > MAX_BANK_RAD {
        return Err(unusable("the trim's climb angle", climb));
    }
    target.turn_radius_m.map_or(Ok(0.0), |radius| {
        if radius.is_finite() && radius.abs() > 0.0 {
            Ok(speed * cos(climb) / radius)
        } else {
            Err(unusable("the trim's turn radius", radius))
        }
    })
}

/// The pitch with which an aircraft at `alpha`, `beta` and `roll` climbs at `climb`,
/// Eq. (TRIM-4), all rad.
fn pitch_of(alpha: f64, beta: f64, roll: f64, climb: f64) -> f64 {
    let ahead = cos(alpha) * cos(beta);
    let below = sin(roll) * sin(beta) + cos(roll) * sin(alpha) * cos(beta);
    let rise = sin(climb);
    let level = (ahead * ahead + below * below - rise * rise)
        .max(0.0)
        .sqrt();
    atan2(ahead * rise + below * level, ahead * level - below * rise)
}

impl<'a> Problem<'a> {
    fn new(plant: &'a FixedWingPlant, target: TrimTarget) -> Result<Self, EngineError> {
        let turn = turn_rate(&target)?;
        let rudder = Deflections {
            rudder_rad: 1.0,
            ..Deflections::default()
        };
        let mixed = plant.mixer().surfaces(&rudder);
        let has_rudder = mixed.iter().any(|share| share.abs() > 0.0);
        let dynamic = plant.propulsor().speed_tier() == SpeedTier::Dynamic;
        let flow = MAX_FLOW_ANGLE_RAD;
        let surface = plant
            .surface_limits_rad()
            .iter()
            .fold(0.0, |most: f64, (low, high)| most.max(-low).max(*high));
        Ok(Self {
            plant,
            target,
            turn_rate: turn,
            has_rudder,
            count: if dynamic { 7 } else { 6 },
            lowest: [-flow, -flow, -MAX_BANK_RAD, -surface, -surface, 0.0, 0.0],
            highest: [
                flow,
                flow,
                MAX_BANK_RAD,
                surface,
                surface,
                1.0,
                MAX_SPEED_RAD_S,
            ],
        })
    }

    /// Where the solver starts: a small angle of attack, the bank of a level turn, half throttle.
    fn first(&self) -> Row {
        let gravity = self.plant.gravity_m_s2().norm();
        let bank = atan(self.target.airspeed_m_s * self.turn_rate / gravity);
        let turns =
            self.target.airspeed_m_s / (FIRST_ADVANCE_RATIO * self.plant.propulsor().diameter_m());
        let speed = core::f64::consts::TAU * turns;
        [0.05, 0.0, bank, 0.0, 0.0, 0.5, speed]
    }

    /// The sideslip with the unknowns `x`, rad.
    const fn beta(&self, x: &Unknowns) -> f64 {
        if self.has_rudder { 0.0 } else { x.lateral }
    }

    fn controls(&self, x: &Unknowns) -> ControlInputs {
        ControlInputs {
            deflections: Deflections {
                elevator_rad: x.elevator,
                aileron_rad: x.aileron,
                rudder_rad: if self.has_rudder { x.lateral } else { 0.0 },
            },
            throttle: x.throttle,
        }
    }

    fn attitude(&self, x: &Unknowns) -> EulerAngles {
        EulerAngles {
            yaw_rad: 0.0,
            pitch_rad: pitch_of(x.alpha, self.beta(x), x.roll, self.target.climb_rad),
            roll_rad: x.roll,
        }
    }

    /// The plant with its controls held and its state, Eqs. (TRIM-3) to (TRIM-5).
    fn at(&self, x: &Unknowns) -> (FixedWingPlant, FixedWingState) {
        let controls = self.controls(x);
        let mut plant = self.plant.clone();
        let surfaces_rad = plant.mixer().surfaces(&controls.deflections);
        plant.hold(&HeldInputs {
            duty: controls.throttle,
            surfaces_rad,
        });
        let attitude = self.attitude(x);
        let q_wb = Rotation::from_euler(attitude);
        let beta = self.beta(x);
        let velocity_b = Vec3::new(
            cos(x.alpha) * cos(beta),
            sin(beta),
            sin(x.alpha) * cos(beta),
        ) * self.target.airspeed_m_s;
        let turn_w = Vec3::new(0.0, 0.0, self.turn_rate);
        let mut body = RigidBodyState::at_rest(Vec3::zero(), q_wb);
        body.velocity_m_s = q_wb.rotate(velocity_b);
        body.omega_rad_s = q_wb.inverse().rotate(turn_w);
        let state = FixedWingState {
            body: RigidBodyCoordinates::from(body),
            power: PowerState {
                speeds: [MotorSpeed {
                    speed_rad_s: x.speed,
                }],
                ..PowerState::default()
            },
            servos: plant.resting_servos(&surfaces_rad),
        };
        (plant, state)
    }

    /// The rates that must vanish, Eq. (TRIM-1), the propeller's scaled as its speed is.
    fn residuals(&self, unknowns: &[f64]) -> Option<Vec<f64>> {
        let (plant, state) = self.at(&Unknowns::new(unknowns));
        let rates = body_rates(&plant, &state)?;
        let motions = [rates.velocity_m_s2, rates.omega_rad_s2].map(Vec3::to_array);
        let mut all: Vec<f64> = motions.iter().flatten().copied().collect();
        all.push(rates.propeller_rad_s2 / SPEED_SCALE_RAD_S);
        all.truncate(self.count);
        all.iter().all(|rate| rate.is_finite()).then_some(all)
    }

    /// The unknowns `step` from `at`, within their limits.
    fn moved(&self, at: &[f64], step: &[f64]) -> Vec<f64> {
        let limits = self.lowest.iter().zip(&self.highest);
        at.iter()
            .zip(step)
            .zip(limits)
            .map(|((value, change), (low, high))| (value + change).clamp(*low, *high))
            .collect()
    }

    fn finish(&self, unknowns: &[f64], iterations: u32) -> Option<Trim> {
        let x = Unknowns::new(unknowns);
        let (plant, state) = self.at(&x);
        let loads = plant.loads(&state)?;
        Some(Trim {
            target: self.target,
            state,
            controls: self.controls(&x),
            held: plant.held(),
            alpha_rad: x.alpha,
            beta_rad: self.beta(&x),
            attitude: self.attitude(&x),
            turn_rate_rad_s: self.turn_rate,
            propeller_rad_s: loads.push.speed_rad_s,
            rates: body_rates(&plant, &state)?,
            iterations,
        })
    }
}

/// The sum of the squares of `values`.
fn squares(values: &[f64]) -> f64 {
    values.iter().map(|value| value * value).sum()
}

/// The largest size among `values`.
fn largest(values: &[f64]) -> f64 {
    values.iter().fold(0.0, |most, value| value.abs().max(most))
}

/// The damped least-squares step, Eq. (TRIM-7); none if the system cannot be solved.
fn damped_step(slopes: &DenseMatrix, residuals: &[f64], damping: f64) -> Option<Vec<f64>> {
    let mut normal = slopes.gram();
    let size = slopes.columns();
    for entry in normal.iter_mut().step_by(size + 1) {
        *entry *= 1.0 + damping;
    }
    let against: Vec<f64> = slopes
        .transpose_times(residuals)
        .iter()
        .map(|entry| -entry)
        .collect();
    Cholesky::factor(&normal, size).ok()?.solve(&against).ok()
}

/// The steady flight of `plant` at `target`, by a damped least-squares iteration, Eqs. (TRIM-6)
/// to (TRIM-8). The plant's own held controls do not matter. A battery is taken as full.
///
/// # Errors
///
/// [`EngineError::Numerical`] if the target is not usable or a model gives no result near it, and
/// [`EngineError::Convergence`] with the largest rate left, if no steady flight is found within
/// [`MAX_ITERATIONS`] steps and the controls' limits.
pub fn trim(plant: &FixedWingPlant, target: TrimTarget) -> Result<Trim, EngineError> {
    let problem = Problem::new(plant, target)?;
    let evaluate = |at: &[f64]| problem.residuals(at);
    let refused = || unusable("the trim's rates", f64::NAN);
    let mut at: Vec<f64> = problem
        .first()
        .iter()
        .copied()
        .take(problem.count)
        .collect();
    let mut left = evaluate(&at).ok_or_else(refused)?;
    let mut slopes = jacobian(evaluate, &at, &SCALES, STEP)?;
    let mut damping = 1e-3;
    for iteration in 0..MAX_ITERATIONS {
        if largest(&left) < TOLERANCE {
            return problem.finish(&at, iteration).ok_or_else(refused);
        }
        let step = damped_step(&slopes, &left, damping);
        let tried = step.map(|step| problem.moved(&at, &step));
        let better = tried
            .and_then(|next| Some((evaluate(&next)?, next)))
            .filter(|(rates, _)| squares(rates) < squares(&left));
        let Some((rates, next)) = better else {
            // Eq. (TRIM-8): a step that does not help is taken shorter.
            damping *= 10.0;
            continue;
        };
        damping *= 0.1;
        slopes = jacobian(evaluate, &next, &SCALES, STEP)?;
        (left, at) = (rates, next);
    }
    Err(EngineError::Convergence {
        solver: "fixed-wing trim",
        iterations: MAX_ITERATIONS,
        residual: largest(&left),
    })
}
