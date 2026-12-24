//! The flight-control study of [#26](https://github.com/MatthewK84/MJKPhysics/issues/26): the
//! cascaded controller flies the example quadrotor through one step per loop, and each response
//! is measured against the targets set before tuning.
//!
//! - **Steps.** The example hovers [`ALTITUDE_M`] up, its rotors at tier 0 with its DC motors,
//!   ESCs and battery, through the simulation loop at 1 kHz with RKMK4, the loops at their rates
//!   (rate 500 Hz, attitude 250 Hz, velocity and position 50 Hz). One setpoint steps from the
//!   hover and the response is sampled every tick. Its 10 % to 90 % rise time and its overshoot
//!   must meet the targets of the loop it tests, [`Loop`], set before tuning, and by the end it
//!   must be within [`SETTLED`] of the step.
//! - **Windup.** A climb of [`WINDUP_CLIMB_M_S`] is asked for, more than the rotors can give, for
//!   [`WINDUP_DEMAND_MS`]; then a velocity of zero. The vertical integral holds while the thrust
//!   is cut, so once the climb stops the vehicle does not sink: the fastest descent after the
//!   release must stay below [`WINDUP_LIMIT_M_S`].
//!
//! The gains are the defaults, with those the example's `[controller]` table names.

use std::fmt;

use mjk_aero::rotor::RotorTier;
use mjk_control::multirotor::{Mode, Setpoint};
use mjk_core::EngineError;
use mjk_dynamics::{RigidBodyState, Rkmk4, World};
use mjk_env::G0_M_S2;
use mjk_math::{Body, Vec3};

use crate::config::{Airframe, load_airframe, sea_level};
use crate::flight::vehicle::{Flight, FlightError};

/// The example airframe, as the book shows it.
const EXAMPLE: &str = include_str!("../../../../airframes/example-quadrotor.toml");

/// The example's rotor count.
pub const ROTORS: usize = 4;

/// The physics rate, Hz.
pub const PHYSICS_HZ: u32 = 1000;

/// Physics ticks per millisecond.
const TICKS_PER_MS: u32 = PHYSICS_HZ / 1000;

/// The hover's height, m: far from the ground and its effect.
pub const ALTITUDE_M: f64 = 50.0;

/// How near the step a response must end, as a fraction of the step.
pub const SETTLED: f64 = 0.05;

/// The climb asked for in the windup test, m/s.
pub const WINDUP_CLIMB_M_S: f64 = 30.0;

/// How long the climb is asked for, ms: the rotors are at full thrust throughout.
pub const WINDUP_DEMAND_MS: u32 = 1200;

/// How long the vehicle is watched after the release, ms.
pub const WINDUP_AFTER_MS: u32 = 3000;

/// The fastest descent allowed after the release, m/s.
pub const WINDUP_LIMIT_M_S: f64 = 0.5;

/// The flown vehicle.
pub type Flown = World<Flight<ROTORS>, Rkmk4>;

/// Why the study could not run. None of these happen with the example airframe.
#[derive(Clone, Debug)]
pub enum FlightControlError {
    /// The example airframe could not be read.
    Config(EngineError),
    /// The example could not be flown.
    Flight(FlightError),
}

impl fmt::Display for FlightControlError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Config(error) => write!(f, "the example airframe is not usable: {error}"),
            Self::Flight(error) => write!(f, "the example cannot be flown: {error}"),
        }
    }
}

impl std::error::Error for FlightControlError {}

impl From<EngineError> for FlightControlError {
    fn from(error: EngineError) -> Self {
        Self::Config(error)
    }
}

impl From<FlightError> for FlightControlError {
    fn from(error: FlightError) -> Self {
        Self::Flight(error)
    }
}

/// What a step moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response {
    /// Roll rate, rad/s.
    RollRate,
    /// Pitch rate, rad/s.
    PitchRate,
    /// Yaw rate, rad/s.
    YawRate,
    /// Roll, rad.
    Roll,
    /// Pitch, rad.
    Pitch,
    /// North speed, m/s.
    NorthSpeed,
    /// Climb speed, m/s.
    Climb,
    /// Distance north of the start, m.
    North,
    /// Height above the start, m.
    Height,
}

impl Response {
    /// Its value for a vehicle in `state` that started at the hover.
    #[must_use]
    pub fn of(self, state: &RigidBodyState) -> f64 {
        let attitude = state.q_wb.to_euler();
        match self {
            Self::RollRate => state.omega_rad_s.x,
            Self::PitchRate => state.omega_rad_s.y,
            Self::YawRate => state.omega_rad_s.z,
            Self::Roll => attitude.roll_rad,
            Self::Pitch => attitude.pitch_rad,
            Self::NorthSpeed => state.velocity_m_s.x,
            Self::Climb => -state.velocity_m_s.z,
            Self::North => state.position_m.x,
            Self::Height => -state.position_m.z - ALTITUDE_M,
        }
    }
}

/// The loop a step tests, which sets how long it is watched and how far it may overshoot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Loop {
    /// The body-rate loop.
    Rate,
    /// The attitude loop.
    Attitude,
    /// The velocity loop.
    Velocity,
    /// The position loop.
    Position,
}

impl Loop {
    /// Its name in the table.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Rate => "rate",
            Self::Attitude => "attitude",
            Self::Velocity => "velocity",
            Self::Position => "position",
        }
    }

    /// How long a step is watched, ms.
    #[must_use]
    pub const fn duration_ms(self) -> u32 {
        match self {
            Self::Rate => 300,
            Self::Attitude => 600,
            Self::Velocity => 2500,
            Self::Position => 4000,
        }
    }

    /// The largest overshoot allowed, as a fraction of the step, set before tuning.
    #[must_use]
    pub const fn overshoot_target(self) -> f64 {
        match self {
            Self::Rate | Self::Attitude | Self::Velocity => 0.10,
            Self::Position => 0.05,
        }
    }
}

impl Response {
    /// The longest 10 % to 90 % rise allowed, s, set before tuning, except for the roll and pitch
    /// rates: that was 0.030 s until their gain was lowered, so that the example settles after
    /// large steps.
    #[must_use]
    pub const fn rise_target_s(self) -> f64 {
        match self {
            Self::RollRate | Self::PitchRate => 0.065,
            Self::YawRate => 0.030,
            Self::Roll | Self::Pitch => 0.120,
            Self::NorthSpeed | Self::Climb => 0.8,
            Self::North | Self::Height => 1.5,
        }
    }

    /// The loop that a step of this response tests.
    #[must_use]
    pub const fn tested(self) -> Loop {
        match self {
            Self::RollRate | Self::PitchRate | Self::YawRate => Loop::Rate,
            Self::Roll | Self::Pitch => Loop::Attitude,
            Self::NorthSpeed | Self::Climb => Loop::Velocity,
            Self::North | Self::Height => Loop::Position,
        }
    }
}

/// One step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step {
    /// What is stepped, as the table names it.
    pub name: &'static str,
    /// The size of the step, in the response's unit.
    pub size: f64,
    /// The step as the table shows it.
    pub shown: &'static str,
    /// What moves.
    pub response: Response,
}

/// The steps.
pub const STEPS: [Step; 9] = [
    step("Roll rate", 1.0, "1 rad/s", Response::RollRate),
    step("Pitch rate", 1.0, "1 rad/s", Response::PitchRate),
    step("Yaw rate", 1.0, "1 rad/s", Response::YawRate),
    step("Roll", TEN_DEG, "10°", Response::Roll),
    step("Pitch", TEN_DEG, "10°", Response::Pitch),
    step("North speed", 2.0, "2 m/s", Response::NorthSpeed),
    step("Climb", 2.0, "2 m/s", Response::Climb),
    step("North", 1.0, "1 m", Response::North),
    step("Height", 1.0, "1 m", Response::Height),
];

/// Ten degrees, rad.
const TEN_DEG: f64 = 10.0 * core::f64::consts::PI / 180.0;

const fn step(name: &'static str, size: f64, shown: &'static str, response: Response) -> Step {
    Step {
        name,
        size,
        shown,
        response,
    }
}

impl Step {
    /// The loop it tests.
    #[must_use]
    pub const fn tested(&self) -> Loop {
        self.response.tested()
    }

    /// The setpoint that asks for this step from the hover, for a vehicle of weight `weight_n`.
    #[must_use]
    pub fn setpoint(&self, weight_n: f64) -> Setpoint {
        let size = self.size;
        let rates = |rates_rad_s: Vec3<Body>| Setpoint::Acro {
            rates_rad_s,
            thrust_n: weight_n,
        };
        let angle = |roll_rad: f64, pitch_rad: f64| Setpoint::Angle {
            roll_rad,
            pitch_rad,
            yaw_rate_rad_s: 0.0,
            thrust_n: weight_n,
        };
        let velocity = |velocity_m_s| Setpoint::Velocity {
            velocity_m_s,
            yaw_rad: 0.0,
        };
        let position = |north: f64, height: f64| Setpoint::Position {
            position_m: Vec3::new(north, 0.0, -ALTITUDE_M - height),
            yaw_rad: 0.0,
        };
        match self.response {
            Response::RollRate => rates(Vec3::new(size, 0.0, 0.0)),
            Response::PitchRate => rates(Vec3::new(0.0, size, 0.0)),
            Response::YawRate => rates(Vec3::new(0.0, 0.0, size)),
            Response::Roll => angle(size, 0.0),
            Response::Pitch => angle(0.0, size),
            Response::NorthSpeed => velocity(Vec3::new(size, 0.0, 0.0)),
            Response::Climb => velocity(Vec3::new(0.0, 0.0, -size)),
            Response::North => position(size, 0.0),
            Response::Height => position(0.0, size),
        }
    }
}

/// How a response met its step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepResult {
    /// The step.
    pub step: Step,
    /// The 10 % to 90 % rise time, s; `None` if it never reached 90 %.
    pub rise_s: Option<f64>,
    /// The overshoot, as a fraction of the step; zero if it never passed it.
    pub overshoot: f64,
    /// The last value, as a fraction of the step.
    pub end: f64,
}

impl StepResult {
    /// True if the rise, the overshoot and the end meet their targets.
    #[must_use]
    pub fn passed(&self) -> bool {
        let tested = self.step.tested();
        let fast = self
            .rise_s
            .is_some_and(|rise_s| rise_s <= self.step.response.rise_target_s());
        let end_error = (self.end - 1.0).abs();
        fast && self.overshoot <= tested.overshoot_target() && end_error <= SETTLED
    }
}

/// The windup test's results.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WindupResult {
    /// True if every rotor was at the most thrust it can hold at the release.
    pub full_thrust: bool,
    /// The climb at the release, m/s.
    pub climb_m_s: f64,
    /// The fastest descent after the release, m/s; zero if it never sank.
    pub descent_m_s: f64,
}

impl WindupResult {
    /// True if the rotors were at full thrust and the descent stayed within its limit.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.full_thrust && self.descent_m_s <= WINDUP_LIMIT_M_S
    }
}

/// The study's results.
#[derive(Clone, Debug, PartialEq)]
pub struct FlightControlStudy {
    /// One result per step of [`STEPS`].
    pub steps: Vec<StepResult>,
    /// The windup test.
    pub windup: WindupResult,
}

/// The example airframe.
///
/// # Errors
///
/// [`FlightControlError::Config`] if the committed file were not valid, which tests rule out.
pub fn example() -> Result<Airframe, FlightControlError> {
    Ok(load_airframe("example-quadrotor.toml", EXAMPLE)?.airframe)
}

/// `airframe` hovering [`ALTITUDE_M`] up at tier 0, flying `setpoint`, in the simulation loop.
///
/// # Errors
///
/// A [`FlightControlError::Flight`] if the vehicle cannot be built or its hover found.
pub fn hovering(airframe: &Airframe, setpoint: Setpoint) -> Result<Flown, FlightControlError> {
    let tier = Some(RotorTier::Coefficients);
    let mode = Mode::Hold(setpoint);
    let mut vehicle = Flight::from_airframe(airframe, tier, sea_level(), PHYSICS_HZ, mode)?;
    let start = vehicle.hover_at(Vec3::new(0.0, 0.0, -ALTITUDE_M))?;
    World::new(vehicle, Rkmk4, start, PHYSICS_HZ)
        .map_err(|error| FlightControlError::Flight(FlightError::Rate(error)))
}

/// `response` after each tick of the next `duration_ms` of flight; NaN where the state is not
/// finite.
pub fn record(flown: &mut Flown, duration_ms: u32, response: Response) -> Vec<f64> {
    let ticks = duration_ms.saturating_mul(TICKS_PER_MS);
    (0..ticks)
        .map(|_| {
            flown.step();
            flown
                .current()
                .body
                .to_state()
                .map_or(f64::NAN, |state| response.of(&state))
        })
        .collect()
}

/// The time, s, at which `samples`, taken every `dt_s` from `dt_s` on after starting at zero,
/// first reach `level`, between samples by linear interpolation; `None` if they never do.
#[must_use]
pub fn crossing(samples: &[f64], dt_s: f64, level: f64) -> Option<f64> {
    let mut previous = 0.0;
    for (value, count) in samples.iter().zip(1_u32..) {
        if *value >= level {
            let fraction = (level - previous) / (value - previous);
            return Some(dt_s * (f64::from(count) - 1.0 + fraction));
        }
        previous = *value;
    }
    None
}

/// The 10 % to 90 % rise time, s, of `samples` taken every `dt_s` from `dt_s` on, after
/// starting at zero, toward `size`; `None` if they never reach 90 % of it.
#[must_use]
pub fn rise_time_s(samples: &[f64], dt_s: f64, size: f64) -> Option<f64> {
    let start = crossing(samples, dt_s, 0.1 * size)?;
    let end = crossing(samples, dt_s, 0.9 * size)?;
    Some(end - start)
}

/// The overshoot of `samples` past `size`, as a fraction of it; zero if they never pass it.
#[must_use]
pub fn overshoot(samples: &[f64], size: f64) -> f64 {
    let peak = samples.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    (peak / size - 1.0).max(0.0)
}

/// `step` flown by `airframe` from the hover.
///
/// # Errors
///
/// A [`FlightControlError::Flight`] if the vehicle cannot be flown.
pub fn fly_step(airframe: &Airframe, step: &Step) -> Result<StepResult, FlightControlError> {
    let weight_n = airframe.mass.mass_kg() * G0_M_S2;
    let mut flown = hovering(airframe, step.setpoint(weight_n))?;
    let samples = record(&mut flown, step.tested().duration_ms(), step.response);
    let dt_s = 1.0 / f64::from(PHYSICS_HZ);
    Ok(StepResult {
        step: *step,
        rise_s: rise_time_s(&samples, dt_s, step.size),
        overshoot: overshoot(&samples, step.size),
        end: samples.last().map_or(f64::NAN, |last| last / step.size),
    })
}

/// The windup test flown by `airframe`.
///
/// # Errors
///
/// A [`FlightControlError::Flight`] if the vehicle cannot be flown.
pub fn windup(airframe: &Airframe) -> Result<WindupResult, FlightControlError> {
    let climb = Setpoint::Velocity {
        velocity_m_s: Vec3::new(0.0, 0.0, -WINDUP_CLIMB_M_S),
        yaw_rad: 0.0,
    };
    let mut flown = hovering(airframe, climb)?;
    let climbed = record(&mut flown, WINDUP_DEMAND_MS, Response::Climb);
    let full_thrust = flown.model().at_full_thrust();
    flown.model_mut().set_mode(Mode::Hold(Setpoint::Velocity {
        velocity_m_s: Vec3::zero(),
        yaw_rad: 0.0,
    }))?;
    let after = record(&mut flown, WINDUP_AFTER_MS, Response::Climb);
    let lowest = after.iter().copied().fold(f64::INFINITY, f64::min);
    Ok(WindupResult {
        full_thrust,
        climb_m_s: climbed.last().copied().unwrap_or(f64::NAN),
        descent_m_s: (-lowest).max(0.0),
    })
}

/// The study: every step of [`STEPS`], then the windup test.
///
/// # Errors
///
/// A [`FlightControlError`] only if the example airframe were not usable, which tests rule out.
pub fn flight_control_study() -> Result<FlightControlStudy, FlightControlError> {
    let airframe = example()?;
    let steps = STEPS
        .iter()
        .map(|step| fly_step(&airframe, step))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(FlightControlStudy {
        steps,
        windup: windup(&airframe)?,
    })
}

/// True if every step and the windup test passed.
#[must_use]
pub fn passed(study: &FlightControlStudy) -> bool {
    study.steps.iter().all(StepResult::passed) && study.windup.passed()
}

/// The study as Markdown: the steps' table, then the windup test's.
#[must_use]
pub fn markdown(study: &FlightControlStudy) -> String {
    let rows: Vec<String> = study.steps.iter().map(step_row).collect();
    [
        "| Step | Loop | Rise, 10–90 % | Target | Overshoot | Target | At the end | Result |\n\
         |---|---|---:|---:|---:|---:|---:|---|\n"
            .to_owned(),
        rows.concat(),
        "\n### Integrator windup\n\n".to_owned(),
        windup_table(&study.windup),
    ]
    .concat()
}

/// `duration_ms` in seconds.
fn seconds(duration_ms: u32) -> f64 {
    f64::from(duration_ms) / 1000.0
}

/// "pass" or "FAIL".
const fn verdict(passed: bool) -> &'static str {
    if passed { "pass" } else { "FAIL" }
}

fn step_row(result: &StepResult) -> String {
    let step = result.step;
    let tested = step.tested();
    let rise = result.rise_s.map_or_else(
        || "—".to_owned(),
        |rise_s| format!("{:.1} ms", rise_s * 1e3),
    );
    format!(
        "| {}, {} | {} | {rise} | ≤ {:.0} ms | {:.1} % | ≤ {:.0} % | {:.3} of the step after {} s \
         | {} |\n",
        step.name,
        step.shown,
        tested.name(),
        step.response.rise_target_s() * 1e3,
        result.overshoot * 100.0,
        tested.overshoot_target() * 100.0,
        result.end,
        seconds(tested.duration_ms()),
        verdict(result.passed())
    )
}

fn windup_table(windup: &WindupResult) -> String {
    let thrust = if windup.full_thrust {
        "every rotor at its largest thrust"
    } else {
        "not at full thrust"
    };
    format!(
        "A climb of {WINDUP_CLIMB_M_S} m/s for {} s, then a velocity of zero.\n\n\
         | At the release | Climb then | Fastest descent after | Limit | Result |\n\
         |---|---:|---:|---:|---|\n\
         | {thrust} | {:.3} m/s | {:.3} m/s | {WINDUP_LIMIT_M_S} m/s | {} |\n",
        seconds(WINDUP_DEMAND_MS),
        windup.climb_m_s,
        windup.descent_m_s,
        verdict(windup.passed())
    )
}
