//! The geometric-control study of [#27](https://github.com/MatthewK84/MJKPhysics/issues/27): the
//! geometric controller and the cascade fly the same figure-eight on the example quadrotor, and
//! the geometric controller recovers from a near-inverted start.
//!
//! - **Figure-eight.** The example hovers at the center of [`figure_eight`], its rotors at tier 0
//!   with its DC motors, ESCs and battery, through the simulation loop at 1 kHz with RKMK4. The
//!   path starts at once, at full speed, and is flown for [`LAPS`] laps. The position error is
//!   sampled every tick of the laps after the first, and its root mean square must be lower for
//!   the geometric controller than for the cascade, which is fed the path's velocity and
//!   acceleration forward.
//! - **Recovery.** The example starts knocked by each angle of [`KNOCK_DEG`] about each axis of
//!   [`KNOCK_AXES`], up to nearly upside down, at rest with its rotors at hover speed, holding its
//!   position. Its tilt must stay within [`UPRIGHT_DEG`] from [`UPRIGHT_BY_MS`] on, and its
//!   position within [`BACK_M`] of the start from [`BACK_BY_MS`] on. The height it loses is
//!   reported.
//!
//! The gains are the defaults of each controller, with those the example's `[controller]` table
//! names for the cascade.

use std::fmt;

use mjk_aero::rotor::RotorTier;
use mjk_control::multirotor::{Cascade, FigureEight, Geometric, GeometricGains, Mode, Setpoint};
use mjk_core::EngineError;
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState, Rkmk4, World};
use mjk_math::{Body, Rotation, Vec3};

use super::flight_control::{ALTITUDE_M, PHYSICS_HZ, ROTORS, example};
use crate::config::{Airframe, sea_level};
use crate::flight::plant::PlantState;
use crate::flight::vehicle::{Flight, FlightController, FlightError, gains_for};

/// Physics ticks per millisecond.
const TICKS_PER_MS: u32 = PHYSICS_HZ / 1000;

/// One lap of the figure-eight, ms.
pub const LAP_MS: u32 = 8400;

/// Laps flown; the first is not measured.
pub const LAPS: u32 = 3;

/// The figure-eight's half-length, north, m.
pub const HALF_LENGTH_M: f64 = 5.0;

/// The figure-eight's half-width, east, m.
pub const HALF_WIDTH_M: f64 = 2.5;

/// The knocks' angles, degrees.
pub const KNOCK_DEG: [f64; 5] = [60.0, 90.0, 120.0, 150.0, 178.0];

/// The knocks' axes, body axes, with their names.
pub const KNOCK_AXES: [(&str, [f64; 3]); 3] = [
    ("roll", [1.0, 0.0, 0.0]),
    ("pitch", [0.0, 1.0, 0.0]),
    (
        "roll and pitch",
        [
            core::f64::consts::FRAC_1_SQRT_2,
            core::f64::consts::FRAC_1_SQRT_2,
            0.0,
        ],
    ),
];

/// The largest tilt that counts as upright, degrees.
pub const UPRIGHT_DEG: f64 = 10.0;

/// By when the vehicle must be upright for good, ms.
pub const UPRIGHT_BY_MS: u32 = 3500;

/// How near the start counts as back, m.
pub const BACK_M: f64 = 0.5;

/// By when the vehicle must be back for good, ms.
pub const BACK_BY_MS: u32 = 6000;

/// How long the recovery is watched, ms.
pub const RECOVERY_MS: u32 = 8000;

/// The flown vehicle.
type Flown = World<Flight<ROTORS>, Rkmk4>;

/// Why the study could not run. None of these happen with the example airframe.
#[derive(Clone, Debug)]
pub enum GeometricControlError {
    /// The example airframe could not be read.
    Config(EngineError),
    /// The example could not be flown.
    Flight(FlightError),
}

impl fmt::Display for GeometricControlError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Config(error) => write!(f, "the example airframe is not usable: {error}"),
            Self::Flight(error) => write!(f, "the example cannot be flown: {error}"),
        }
    }
}

impl std::error::Error for GeometricControlError {}

impl From<FlightError> for GeometricControlError {
    fn from(error: FlightError) -> Self {
        Self::Flight(error)
    }
}

impl From<super::flight_control::FlightControlError> for GeometricControlError {
    fn from(error: super::flight_control::FlightControlError) -> Self {
        match error {
            super::flight_control::FlightControlError::Config(error) => Self::Config(error),
            super::flight_control::FlightControlError::Flight(error) => Self::Flight(error),
        }
    }
}

/// The figure-eight flown: about the hover point, heading north.
#[must_use]
pub fn figure_eight() -> FigureEight {
    FigureEight {
        center_m: center(),
        half_length_m: HALF_LENGTH_M,
        half_width_m: HALF_WIDTH_M,
        period_s: seconds(LAP_MS),
        yaw_rad: 0.0,
    }
}

/// The hover point, m.
fn center() -> Vec3<mjk_math::World> {
    Vec3::new(0.0, 0.0, -ALTITUDE_M)
}

/// Which controller flies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flier {
    /// The cascade, with the example's gains.
    Cascade,
    /// The geometric controller, with its defaults.
    Geometric,
}

impl Flier {
    /// Its name in the tables.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Cascade => "cascade",
            Self::Geometric => "geometric",
        }
    }

    /// The controller, for `airframe`.
    fn controller(self, airframe: &Airframe) -> Result<FlightController, FlightError> {
        Ok(match self {
            Self::Cascade => FlightController::Cascade(Cascade::new(gains_for(airframe)?)),
            Self::Geometric => {
                FlightController::Geometric(Geometric::new(GeometricGains::default()))
            }
        })
    }
}

/// `airframe` hovering at the center at tier 0, flown by `flier` in `mode`, and its start.
fn hovering(
    airframe: &Airframe,
    flier: Flier,
    mode: Mode,
) -> Result<(Flight<ROTORS>, PlantState<ROTORS>), GeometricControlError> {
    let tier = Some(RotorTier::Coefficients);
    let controller = flier.controller(airframe)?;
    let mut vehicle =
        Flight::with_controller(airframe, controller, tier, sea_level(), PHYSICS_HZ, mode)?;
    let start = vehicle.hover_at(center())?;
    Ok((vehicle, start))
}

/// `vehicle` in the simulation loop from `start`.
fn fly(
    vehicle: Flight<ROTORS>,
    start: &PlantState<ROTORS>,
) -> Result<Flown, GeometricControlError> {
    World::new(vehicle, Rkmk4, *start, PHYSICS_HZ)
        .map_err(|error| GeometricControlError::Flight(FlightError::Rate(error)))
}

/// `of` the state after each tick of the next `duration_ms` of flight, given the tick's time,
/// s; NaN where the state is not finite.
fn record(
    flown: &mut Flown,
    duration_ms: u32,
    of: impl Fn(&RigidBodyState, f64) -> f64,
) -> Vec<f64> {
    let ticks = duration_ms.saturating_mul(TICKS_PER_MS);
    (0..ticks)
        .map(|_| {
            flown.step();
            let time_s = flown.clock().time_s();
            flown
                .current()
                .body
                .to_state()
                .map_or(f64::NAN, |state| of(&state, time_s))
        })
        .collect()
}

/// How a controller tracked the figure-eight over the measured laps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackResult {
    /// Who flew.
    pub flier: Flier,
    /// Root-mean-square position error, m.
    pub rms_m: f64,
    /// Largest position error, m.
    pub max_m: f64,
}

/// The figure-eight flown by `flier` on `airframe`.
///
/// # Errors
///
/// A [`GeometricControlError::Flight`] if the vehicle cannot be flown.
pub fn track(airframe: &Airframe, flier: Flier) -> Result<TrackResult, GeometricControlError> {
    let path = figure_eight();
    let mode = Mode::Track { path, start_s: 0.0 };
    let (vehicle, start) = hovering(airframe, flier, mode)?;
    let mut flown = fly(vehicle, &start)?;
    let error = |state: &RigidBodyState, time_s: f64| {
        (state.position_m - path.sample(time_s).position_m).norm()
    };
    let _first_lap: Vec<f64> = record(&mut flown, LAP_MS, error);
    let measured = record(&mut flown, LAP_MS.saturating_mul(LAPS - 1), error);
    let count = f64::from(u32::try_from(measured.len()).unwrap_or(u32::MAX));
    let squares: f64 = measured.iter().map(|value| value * value).sum();
    Ok(TrackResult {
        flier,
        rms_m: (squares / count).sqrt(),
        max_m: measured.iter().copied().fold(0.0, f64::max),
    })
}

/// A knock: its axis's name, the axis, body axes, and its angle, degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Knock {
    /// The axis's name.
    pub axis_name: &'static str,
    /// The axis, a unit vector, body axes.
    pub axis: [f64; 3],
    /// The angle, degrees.
    pub angle_deg: f64,
}

/// Every knock: each axis of [`KNOCK_AXES`] by each angle of [`KNOCK_DEG`].
#[must_use]
pub fn knocks() -> Vec<Knock> {
    KNOCK_AXES
        .iter()
        .flat_map(|(axis_name, axis)| {
            KNOCK_DEG.iter().map(|angle_deg| Knock {
                axis_name,
                axis: *axis,
                angle_deg: *angle_deg,
            })
        })
        .collect()
}

/// How the geometric controller recovered from a knock.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RecoveryResult {
    /// The knock.
    pub knock: Knock,
    /// From when the tilt stayed within [`UPRIGHT_DEG`], s; `None` if it never did.
    pub upright_s: Option<f64>,
    /// From when the position stayed within [`BACK_M`] of the start, s; `None` if it never did.
    pub back_s: Option<f64>,
    /// The most height lost, m.
    pub height_lost_m: f64,
}

impl RecoveryResult {
    /// True if it was upright and back in time.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.upright_s
            .is_some_and(|at| at <= seconds(UPRIGHT_BY_MS))
            && self.back_s.is_some_and(|at| at <= seconds(BACK_BY_MS))
    }
}

/// The time, s, after the sample of `samples`, taken every `dt_s` from `dt_s` on, after which
/// every one is at most `limit`: zero if all are; `None` if the last is not.
#[must_use]
pub fn settled_after(samples: &[f64], dt_s: f64, limit: f64) -> Option<f64> {
    let outside = samples
        .iter()
        .rposition(|value| value.is_nan() || *value > limit);
    match outside {
        None => Some(0.0),
        Some(last) if last + 1 == samples.len() => None,
        Some(last) => {
            let count = u32::try_from(last + 1).unwrap_or(u32::MAX);
            Some(dt_s * f64::from(count))
        }
    }
}

/// The tilt of `state`'s thrust axis from the vertical, degrees.
pub(crate) fn tilt_deg(state: &RigidBodyState) -> f64 {
    let down = state.q_wb.rotate(Vec3::<Body>::new(0.0, 0.0, 1.0));
    libm::acos(down.z.clamp(-1.0, 1.0)).to_degrees()
}

/// The recovery from `knock` flown by the geometric controller on `airframe`.
///
/// # Errors
///
/// A [`GeometricControlError::Flight`] if the vehicle cannot be flown.
pub fn recover(airframe: &Airframe, knock: Knock) -> Result<RecoveryResult, GeometricControlError> {
    let hold = Mode::Hold(Setpoint::Position {
        position_m: center(),
        yaw_rad: 0.0,
    });
    let (vehicle, mut start) = hovering(airframe, Flier::Geometric, hold)?;
    let turn = Vec3::<Body>::from_array(knock.axis) * knock.angle_deg.to_radians();
    let knocked = Rotation::identity().plus(turn);
    start.body = RigidBodyCoordinates::from(RigidBodyState::at_rest(center(), knocked));
    let mut flown = fly(vehicle, &start)?;
    let states: Vec<[f64; 3]> = record_states(&mut flown, RECOVERY_MS);
    let dt_s = 1.0 / f64::from(PHYSICS_HZ);
    let column = |index: usize| -> Vec<f64> {
        states
            .iter()
            .map(|row| row.get(index).copied().unwrap_or(f64::NAN))
            .collect()
    };
    let lowest = column(2).iter().copied().fold(f64::NEG_INFINITY, f64::max);
    Ok(RecoveryResult {
        knock,
        upright_s: settled_after(&column(0), dt_s, UPRIGHT_DEG),
        back_s: settled_after(&column(1), dt_s, BACK_M),
        height_lost_m: (lowest + ALTITUDE_M).max(0.0),
    })
}

/// Tilt, degrees, distance from the center, m, and position down, m, after each tick of the
/// next `duration_ms`.
fn record_states(flown: &mut Flown, duration_ms: u32) -> Vec<[f64; 3]> {
    let ticks = duration_ms.saturating_mul(TICKS_PER_MS);
    (0..ticks)
        .map(|_| {
            flown.step();
            flown
                .current()
                .body
                .to_state()
                .map_or([f64::NAN; 3], |state| {
                    [
                        tilt_deg(&state),
                        (state.position_m - center()).norm(),
                        state.position_m.z,
                    ]
                })
        })
        .collect()
}

/// The study's results.
#[derive(Clone, Debug, PartialEq)]
pub struct GeometricControlStudy {
    /// The figure-eight, flown by the cascade.
    pub cascade: TrackResult,
    /// The figure-eight, flown by the geometric controller.
    pub geometric: TrackResult,
    /// The recoveries, one per knock of [`knocks`].
    pub recoveries: Vec<RecoveryResult>,
}

/// The study: the figure-eight flown by each controller, then the recoveries.
///
/// # Errors
///
/// A [`GeometricControlError`] only if the example airframe were not usable, which tests rule
/// out.
pub fn geometric_control_study() -> Result<GeometricControlStudy, GeometricControlError> {
    let airframe = example()?;
    Ok(GeometricControlStudy {
        cascade: track(&airframe, Flier::Cascade)?,
        geometric: track(&airframe, Flier::Geometric)?,
        recoveries: knocks()
            .into_iter()
            .map(|knock| recover(&airframe, knock))
            .collect::<Result<Vec<_>, _>>()?,
    })
}

/// True if the geometric controller tracked the figure-eight more closely than the cascade, and
/// recovered from every knock in time.
#[must_use]
pub fn passed(study: &GeometricControlStudy) -> bool {
    study.geometric.rms_m < study.cascade.rms_m
        && study.recoveries.iter().all(RecoveryResult::passed)
}

/// "pass" or "FAIL".
const fn verdict(passed: bool) -> &'static str {
    if passed { "pass" } else { "FAIL" }
}

/// The study as Markdown: the figure-eight's table, then the recoveries'.
#[must_use]
pub fn markdown(study: &GeometricControlStudy) -> String {
    let tracked = study.geometric.rms_m < study.cascade.rms_m;
    let row = |result: &TrackResult, shown: &str| {
        format!(
            "| {} | {:.1} mm | {:.1} mm | {shown} |\n",
            result.flier.name(),
            result.rms_m * 1e3,
            result.max_m * 1e3
        )
    };
    let recoveries: Vec<String> = study.recoveries.iter().map(recovery_row).collect();
    [
        format!(
            "A figure-eight {} m long and {} m wide, one lap in {} s, flown for {LAPS} laps; \
             the error is measured over the laps after the first.\n\n\
             | Controller | RMS error | Largest error | Result |\n\
             |---|---:|---:|---|\n",
            2.0 * HALF_LENGTH_M,
            2.0 * HALF_WIDTH_M,
            seconds(LAP_MS)
        ),
        row(&study.cascade, "reference"),
        row(&study.geometric, verdict(tracked)),
        format!(
            "\n### Recovery\n\n\
             Started knocked about a body axis, at rest, rotors at hover speed, holding position. \
             Upright means a tilt within {UPRIGHT_DEG}° from then on, by {} s; back means within \
             {BACK_M} m of the start from then on, by {} s.\n\n\
             | Knock | Upright from | Back from | Height lost | Result |\n\
             |---|---:|---:|---:|---|\n",
            seconds(UPRIGHT_BY_MS),
            seconds(BACK_BY_MS)
        ),
        recoveries.concat(),
    ]
    .concat()
}

/// One recovery's row of the table.
fn recovery_row(result: &RecoveryResult) -> String {
    let at = |time: Option<f64>| time.map_or_else(|| "never".to_owned(), |s| format!("{s:.3} s"));
    format!(
        "| {}° {} | {} | {} | {:.3} m | {} |\n",
        result.knock.angle_deg,
        result.knock.axis_name,
        at(result.upright_s),
        at(result.back_s),
        result.height_lost_m,
        verdict(result.passed())
    )
}

/// `duration_ms` in seconds.
fn seconds(duration_ms: u32) -> f64 {
    f64::from(duration_ms) / 1000.0
}
