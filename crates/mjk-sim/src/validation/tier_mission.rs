//! The tier-mission study of [#108](https://github.com/MatthewK84/MJKPhysics/issues/108): the
//! example quadrotor flies one mission at every fidelity tier, and only the rotors' tier changes.
//!
//! The mission is a climb, a hover and a leg north fast enough for an advance ratio near 0.2, so
//! that it leaves the hover the tiers agree at along both sweeps of the rotor-tiers study, and
//! then time to settle. The
//! controller, its gains and its allocator are the airframe's own at every tier, so any
//! difference is the rotors'. The climb is planned slower than the leg, to stay under the
//! controller's limit on climb speed. Nothing in the mission is random.
//!
//! The pass criteria, set before the comparison: every tier ends within [`END_LIMIT_M`] of the
//! mission's end, and over the second half of the hover tiers 0 to 2 turn their rotors within
//! [`HOVER_LIMIT`] of tier 3's speed. Differences in the climb and the leg are reported, not
//! judged. The end was first measured 0.5 s after the leg, where tier 3 was 10.3 cm away with the
//! controller's integrals still unwinding; the limit was kept and the time made [`SETTLE_S`].
//!
//! For [#109](https://github.com/MatthewK84/MJKPhysics/issues/109), tier 3 also flies the mission
//! with its rotors' induced flow lagging, by the same criteria.
//!
//! Tier 3 solves 24 blade positions per annulus in forward flight, so the study takes minutes.
//! Tests fly short pieces of it, and CI's comparison of the native and WebAssembly builds flies
//! it whole.

use std::fmt;

use mjk_aero::rotor::RotorTier;
use mjk_control::multirotor::{Mode, Primitive, Trajectory, TrajectoryError};
use mjk_dynamics::{RigidBodyState, Rkmk4, World};
use mjk_math::Vec3;

use super::flight_control::{ALTITUDE_M, FlightControlError, Flown, PHYSICS_HZ, ROTORS, example};
use crate::config::{Airframe, InflowKind, RotorChoice, sea_level, tick_at_or_after};
use crate::flight::vehicle::{Flight, FlightError};

mod report;

pub use report::{markdown, named, svg};

/// How far the climb goes, m.
pub const CLIMB_M: f64 = 3.0;

/// The climb's peak speed, m/s: under the 3 m/s the example's controller climbs at most.
pub const CLIMB_M_S: f64 = 2.5;

/// How long the hover lasts, s: over its second half the rotors turn within about a quarter of a
/// percent of the steady hover's speed, as flights at tiers 0 and 1 show.
pub const HOVER_S: f64 = 2.5;

/// How far north the leg goes, m.
pub const LEG_M: f64 = 35.0;

/// The leg's peak speed, m/s: an advance ratio near 0.2 at the example's hover speed.
pub const LEG_M_S: f64 = 11.0;

/// How long the vehicle settles after the leg, s, before its end is judged.
pub const SETTLE_S: f64 = 3.0;

/// The farthest from the mission's end a flight may finish, m.
pub const END_LIMIT_M: f64 = 0.1;

/// The largest difference of a tier's hover rotor speed from tier 3's, as a fraction.
pub const HOVER_LIMIT: f64 = 0.01;

/// A part of the mission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Straight up.
    Climb,
    /// Holding the climb's end.
    Hover,
    /// North, to a stop.
    Leg,
    /// Holding the leg's end.
    Settle,
}

impl Phase {
    /// Every phase, in the order they are flown.
    pub const ALL: [Self; 4] = [Self::Climb, Self::Hover, Self::Leg, Self::Settle];

    /// Its name, as the tables write it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Climb => "Climb",
            Self::Hover => "Hover",
            Self::Leg => "Leg",
            Self::Settle => "Settling",
        }
    }
}

/// What the vehicle follows in one phase, and for how long.
#[derive(Clone, Debug, PartialEq)]
pub struct Stage {
    /// The phase.
    pub phase: Phase,
    /// The path, from the phase's start.
    pub path: Trajectory,
    /// Physics ticks flown.
    pub ticks: u64,
}

impl Stage {
    /// `phase` flying `mission` from rest at `start_m`, at a peak speed of `cruise_m_s`.
    fn plan(
        phase: Phase,
        start_m: Vec3<mjk_math::World>,
        mission: &[Primitive],
        cruise_m_s: f64,
    ) -> Result<Self, TrajectoryError> {
        let path = Trajectory::plan(start_m, 0.0, mission, cruise_m_s)?;
        let ticks = tick_at_or_after(path.duration_s()).unwrap_or(0);
        Ok(Self { phase, path, ticks })
    }
}

/// The mission: one stage per phase, each starting where the one before it ends.
///
/// # Errors
///
/// A [`TrajectoryError`] if a stage could not be planned, which tests rule out.
pub fn mission() -> Result<[Stage; 4], TrajectoryError> {
    let start_m = Vec3::new(0.0, 0.0, -ALTITUDE_M);
    let top_m = Vec3::new(0.0, 0.0, -ALTITUDE_M - CLIMB_M);
    let climb = [Primitive::Takeoff {
        altitude_m: ALTITUDE_M + CLIMB_M,
    }];
    let hover = [Primitive::Hold {
        duration_s: HOVER_S,
    }];
    let end_m = Vec3::new(LEG_M, 0.0, top_m.z);
    let leg = [Primitive::Waypoint {
        position_m: end_m,
        yaw_rad: None,
        stop: true,
    }];
    let settle = [Primitive::Hold {
        duration_s: SETTLE_S,
    }];
    Ok([
        Stage::plan(Phase::Climb, start_m, &climb, CLIMB_M_S)?,
        Stage::plan(Phase::Hover, top_m, &hover, CLIMB_M_S)?,
        Stage::plan(Phase::Leg, top_m, &leg, LEG_M_S)?,
        Stage::plan(Phase::Settle, end_m, &settle, LEG_M_S)?,
    ])
}

/// Why the study could not run. None of these happen with the example airframe.
#[derive(Clone, Debug)]
pub enum TierMissionError {
    /// The example could not be read or flown.
    Flight(FlightControlError),
    /// The mission could not be planned.
    Trajectory(TrajectoryError),
}

impl fmt::Display for TierMissionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Flight(error) => write!(f, "{error}"),
            Self::Trajectory(error) => write!(f, "the mission cannot be planned: {error}"),
        }
    }
}

impl std::error::Error for TierMissionError {}

impl From<FlightControlError> for TierMissionError {
    fn from(error: FlightControlError) -> Self {
        Self::Flight(error)
    }
}

impl From<FlightError> for TierMissionError {
    fn from(error: FlightError) -> Self {
        Self::Flight(FlightControlError::Flight(error))
    }
}

impl From<TrajectoryError> for TierMissionError {
    fn from(error: TrajectoryError) -> Self {
        Self::Trajectory(error)
    }
}

/// The flight after one tick. Every value is NaN where the state is not finite.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// Time from the mission's start, s.
    pub time_s: f64,
    /// Distance from the path, m.
    pub error_m: f64,
    /// Height above the path, m.
    pub above_m: f64,
    /// The rotors' mean speed, rad/s.
    pub speed_rad_s: f64,
    /// The ESCs' mean command, 0 to 1.
    pub command: f64,
    /// The power the battery delivers, W.
    pub power_w: f64,
    /// The speed in the rotors' plane over the mean tip speed.
    pub advance_ratio: f64,
}

/// The mean over a vehicle's rotors.
fn mean(values: [f64; ROTORS]) -> f64 {
    values.iter().sum::<f64>() / 4.0
}

/// The flight now, following `path` since `start_s`, with rotors of `radius_m`.
fn sample(flown: &Flown, path: &Trajectory, start_s: f64, radius_m: f64) -> Sample {
    let time_s = flown.clock().time_s();
    let now = flown.current();
    let bus = flown.model().plant().bus(now);
    let speed_rad_s = mean(now.power.speeds.map(|speed| speed.speed_rad_s));
    let reference_m = path.sample(time_s - start_s).position_m;
    let (offset_m, in_plane_m_s) = now.body.to_state().map_or(
        (Vec3::new(f64::NAN, f64::NAN, f64::NAN), f64::NAN),
        |state: RigidBodyState| {
            // The example's rotor axes are the body's vertical axis.
            let velocity_b = state.q_wb.inverse().rotate(state.velocity_m_s);
            (
                state.position_m - reference_m,
                libm::hypot(velocity_b.x, velocity_b.y),
            )
        },
    );
    Sample {
        time_s,
        error_m: offset_m.norm(),
        above_m: -offset_m.z,
        speed_rad_s,
        command: mean(flown.model().commands()),
        power_w: bus.voltage_v * bus.current_a,
        advance_ratio: in_plane_m_s / (speed_rad_s * radius_m),
    }
}

/// One phase of one flight.
#[derive(Clone, Debug, PartialEq)]
pub struct PhaseFlight {
    /// The phase.
    pub phase: Phase,
    /// The flight after each tick.
    pub samples: Vec<Sample>,
}

impl PhaseFlight {
    /// The farthest from the path, m; NaN counts as infinitely far.
    #[must_use]
    pub fn worst_error_m(&self) -> f64 {
        largest(&self.samples, |sample| sample.error_m)
    }

    /// The height above the path where it is farthest from zero, m.
    #[must_use]
    pub fn worst_above_m(&self) -> f64 {
        self.samples
            .iter()
            .map(|sample| sample.above_m)
            .fold(0.0, |worst: f64, above| {
                if above.abs() > worst.abs() {
                    above
                } else {
                    worst
                }
            })
    }

    /// The mean of `of` over the phase.
    fn average(&self, of: impl Fn(&Sample) -> f64) -> f64 {
        average(&self.samples, of)
    }

    /// The rotors' mean speed, rad/s.
    #[must_use]
    pub fn mean_speed_rad_s(&self) -> f64 {
        self.average(|sample| sample.speed_rad_s)
    }

    /// The ESCs' mean command, 0 to 1.
    #[must_use]
    pub fn mean_command(&self) -> f64 {
        self.average(|sample| sample.command)
    }

    /// The energy the battery delivers, J: its power held for each tick.
    #[must_use]
    pub fn energy_j(&self) -> f64 {
        let power_w: f64 = self.samples.iter().map(|sample| sample.power_w).sum();
        power_w / f64::from(PHYSICS_HZ)
    }

    /// The largest advance ratio.
    #[must_use]
    pub fn peak_advance_ratio(&self) -> f64 {
        largest(&self.samples, |sample| sample.advance_ratio)
    }

    /// The rotors' mean speed over the phase's second half, rad/s, once the climb has died away.
    #[must_use]
    pub fn settled_speed_rad_s(&self) -> f64 {
        let (_, second) = self.samples.split_at(self.samples.len() / 2);
        average(second, |sample| sample.speed_rad_s)
    }
}

/// The largest of `of` over `samples`; NaN counts as infinite.
fn largest(samples: &[Sample], of: impl Fn(&Sample) -> f64) -> f64 {
    samples
        .iter()
        .map(of)
        .map(|value| if value.is_nan() { f64::INFINITY } else { value })
        .fold(0.0, f64::max)
}

/// The mean of `of` over `samples`; NaN for none.
fn average(samples: &[Sample], of: impl Fn(&Sample) -> f64) -> f64 {
    let (sum, count) = samples
        .iter()
        .fold((0.0, 0.0), |(sum, count): (f64, f64), sample| {
            (sum + of(sample), count + 1.0)
        });
    sum / count
}

/// The mission flown at one tier.
#[derive(Clone, Debug, PartialEq)]
pub struct TierFlight {
    /// The tier.
    pub tier: RotorTier,
    /// Its phases, in the order flown.
    pub phases: Vec<PhaseFlight>,
}

impl TierFlight {
    /// The flight's `phase`.
    #[must_use]
    pub fn phase(&self, phase: Phase) -> Option<&PhaseFlight> {
        self.phases.iter().find(|flown| flown.phase == phase)
    }

    /// The distance from the mission's end when the flight ends, m; infinite if nothing was
    /// flown or the state is not finite.
    #[must_use]
    pub fn end_error_m(&self) -> f64 {
        self.phases
            .last()
            .and_then(|phase| phase.samples.last())
            .map(|sample| sample.error_m)
            .filter(|error| error.is_finite())
            .unwrap_or(f64::INFINITY)
    }

    /// The energy the battery delivers over the mission, J.
    #[must_use]
    pub fn energy_j(&self) -> f64 {
        self.phases.iter().map(PhaseFlight::energy_j).sum()
    }
}

/// `airframe` flown through `mission` with every rotor at `tier`, its induced flow following its
/// loads as `inflow` says, from trimmed hover at the first stage's start.
///
/// # Errors
///
/// A [`TierMissionError::Flight`] if the vehicle cannot be flown.
pub fn fly_tier(
    airframe: &Airframe,
    tier: RotorTier,
    inflow: InflowKind,
    mission: &[Stage; 4],
) -> Result<TierFlight, TierMissionError> {
    let choice = RotorChoice {
        tier: Some(tier),
        inflow: Some(inflow),
    };
    let [first, ..] = mission;
    let start = first.path.sample(0.0);
    let mode = Mode::Follow {
        trajectory: first.path.clone(),
        start_s: 0.0,
    };
    let mut vehicle: Flight<ROTORS> =
        Flight::from_airframe(airframe, choice, sea_level(), PHYSICS_HZ, mode)?;
    let hover = vehicle.hover_at(start.position_m)?;
    let mut flown = World::new(vehicle, Rkmk4, hover, PHYSICS_HZ).map_err(FlightError::Rate)?;
    let phases = mission
        .iter()
        .map(|stage| fly_stage(&mut flown, stage))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(TierFlight { tier, phases })
}

/// `stage` flown from where the flight is.
fn fly_stage(flown: &mut Flown, stage: &Stage) -> Result<PhaseFlight, FlightError> {
    let start_s = flown.clock().time_s();
    flown.model_mut().set_mode(Mode::Follow {
        trajectory: stage.path.clone(),
        start_s,
    })?;
    let radius_m = flown
        .model()
        .plant()
        .vehicle()
        .rotors()
        .first()
        .map_or(f64::NAN, |rotor| rotor.radius_m);
    let samples = (0..stage.ticks)
        .map(|_| {
            flown.step();
            sample(flown, &stage.path, start_s, radius_m)
        })
        .collect();
    Ok(PhaseFlight {
        phase: stage.phase,
        samples,
    })
}

/// The whole study.
#[derive(Clone, Debug, PartialEq)]
pub struct TierMissionStudy {
    /// One flight per tier, in [`RotorTier::ALL`]'s order.
    pub flights: Vec<TierFlight>,
    /// Tier 3 with its induced flow lagging.
    pub lagged: TierFlight,
}

impl TierMissionStudy {
    /// Every flight: the tiers', then the lagged one.
    pub fn every_flight(&self) -> impl Iterator<Item = &TierFlight> {
        self.flights.iter().chain([&self.lagged])
    }
}

/// Flies the mission at every tier, and at tier 3 with its induced flow lagging.
///
/// # Errors
///
/// A [`TierMissionError`] only if the example airframe were not usable, which tests rule out.
pub fn tier_mission_study() -> Result<TierMissionStudy, TierMissionError> {
    study_of(&mission()?)
}

/// Flies `mission` as [`tier_mission_study`] does, with the example airframe.
///
/// # Errors
///
/// As [`tier_mission_study`].
pub fn study_of(mission: &[Stage; 4]) -> Result<TierMissionStudy, TierMissionError> {
    let airframe = example()?;
    let flights = RotorTier::ALL
        .iter()
        .map(|tier| fly_tier(&airframe, *tier, InflowKind::QuasiSteady, mission))
        .collect::<Result<Vec<_>, _>>()?;
    let lagged = fly_tier(
        &airframe,
        RotorTier::BemtOblique,
        InflowKind::Dynamic,
        mission,
    )?;
    Ok(TierMissionStudy { flights, lagged })
}

/// The settled hover rotor speed of `flight` over tier 3's in `study`, less one; NaN if either
/// did not hover.
#[must_use]
pub fn hover_difference(study: &TierMissionStudy, flight: &TierFlight) -> f64 {
    let settled = |flown: &TierFlight| {
        flown
            .phase(Phase::Hover)
            .map_or(f64::NAN, PhaseFlight::settled_speed_rad_s)
    };
    let reference = study
        .flights
        .iter()
        .find(|flown| flown.tier == RotorTier::BemtOblique)
        .map_or(f64::NAN, settled);
    settled(flight) / reference - 1.0
}

/// True if `flight` meets both criteria.
#[must_use]
pub fn flight_passed(study: &TierMissionStudy, flight: &TierFlight) -> bool {
    flight.end_error_m() <= END_LIMIT_M && hover_difference(study, flight).abs() <= HOVER_LIMIT
}

/// True if every tier flew and every flight meets both criteria.
#[must_use]
pub fn passed(study: &TierMissionStudy) -> bool {
    study.flights.len() == RotorTier::ALL.len()
        && study
            .every_flight()
            .all(|flight| flight_passed(study, flight))
}
