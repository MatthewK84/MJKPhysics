//! Flying a scenario ([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)).
//!
//! [`fly`] starts the airframe in trimmed hover at the scenario's start, has its controller
//! follow the planned mission, and applies each event at its tick. Like the reference run, it
//! takes a checkpoint every second and logs the state in [`CHANNELS`] every hundredth of a
//! second; on every tick it also checks each assertion whose window covers the tick. Checking
//! and logging only read the state, so neither can change a fingerprint.
//!
//! Events change the state between steps, through [`Model::after_step`], so they are part of
//! the run: the model's fingerprint includes how many have been applied.
//!
//! A [`Session`] is the same flight a few ticks at a time, for a front end that draws it as it
//! goes ([#32](https://github.com/MatthewK84/MJKPhysics/issues/32)). [`fly`] flies a session too,
//! so both end with the same fingerprint.

use std::fmt;

use mjk_control::multirotor::{Mode, Trajectory};
use mjk_core::EngineError;
use mjk_dynamics::{
    Checkpoint, Checkpoints, Clock, Model, Rate, RateError, RecordError, RigidBodyCoordinates,
    Rkmk4, World,
};
use mjk_math::{StateHash, StateHasher};

use crate::config::{Action, Airframe, Assertion, Check, Event, RotorChoice, Scenario, sea_level};
use crate::flight::plant::{PlantState, VehiclePlant};
use crate::flight::vehicle::{Flight, FlightError};
use crate::log::{ColumnLog, LogError};
use crate::snapshot::{Snapshot, first_not_finite, snapshot};
use crate::validation::determinism::{CHANNELS, CHECKPOINT_HZ, PHYSICS_HZ, SAMPLE_HZ, state_row};
use crate::validation::geometric_control::tilt_deg;

/// The rotors of the vehicles a scenario can fly so far.
pub const ROTORS: usize = 4;

/// A vehicle following its mission, with the events still to come.
#[derive(Clone, Debug, PartialEq)]
struct Mission {
    flight: Flight<ROTORS>,
    events: Vec<Event>,
    applied: usize,
}

impl Model for Mission {
    type System = VehiclePlant<ROTORS>;

    fn system(&self) -> &VehiclePlant<ROTORS> {
        self.flight.system()
    }

    fn update(&mut self, clock: &Clock, y: &PlantState<ROTORS>) {
        self.flight.update(clock, y);
    }

    /// The vehicle's own checks, then every event due by the new tick.
    fn after_step(&mut self, clock: &Clock, y: &mut PlantState<ROTORS>) {
        self.flight.after_step(clock, y);
        self.applied = apply_due(&self.events, self.applied, clock.tick(), &mut y.body);
    }
}

impl StateHash for Mission {
    /// The vehicle, and how many events have been applied.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.flight.hash_state(hasher);
        u64::try_from(self.applied)
            .unwrap_or(u64::MAX)
            .hash_state(hasher);
    }
}

/// Applies the events after the first `applied` that are due by `tick`, in order, and returns
/// how many have now been applied.
fn apply_due(
    events: &[Event],
    applied: usize,
    tick: u64,
    body: &mut RigidBodyCoordinates,
) -> usize {
    let due = events
        .iter()
        .skip(applied)
        .take_while(|event| event.tick <= tick);
    let mut count = applied;
    for event in due {
        apply(event.action, body);
        count = count.saturating_add(1);
    }
    count
}

/// Does `action` to the state: a push adds to the velocity; a knock turns the attitude about
/// a body axis. A knock leaves a state whose attitude is not finite as it is.
fn apply(action: Action, body: &mut RigidBodyCoordinates) {
    match action {
        Action::Push { velocity_m_s } => body.velocity += velocity_m_s,
        Action::Knock { turn_rad } => {
            if let Some(mut state) = body.to_state() {
                state.q_wb = state.q_wb.plus(turn_rad);
                *body = RigidBodyCoordinates::from(state);
            }
        }
    }
}

/// Why a scenario could not be flown.
#[derive(Clone, Debug)]
pub enum FlyError {
    /// The airframe does not have [`ROTORS`] rotors.
    Rotors {
        /// The airframe's rotors.
        found: usize,
    },
    /// The vehicle could not be built or trimmed.
    Flight(FlightError),
    /// A rate does not divide the physics rate, which the built-in rates rule out.
    Rate(RateError),
    /// A checkpoint could not be recorded, which the sizing rules out.
    Record(RecordError),
    /// The state could not be logged, which the sizing rules out.
    Log(LogError),
}

impl fmt::Display for FlyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Rotors { found } => write!(
                f,
                "scenarios fly quadrotors only so far; the airframe has {found} rotors"
            ),
            Self::Flight(error) => write!(f, "the airframe cannot be flown: {error}"),
            Self::Rate(error) => write!(f, "{error}"),
            Self::Record(error) => write!(f, "{error}"),
            Self::Log(error) => write!(f, "{error}"),
        }
    }
}

impl From<RateError> for FlyError {
    fn from(error: RateError) -> Self {
        Self::Rate(error)
    }
}

impl From<RecordError> for FlyError {
    fn from(error: RecordError) -> Self {
        Self::Record(error)
    }
}

impl From<LogError> for FlyError {
    fn from(error: LogError) -> Self {
        Self::Log(error)
    }
}

/// How an assertion came out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Verdict {
    /// The assertion.
    pub assertion: Assertion,
    /// The worst value over its window, in its check's unit; infinite where the state was not
    /// finite.
    pub worst: f64,
    /// When the worst value came first, s.
    pub worst_s: f64,
}

impl Verdict {
    /// True if the worst value is within the limit.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.worst <= self.assertion.check.limit()
    }
}

impl fmt::Display for Verdict {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let assertion = &self.assertion;
        let unit = assertion.check.unit();
        let space = if unit == "°" { "" } else { " " };
        write!(
            f,
            "{} from {} s to {} s: worst {:.3}{space}{unit} at {:.3} s",
            assertion.check, assertion.from_s, assertion.to_s, self.worst, self.worst_s
        )
    }
}

/// A flown scenario: its fingerprints, its state log and its verdicts.
#[derive(Clone, Debug, PartialEq)]
pub struct Flown {
    /// The state hash at each checkpoint, one a second from tick 0 to the end.
    pub checkpoints: Vec<Checkpoint>,
    /// The state hash at the end of the run.
    pub final_hash: u64,
    /// The state at [`SAMPLE_HZ`] in [`CHANNELS`].
    pub log: ColumnLog,
    /// One verdict per assertion, in the scenario's order.
    pub verdicts: Vec<Verdict>,
}

/// The scenario in the simulation loop.
type MissionWorld = World<Mission, Rkmk4>;

/// A scenario in flight, advanced a few ticks at a time.
pub struct Session {
    world: MissionWorld,
    ticks: u64,
    /// How far each rotor has turned since tick 0, in its own direction. No force depends on it, so
    /// it is beside the state and not in its fingerprint.
    rotor_angles_rad: [f64; ROTORS],
}

impl Session {
    /// `scenario` with `airframe` at tick 0: in trimmed hover at the start, under the controller
    /// its file names, every rotor with the scenario's rotor model and inflow or else its
    /// propeller's, in sea-level air.
    ///
    /// # Errors
    ///
    /// [`FlyError::Rotors`] unless the airframe is a quadrotor, and [`FlyError::Flight`] if the
    /// vehicle cannot be built or trimmed in hover.
    pub fn new(scenario: &Scenario, airframe: &Airframe) -> Result<Self, FlyError> {
        let found = airframe.rotors.len();
        if found != ROTORS {
            return Err(FlyError::Rotors { found });
        }
        let mode = Mode::Follow {
            trajectory: scenario.trajectory.clone(),
            start_s: 0.0,
        };
        let choice = RotorChoice {
            tier: scenario.rotor_tier,
            inflow: scenario.rotor_inflow,
        };
        let mut flight = Flight::from_airframe(airframe, choice, sea_level(), PHYSICS_HZ, mode)
            .map_err(FlyError::Flight)?;
        let mut start = flight
            .hover_at(scenario.start_m)
            .map_err(FlyError::Flight)?;
        let events = scenario.events.clone();
        let applied = apply_due(&events, 0, 0, &mut start.body);
        let mission = Mission {
            flight,
            events,
            applied,
        };
        Ok(Self {
            world: World::new(mission, Rkmk4, start, PHYSICS_HZ)?,
            ticks: scenario.ticks,
            rotor_angles_rad: [0.0; ROTORS],
        })
    }

    /// Advances by `ticks`, or by as many as are left, and returns how many were flown. Allocates
    /// nothing.
    ///
    /// # Errors
    ///
    /// [`EngineError::Numerical`], naming the first field of the [`Session::snapshot`] that is
    /// not finite. The session stays at that tick, and every later call gives the same error.
    pub fn step(&mut self, ticks: u32) -> Result<u32, EngineError> {
        self.check()?;
        let left = self.ticks.saturating_sub(self.tick());
        let due = u32::try_from(left).unwrap_or(u32::MAX).min(ticks);
        for _ in 0..due {
            let before = self.rotor_speeds_rad_s();
            self.world.step();
            self.turn_rotors(before);
            self.check()?;
        }
        Ok(due)
    }

    fn rotor_speeds_rad_s(&self) -> [f64; ROTORS] {
        let speeds = self.world.current().power.speeds;
        speeds.map(|speed| speed.speed_rad_s)
    }

    /// Turns the rotors by the last tick, over which their speeds changed from `before_rad_s`
    /// (the trapezoidal rule).
    fn turn_rotors(&mut self, before_rad_s: [f64; ROTORS]) {
        let after_rad_s = self.rotor_speeds_rad_s();
        let half_tick_s = 0.5 / f64::from(PHYSICS_HZ);
        let speeds = before_rad_s.into_iter().zip(after_rad_s);
        for (angle, (before, after)) in self.rotor_angles_rad.iter_mut().zip(speeds) {
            *angle += (before + after) * half_tick_s;
        }
    }

    /// An error if the state is not finite.
    fn check(&self) -> Result<(), EngineError> {
        match first_not_finite(&self.snapshot()) {
            None => Ok(()),
            Some((field, value)) => Err(EngineError::Numerical {
                sim_time_s: Some(self.world.clock().time_s()),
                quantity: field.name,
                value,
            }),
        }
    }

    /// The state now, the ESC commands held over the last tick, and how far the rotors have turned.
    #[must_use]
    pub fn snapshot(&self) -> Snapshot {
        let state = self.world.current();
        let flight = &self.world.model().flight;
        let bus = flight.plant().bus(state);
        snapshot(
            self.world.clock().time_s(),
            state,
            flight.commands(),
            bus,
            self.rotor_angles_rad,
        )
    }

    /// The ticks flown.
    #[must_use]
    pub const fn tick(&self) -> u64 {
        self.world.clock().tick()
    }

    /// True at the scenario's end.
    #[must_use]
    pub const fn finished(&self) -> bool {
        self.tick() >= self.ticks
    }

    /// The fingerprint of the state now, as [`World::state_hash`].
    #[must_use]
    pub fn state_hash(&self) -> u64 {
        self.world.state_hash()
    }
}

/// Flies `scenario` with `airframe` from start to end, as a [`Session`] would, observing it
/// before every tick and at the end. A state that is not finite does not stop the run: it fails
/// the assertions instead.
///
/// # Errors
///
/// A [`FlyError`] if the session cannot start, as [`Session::new`].
pub fn fly(scenario: &Scenario, airframe: &Airframe) -> Result<Flown, FlyError> {
    let mut world = Session::new(scenario, airframe)?.world;
    let mut observer = Observer::new(scenario)?;
    for _ in 0..scenario.ticks {
        observer.observe(&world, &scenario.trajectory)?;
        world.step();
    }
    observer.observe(&world, &scenario.trajectory)?;
    Ok(Flown {
        checkpoints: observer.checkpoints.records().to_vec(),
        final_hash: world.state_hash(),
        log: observer.log,
        verdicts: observer.verdicts,
    })
}

/// What is recorded and checked as the run goes.
struct Observer {
    checkpoints: Checkpoints,
    sampler: Rate,
    log: ColumnLog,
    verdicts: Vec<Verdict>,
}

impl Observer {
    fn new(scenario: &Scenario) -> Result<Self, FlyError> {
        let checkpoint_rate = Rate::new(PHYSICS_HZ, CHECKPOINT_HZ)?;
        let sampler = Rate::new(PHYSICS_HZ, SAMPLE_HZ)?;
        let verdicts = scenario
            .assertions
            .iter()
            .map(|assertion| Verdict {
                assertion: *assertion,
                worst: f64::NAN,
                worst_s: f64::NAN,
            })
            .collect();
        Ok(Self {
            checkpoints: Checkpoints::new(checkpoint_rate, due_on(scenario.ticks, checkpoint_rate)),
            sampler,
            log: ColumnLog::new(&CHANNELS, due_on(scenario.ticks, sampler)),
            verdicts,
        })
    }

    /// Takes a checkpoint and logs the state if either is due, and checks every assertion
    /// whose window covers the tick.
    fn observe(&mut self, world: &MissionWorld, trajectory: &Trajectory) -> Result<(), FlyError> {
        world.checkpoint(&mut self.checkpoints)?;
        let tick = world.clock().tick();
        let time_s = world.clock().time_s();
        let body = &world.current().body;
        if self.sampler.is_due(tick) {
            self.log.push(&state_row(time_s, body))?;
        }
        for verdict in &mut self.verdicts {
            let assertion = verdict.assertion;
            if (assertion.from_tick..=assertion.to_tick).contains(&tick) {
                let value = measure(assertion.check, body, trajectory, time_s);
                note(verdict, value, time_s);
            }
        }
        Ok(())
    }
}

/// How many of the ticks from 0 to `ticks` `rate` is due on.
fn due_on(ticks: u64, rate: Rate) -> usize {
    let every = u64::from(rate.divisor());
    usize::try_from(ticks / every + 1).unwrap_or(usize::MAX)
}

/// The value `check` limits, in its unit, for the state `body` at `time_s`; infinite if the
/// state is not finite.
fn measure(check: Check, body: &RigidBodyCoordinates, trajectory: &Trajectory, time_s: f64) -> f64 {
    let Some(state) = body.to_state() else {
        return f64::INFINITY;
    };
    let value = match check {
        Check::Tracking { .. } => (state.position_m - trajectory.sample(time_s).position_m).norm(),
        Check::Tilt { .. } => tilt_deg(&state),
        Check::Position { at_m, .. } => (state.position_m - at_m).norm(),
    };
    if value.is_nan() { f64::INFINITY } else { value }
}

/// Keeps `value` as the worst if it is the first or worse than the worst so far.
fn note(verdict: &mut Verdict, value: f64, time_s: f64) {
    if verdict.worst.is_nan() || value > verdict.worst {
        verdict.worst = value;
        verdict.worst_s = time_s;
    }
}

#[cfg(test)]
mod tests {
    use mjk_dynamics::Rate;

    use super::due_on;

    #[test]
    fn a_rate_is_due_on_the_first_tick_and_every_divisor_after() {
        let every_tenth = Rate::new(1000, 100).expect("divides");
        assert_eq!(due_on(0, every_tenth), 1);
        assert_eq!(due_on(9, every_tenth), 1);
        assert_eq!(due_on(10, every_tenth), 2);
        assert_eq!(due_on(30_000, every_tenth), 3001);
        let every_tick = Rate::new(1000, 1000).expect("divides");
        assert_eq!(due_on(7, every_tick), 8);
    }
}
