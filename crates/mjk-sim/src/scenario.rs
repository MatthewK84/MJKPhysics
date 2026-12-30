//! Flying a scenario ([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)).
//!
//! [`fly`] starts the airframe in trimmed hover at the scenario's start, has its controller
//! follow the planned mission, and applies each event at its tick. Like the reference run, it
//! takes a checkpoint every second and logs the state in [`CHANNELS`] every hundredth of a
//! second; on every tick it also checks each assertion whose window covers the tick. Checking
//! and logging only read the state, so neither can change a fingerprint.
//!
//! Events change the state between steps, through [`Model::after_step`], so they are part of
//! the run: the model's fingerprint includes how many have been applied. An event can also break a part
//! ([#76](https://github.com/MatthewK84/MJKPhysics/issues/76)): see [`crate::flight::faults`].
//!
//! A [`Session`] is the same flight a few ticks at a time, for a front end that draws it as it
//! goes ([#32](https://github.com/MatthewK84/MJKPhysics/issues/32)). [`fly`] flies a session too,
//! so both end with the same fingerprint.
//!
//! A pilot can take a session over ([#39](https://github.com/MatthewK84/MJKPhysics/issues/39)):
//! from the first [`Session::command`] on, the pilot's commands replace the mission. The session
//! records each with the tick it took effect at, and [`fly_recorded`] flies them again.
//! Without a ground in the scenario, a piloted flight ends when it comes down to height 0.
//! An autopilot outside the engine ([#74](https://github.com/MatthewK84/MJKPhysics/issues/74)) takes it over
//! with [`Session::drive`], whose outputs are recorded in the same way.
//!
//! A scenario with a `[ground]` ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)) lets the vehicle
//! land and stand on it, and one with a `[payload]`
//! ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)) carry a load on a rope: see [`Contacts`].

use std::fmt;

use mjk_aero::actuator::MAX_SURFACES;
use mjk_control::multirotor::{Mode, PilotCommand, PilotError, Trajectory};
use mjk_core::EngineError;
use mjk_dynamics::{
    Checkpoint, Checkpoints, Clock, InputLog, Model, Rate, RateError, RecordError, Replay,
    RigidBodyCoordinates, RigidBodyState, Rkmk4, World,
};
use mjk_env::wind::WindError;
use mjk_math::{Body, Rotation, StateHash, StateHasher, Vec3};
use mjk_sensors::SensorError;
use mjk_sensors::gnss::Home;

use crate::autopilot::{Actuators, Input, OutputError};
use crate::config::{
    Action, Airframe, Assertion, Check, Event, RotorChoice, Scenario, rotor_span_m, sea_level,
};
use crate::flight::Craft;
use crate::flight::contacts::{CONTACT_CHANNELS, Contacts, ContactsError, Surroundings, standing};
use crate::flight::crash::{Crash, CrashLog};
use crate::flight::faults::FaultError;
use crate::flight::fixed_wing::AircraftError;
use crate::flight::plant::{PlantState, VehiclePlant};
use crate::flight::sensing::{Readings, Sensing};
use crate::flight::slung::{LOAD_CHANNELS, Slung};
use crate::flight::vehicle::{Flight, FlightError, OUTER_HZ};
use crate::loading::{Carriers, Loading, rotor_loading};
use crate::log::{ColumnLog, LogError};
use crate::snapshot::{Moment, Snapshot, check_finite, snapshot, turn};
use crate::telemetry::{Telemetry, telemetry};
use crate::validation::determinism::{CHANNELS, CHECKPOINT_HZ, PHYSICS_HZ, SAMPLE_HZ, state_row};
use crate::validation::geometric_control::tilt_deg;

/// The rotors of the vehicles a scenario can fly so far.
pub const ROTORS: usize = 4;

/// The ticks from one reading of the pilot's sticks to the next: the outer loops read them.
pub const TICKS_PER_READING: u32 = PHYSICS_HZ / OUTER_HZ;

/// One tick, s.
pub(crate) const TICK_S: f64 = 0.001;

/// A pilot who takes over near height 0 is flying once this high, m, and at the ground once this
/// far below it.
const CLEAR_M: f64 = 0.05;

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
        self.apply_due(clock.tick(), &mut y.body);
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

impl Mission {
    /// Checks that the vehicle has what the events break.
    ///
    /// # Errors
    ///
    /// [`FlyError::Fault`] for the first that breaks something else.
    fn check_faults(&self) -> Result<(), FlyError> {
        for event in &self.events {
            if let Action::Fail(fault) = &event.action {
                self.flight.check_fault(fault).map_err(FlyError::Fault)?;
            }
        }
        Ok(())
    }

    /// Applies the events still to come that are due by `tick`, in order.
    fn apply_due(&mut self, tick: u64, body: &mut RigidBodyCoordinates) {
        let to_come = self.events.iter().skip(self.applied);
        for event in to_come.take_while(|event| event.tick <= tick) {
            match event.action {
                Action::Push { velocity_m_s } => body.velocity += velocity_m_s,
                Action::Knock { turn_rad } => knock(turn_rad, body),
                Action::Fail(fault) => self.flight.fail(&fault, event.tick),
            }
            self.applied = self.applied.saturating_add(1);
        }
    }
}

/// Turns the attitude about a body axis. A state whose attitude is not finite is left as it is.
fn knock(turn_rad: Vec3<Body>, body: &mut RigidBodyCoordinates) {
    if let Some(mut state) = body.to_state() {
        state.q_wb = state.q_wb.plus(turn_rad);
        *body = RigidBodyCoordinates::from(state);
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
    /// The vehicle cannot fly in the scenario's wind.
    Wind(WindError),
    /// The airframe cannot touch the scenario's ground.
    Ground(ContactsError),
    /// The wind at the start is not slower than the aircraft, which could not fly its route.
    Outblown {
        /// The wind's speed, m/s.
        wind_m_s: f64,
        /// The aircraft's airspeed, m/s.
        airspeed_m_s: f64,
    },
    /// A rate does not divide the physics rate, which the built-in rates rule out.
    Rate(RateError),
    /// A checkpoint could not be recorded, which the sizing rules out.
    Record(RecordError),
    /// The state could not be logged, which the sizing rules out.
    Log(LogError),
    /// The sensors are asked for, but the airframe file has none.
    Unsensed,
    /// The sensors could not be built, which loading the airframe rules out.
    Sensors(SensorError),
    /// An event breaks a part that the airframe does not have.
    Fault(FaultError),
    /// A pilot's command is out of range.
    Command(PilotError),
    /// An autopilot's output is out of range.
    Output(OutputError),
    /// The fixed-wing aircraft could not be built.
    Aircraft(AircraftError),
    /// A pilot's command to a session that flies a route, which takes none.
    Unpiloted,
    /// An autopilot's outputs to a flight that a pilot has taken over, who keeps it.
    Piloted,
    /// The state stopped being finite, or there is no steady flight to start from.
    State(EngineError),
}

impl fmt::Display for FlyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Rotors { found } => write!(
                f,
                "scenarios fly quadrotors only so far; the airframe has {found} rotors"
            ),
            Self::Flight(error) => write!(f, "the airframe cannot be flown: {error}"),
            Self::Aircraft(error) => write!(f, "the airframe cannot fly a route: {error}"),
            Self::Wind(error) => write!(f, "the airframe cannot fly in this wind: {error}"),
            Self::Ground(error) => write!(f, "the airframe cannot touch the ground: {error}"),
            Self::Outblown {
                wind_m_s,
                airspeed_m_s,
            } => write!(
                f,
                "a wind of {wind_m_s:.1} m/s at the start is not slower than the aircraft's \
                 {airspeed_m_s:.1} m/s"
            ),
            Self::Rate(error) => write!(f, "{error}"),
            Self::Record(error) => write!(f, "{error}"),
            Self::Log(error) => write!(f, "{error}"),
            Self::Unsensed => f.write_str(
                "the scenario has the sensors run, but the airframe file has no [sensors]",
            ),
            Self::Sensors(error) => write!(f, "the sensors cannot be built: {error}"),
            Self::Fault(error) => write!(f, "{error}"),
            Self::Command(error) => write!(f, "{error}"),
            Self::Output(error) => write!(f, "{error}"),
            Self::Piloted => f.write_str("a pilot flies, who does not give way to an autopilot"),
            Self::State(error) => write!(f, "{error}"),
            Self::Unpiloted => f.write_str("a route cannot be flown by hand yet"),
        }
    }
}

impl core::error::Error for FlyError {}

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
    /// The ticks flown.
    pub ticks: u64,
    /// The state hash at each checkpoint, one a second from tick 0 to the end.
    pub checkpoints: Vec<Checkpoint>,
    /// The state hash at the end of the run.
    pub final_hash: u64,
    /// The state at [`SAMPLE_HZ`] in [`CHANNELS`].
    pub log: ColumnLog,
    /// Each step that the ground took part in, in
    /// [`CONTACT_CHANNELS`]; none without a ground.
    pub contacts: Option<ColumnLog>,
    /// The load at [`SAMPLE_HZ`] in [`LOAD_CHANNELS`]; none without one.
    pub load: Option<ColumnLog>,
    /// What the aircraft ran into and lost, in order; none if nothing stands in its way.
    pub crashes: Vec<Crash>,
    /// One verdict per assertion, in the scenario's order.
    pub verdicts: Vec<Verdict>,
}

/// The scenario in the simulation loop.
type MissionWorld = World<Mission, Rkmk4>;

/// Where a piloted flight came down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Touchdown {
    /// The tick, which is the flight's last.
    pub tick: u64,
    /// How fast the vehicle was, m/s.
    pub speed_m_s: f64,
}

/// A scenario in flight, advanced a few ticks at a time.
pub struct Session {
    world: MissionWorld,
    ticks: u64,
    trajectory: Trajectory,
    observer: Observer,
    /// How far each rotor has turned since tick 0, in its own direction. No force depends on it, so
    /// it is beside the state and not in its fingerprint.
    rotor_angles_rad: [f64; ROTORS],
    inputs: InputLog<Input>,
    /// True once a piloted vehicle has been clear of the ground.
    airborne: bool,
    touchdown: Option<Touchdown>,
}

/// The scenario's ground, obstacles and load, if it has any.
fn contacts(scenario: &Scenario, airframe: &Airframe) -> Result<Option<Contacts>, FlyError> {
    if !scenario.touches_something() {
        return Ok(None);
    }
    let around = Surroundings {
        ground: scenario.ground.as_ref(),
        obstacles: &scenario.obstacles,
        breakable: scenario.breakable,
    };
    let mut contacts = Contacts::among(airframe, &around).map_err(FlyError::Ground)?;
    if let Some(payload) = &scenario.payload {
        let start = RigidBodyState::at_rest(scenario.start_m, Rotation::identity());
        contacts.hang(&start, payload).map_err(FlyError::Ground)?;
    }
    Ok(Some(contacts))
}

/// Puts the scenario's ground and load under `flight`, and gives the state it starts in: standing on the
/// ground with its motors stopped if the scenario says so, and else in trimmed hover.
fn start(
    flight: &mut Flight<ROTORS>,
    scenario: &Scenario,
    airframe: &Airframe,
) -> Result<PlantState<ROTORS>, FlyError> {
    if let Some(contacts) = contacts(scenario, airframe)? {
        flight.set_contacts(contacts);
    }
    if scenario.ground.is_some() && scenario.lands {
        flight.stop_when_landed(scenario.trajectory.last_leg_s());
    }
    match scenario.ground.as_ref().filter(|ground| ground.standing) {
        None => flight.hover_at(scenario.start_m).map_err(FlyError::Flight),
        Some(ground) => {
            let body = standing(airframe, ground, scenario.start_m).map_err(FlyError::Ground)?;
            Ok(flight.stopped_at(body))
        }
    }
}

/// The sensors of `airframe` in a run of `seed` whose origin is at `home`, if they run.
///
/// # Errors
///
/// [`FlyError::Unsensed`] if the airframe has none.
pub(crate) fn sensing(
    home: Option<Home>,
    airframe: &Airframe,
    seed: u64,
) -> Result<Option<Sensing>, FlyError> {
    let Some(home) = home else {
        return Ok(None);
    };
    let sensors = airframe.sensors.as_ref().ok_or(FlyError::Unsensed)?;
    Sensing::new(sensors, airframe, home, (PHYSICS_HZ, seed))
        .map(Some)
        .map_err(FlyError::Sensors)
}

impl Session {
    /// `scenario` with `airframe` at tick 0: in trimmed hover at the start, under the controller
    /// its file names, every rotor with the scenario's rotor model and inflow or else its
    /// propeller's, in sea-level air and the scenario's wind.
    ///
    /// # Errors
    ///
    /// [`FlyError::Rotors`] unless the airframe is a quadrotor, [`FlyError::Flight`] if the
    /// vehicle cannot be built or trimmed in hover, and [`FlyError::Wind`] if it is too small for
    /// the turbulence model.
    pub fn new<'a>(scenario: &Scenario, craft: impl Into<Craft<'a>>) -> Result<Self, FlyError> {
        let craft = craft.into();
        let airframe = craft.airframe;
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
        let mut flight = Flight::from_airframe(craft, choice, sea_level(), PHYSICS_HZ, mode)
            .map_err(FlyError::Flight)?;
        let mut start = start(&mut flight, scenario, airframe)?;
        if let Some(wind) = &scenario.wind {
            let field = wind
                .field(rotor_span_m(airframe), scenario.seed)
                .map_err(FlyError::Wind)?;
            flight.set_wind(field, -scenario.start_m.z);
        }
        if let Some(sensing) = sensing(scenario.sensors, airframe, scenario.seed)? {
            flight.set_sensing(sensing);
        }
        let mut mission = Mission {
            flight,
            events: scenario.events.clone(),
            applied: 0,
        };
        mission.check_faults()?;
        mission.apply_due(0, &mut start.body);
        let mut session = Self {
            world: World::new(mission, Rkmk4, start, PHYSICS_HZ)?,
            ticks: scenario.ticks,
            trajectory: scenario.trajectory.clone(),
            observer: Observer::new(
                scenario.ticks,
                &scenario.assertions,
                scenario.touches_something(),
                scenario.payload.is_some(),
            )?,
            rotor_angles_rad: [0.0; ROTORS],
            inputs: InputLog::with_capacity(0),
            airborne: false,
            touchdown: None,
        };
        session.observe()?;
        Ok(session)
    }

    /// Hands the vehicle to the pilot, who asks for `command` until the next one. It takes effect
    /// at the outer loops' next reading, at most [`TICKS_PER_READING`] ticks on; of several before
    /// a reading, the last counts. After the flight's end it does nothing.
    ///
    /// # Errors
    ///
    /// [`FlyError::Command`] if a part of it is out of range, and [`FlyError::Flight`] unless the
    /// airframe flies the cascade, which alone has a pilot's modes.
    pub fn command(&mut self, command: PilotCommand) -> Result<(), FlyError> {
        command.check().map_err(FlyError::Command)?;
        if self.world.model().flight.controller().cascade().is_none() {
            return Err(FlyError::Flight(FlightError::Mode));
        }
        let command = Input::Pilot(command);
        let last = self.inputs.events().last();
        if self.finished() || last.is_some_and(|event| event.input == command) {
            return Ok(());
        }
        let period = u64::from(TICKS_PER_READING);
        let reading = self.tick().next_multiple_of(period);
        if last.is_none() {
            // Room for one command at every reading of the scenario, its last tick included.
            let readings = self.ticks.div_ceil(period) + 1;
            let room = usize::try_from(readings).unwrap_or(usize::MAX);
            self.inputs = InputLog::with_capacity(room);
        }
        Ok(self.inputs.record_held(reading, command)?)
    }

    /// Has the motors do what an autopilot outside the engine says, from this tick on until the next
    /// outputs, instead of the airframe's controller; of several at a tick, the last count. A pilot can
    /// take the flight over from it. After the flight's end it does nothing.
    ///
    /// # Errors
    ///
    /// [`FlyError::Output`] if one of them is out of range, and [`FlyError::Piloted`] once a pilot flies.
    pub fn drive(&mut self, outputs: &Actuators) -> Result<(), FlyError> {
        outputs.check().map_err(FlyError::Output)?;
        let given = Input::Autopilot(*outputs);
        match self.inputs.events().last().map(|event| event.input) {
            Some(Input::Pilot(_)) => return Err(FlyError::Piloted),
            Some(last) if last == given => return Ok(()),
            Some(Input::Autopilot(_)) => {}
            None => {
                // Room for other outputs at every tick, and for a pilot's command at the last.
                let room = usize::try_from(self.ticks).unwrap_or(usize::MAX);
                self.inputs = InputLog::with_capacity(room.saturating_add(1));
            }
        }
        if self.finished() {
            return Ok(());
        }
        Ok(self.inputs.record_held(self.tick(), given)?)
    }

    /// Gives the flight `input`, as [`Session::command`] or [`Session::drive`].
    ///
    /// # Errors
    ///
    /// As those.
    pub fn give(&mut self, input: Input) -> Result<(), FlyError> {
        match input {
            Input::Pilot(command) => self.command(command),
            Input::Autopilot(outputs) => self.drive(&outputs),
        }
    }

    /// What a pilot or an autopilot has given the flight so far, each with the tick it took effect at.
    #[must_use]
    pub const fn inputs(&self) -> &InputLog<Input> {
        &self.inputs
    }

    /// Where a piloted flight came down, once it has.
    #[must_use]
    pub const fn touchdown(&self) -> Option<Touchdown> {
        self.touchdown
    }

    /// The flight so far, as recorded: whole ticks and samples up to now.
    #[must_use]
    pub fn flown(&self) -> Flown {
        let contacts = self.world.model().flight.contacts();
        self.observer
            .flown(self.tick(), self.state_hash(), contacts)
    }

    /// Advances by `ticks`, or by as many as are left, and returns how many were flown. Allocates
    /// nothing.
    ///
    /// # Errors
    ///
    /// [`FlyError::State`] with an [`EngineError::Numerical`] naming the first field of the
    /// [`Session::snapshot`] that is not finite. The session stays at that tick, and every later
    /// call gives the same error.
    pub fn step(&mut self, ticks: u32) -> Result<u32, FlyError> {
        self.check()?;
        for flown in 0..ticks {
            if self.finished() {
                return Ok(flown);
            }
            self.tick_once()?;
            self.check()?;
        }
        Ok(ticks)
    }

    /// One tick: a command that is due, the step, and what is recorded after it.
    fn tick_once(&mut self) -> Result<(), FlyError> {
        let tick = self.tick();
        let due = self.inputs.events().last();
        if let Some(event) = due.filter(|event| event.tick == tick) {
            let flight = &mut self.world.model_mut().flight;
            match event.input {
                Input::Pilot(command) => flight.ask(command).map_err(FlyError::Flight)?,
                Input::Autopilot(outputs) => flight.drive(outputs.motors),
            }
        }
        let before = self.rotor_speeds_rad_s();
        self.world.step();
        let after = self.rotor_speeds_rad_s();
        turn(&mut self.rotor_angles_rad, before, after, TICK_S);
        self.watch_ground();
        self.observe()
    }

    /// Takes a checkpoint, a sample and the assertions' measurements, whichever are due.
    fn observe(&mut self) -> Result<(), FlyError> {
        self.world.checkpoint(&mut self.observer.checkpoints)?;
        let clock = self.world.clock();
        let (time_s, body) = (clock.time_s(), &self.world.current().body);
        let contacts = self.world.model().flight.contacts();
        self.observer.note_contact(time_s, contacts)?;
        let load = contacts.and_then(Contacts::load);
        self.observer
            .note_load(clock.tick(), time_s, load.zip(body.to_state()))?;
        self.observer.observe(clock.tick(), time_s, body, |check| {
            measure(check, (body, load), &self.trajectory, time_s)
        })
    }

    /// Ends a piloted flight that has come down to height 0, if there is no ground to stand on.
    fn watch_ground(&mut self) {
        let flight = &self.world.model().flight;
        if flight.pilot().is_none() || flight.contacts().is_some_and(Contacts::has_ground) {
            return;
        }
        let body = &self.world.current().body;
        let height_m = -body.position.z;
        self.airborne = self.airborne || height_m.total_cmp(&CLEAR_M).is_gt();
        let floor_m = if self.airborne { 0.0 } else { -CLEAR_M };
        if height_m <= floor_m {
            let speed_m_s = body.velocity.norm();
            let tick = self.tick();
            self.ticks = tick;
            self.touchdown = Some(Touchdown { tick, speed_m_s });
        }
    }

    fn rotor_speeds_rad_s(&self) -> [f64; ROTORS] {
        let speeds = self.world.current().power.speeds;
        speeds.map(|speed| speed.speed_rad_s)
    }

    /// An error if the state is not finite.
    fn check(&self) -> Result<(), FlyError> {
        check_finite(&self.snapshot()).map_err(FlyError::State)
    }

    /// The state now, the ESC commands held over the last tick, and how far the rotors have turned.
    #[must_use]
    pub fn snapshot(&self) -> Snapshot {
        let state = self.world.current();
        let flight = &self.world.model().flight;
        snapshot(&Moment {
            time_s: self.world.clock().time_s(),
            body: &state.body,
            rotor_speeds_rad_s: self.rotor_speeds_rad_s(),
            commands: flight.commands(),
            bus: flight.plant().bus(state),
            charge_drawn_a_s: state.power.battery.charge_drawn_a_s,
            rotor_angles_rad: self.rotor_angles_rad,
            surfaces_rad: [0.0; MAX_SURFACES],
        })
    }

    /// Where the rotors carry their thrust now, computed when asked for.
    #[must_use]
    pub fn loading(&self, carriers: &Carriers) -> Loading {
        let plant = self.world.model().flight.plant();
        rotor_loading(plant, self.world.current(), carriers)
    }

    /// What the sensors read now, if they run.
    #[must_use]
    pub fn readings(&self) -> Option<&Readings> {
        self.world.model().flight.sensing().map(Sensing::readings)
    }

    /// What the instruments show now, computed when asked for.
    #[must_use]
    pub fn telemetry(&self) -> Telemetry {
        telemetry(&self.world.model().flight, self.world.current())
    }

    /// The ticks flown.
    #[must_use]
    pub const fn tick(&self) -> u64 {
        self.world.clock().tick()
    }

    /// True at the scenario's end, or where a piloted flight came down.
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
    fly_recorded(
        scenario,
        airframe,
        &InputLog::with_capacity(0),
        scenario.ticks,
    )
}

/// Flies `scenario` as [`fly`] does, for `ticks` or to its end, giving it each of `inputs` at its
/// tick.
///
/// # Errors
///
/// As [`fly`], and as [`Session::command`] and [`Session::drive`] for an input that cannot be flown.
pub fn fly_recorded<'a>(
    scenario: &Scenario,
    craft: impl Into<Craft<'a>>,
    inputs: &InputLog<Input>,
    ticks: u64,
) -> Result<Flown, FlyError> {
    let mut session = Session::new(scenario, craft)?;
    let mut replay = Replay::new(inputs);
    for _ in 0..ticks {
        if session.finished() {
            break;
        }
        for event in replay.due(session.tick()) {
            session.give(event.input)?;
        }
        session.tick_once()?;
    }
    Ok(session.flown())
}

/// What is recorded and checked as a run goes.
pub(crate) struct Observer {
    checkpoints: Checkpoints,
    sampler: Rate,
    log: ColumnLog,
    contacts: Option<ColumnLog>,
    load: Option<ColumnLog>,
    verdicts: Vec<Verdict>,
}

impl Observer {
    /// Ready for a run of `ticks` that must show `assertions`, with or without contacts and a load.
    pub(crate) fn new(
        ticks: u64,
        assertions: &[Assertion],
        has_contacts: bool,
        has_load: bool,
    ) -> Result<Self, FlyError> {
        let checkpoint_rate = Rate::new(PHYSICS_HZ, CHECKPOINT_HZ)?;
        let sampler = Rate::new(PHYSICS_HZ, SAMPLE_HZ)?;
        let every_tick = Rate::new(PHYSICS_HZ, PHYSICS_HZ)?;
        let verdicts = assertions
            .iter()
            .map(|assertion| Verdict {
                assertion: *assertion,
                worst: f64::NAN,
                worst_s: f64::NAN,
            })
            .collect();
        Ok(Self {
            checkpoints: Checkpoints::new(checkpoint_rate, due_on(ticks, checkpoint_rate)),
            sampler,
            log: ColumnLog::new(&CHANNELS, due_on(ticks, sampler)),
            contacts: has_contacts
                .then(|| ColumnLog::new(&CONTACT_CHANNELS, due_on(ticks, every_tick))),
            load: has_load.then(|| ColumnLog::new(&LOAD_CHANNELS, due_on(ticks, sampler))),
            verdicts,
        })
    }

    /// Where the run's checkpoints go.
    pub(crate) const fn checkpoints_mut(&mut self) -> &mut Checkpoints {
        &mut self.checkpoints
    }

    /// What was recorded by `ticks`, where the fingerprint is `final_hash`, and the crashes in
    /// `contacts`.
    pub(crate) fn flown(&self, ticks: u64, final_hash: u64, contacts: Option<&Contacts>) -> Flown {
        let crashes = contacts.and_then(Contacts::crash_log);
        Flown {
            ticks,
            checkpoints: self.checkpoints.records().to_vec(),
            final_hash,
            log: self.log.clone(),
            contacts: self.contacts.clone(),
            load: self.load.clone(),
            crashes: crashes.map(CrashLog::crashes).unwrap_or_default(),
            verdicts: self.verdicts.clone(),
        }
    }

    /// Logs how the ground's impulses of the last step were found, if it took part in it.
    pub(crate) fn note_contact(
        &mut self,
        time_s: f64,
        contact: Option<&Contacts>,
    ) -> Result<(), FlyError> {
        let row = contact.and_then(|ground| ground.row(time_s));
        if let Some((log, row)) = self.contacts.as_mut().zip(row) {
            log.push(&row)?;
        }
        Ok(())
    }

    /// Logs the load under a vehicle in the state beside it if a sample is due.
    fn note_load(
        &mut self,
        tick: u64,
        time_s: f64,
        load: Option<(&Slung, RigidBodyState)>,
    ) -> Result<(), FlyError> {
        let due = load.filter(|_| self.sampler.is_due(tick));
        if let Some((log, (own, vehicle))) = self.load.as_mut().zip(due) {
            log.push(&own.row(time_s, &vehicle))?;
        }
        Ok(())
    }

    /// Logs the state if a sample is due, and has every assertion whose window covers the tick
    /// measured.
    pub(crate) fn observe(
        &mut self,
        tick: u64,
        time_s: f64,
        body: &RigidBodyCoordinates,
        measured: impl Fn(Check) -> f64,
    ) -> Result<(), FlyError> {
        if self.sampler.is_due(tick) {
            self.log.push(&state_row(time_s, body))?;
        }
        for verdict in &mut self.verdicts {
            let assertion = verdict.assertion;
            if (assertion.from_tick..=assertion.to_tick).contains(&tick) {
                note(verdict, measured(assertion.check), time_s);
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

/// The value `check` limits, in its unit, for the state `body` and what hangs from it at `time_s`; infinite if the
/// state is not finite, and for a route's checks, which a scenario file cannot ask for.
fn measure(
    check: Check,
    (body, load): (&RigidBodyCoordinates, Option<&Slung>),
    trajectory: &Trajectory,
    time_s: f64,
) -> f64 {
    let Some(state) = body.to_state() else {
        return f64::INFINITY;
    };
    let value = match check {
        Check::Tracking { .. } => (state.position_m - trajectory.sample(time_s).position_m).norm(),
        Check::Tilt { .. } => tilt_deg(&state),
        Check::Swing { .. } => load.map_or(f64::INFINITY, |own| own.swing_deg(&state)),
        Check::Position { at_m, .. } => (state.position_m - at_m).norm(),
        Check::CrossTrack { .. } | Check::Height { .. } | Check::Airspeed { .. } => f64::INFINITY,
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
