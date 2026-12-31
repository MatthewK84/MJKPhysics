//! A multirotor flown by the cascaded controller
//! ([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)) or the geometric controller
//! ([#27](https://github.com/MatthewK84/MJKPhysics/issues/27)): the vehicle plant, the
//! controller at its loop rates, the allocator and the ESCs, as one model for the world loop.
//!
//! On each tick, before the step, reading the true state at its start:
//!
//! 1. the cascade's outer loops (position, velocity, thrust vector) run if due, at
//!    [`OUTER_HZ`];
//! 2. the cascade's attitude loop runs if due, at [`ATTITUDE_HZ`];
//! 3. the cascade's rate loop, or the whole geometric controller, runs if due, at [`RATE_HZ`],
//!    and the allocator turns its wrench into ESC commands at the bus voltage; what it had to
//!    cut is fed back to the cascade's loops;
//! 4. every ESC takes its command and gives the duty cycle the plant holds for the step.
//!
//! In wind ([#54](https://github.com/MatthewK84/MJKPhysics/issues/54)) the air at the vehicle is also
//! found on each tick and held for the step. The controllers are not told of it.
//!
//! A load on a rope ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)) moves with the vehicle in
//! [`Contacts`]. The controllers know its mass while it pulls, and damp its swing if asked to.
//!
//! The battery's cutoff is checked after each step.

use std::fmt;

use mjk_aero::propulsion::{CutoffEvent, EscState, MotorSpeed};
use mjk_control::allocation::Wrench;
use mjk_control::multirotor::{
    Cascade, Feedback, FlatOutput, GainError, Gains, Geometric, GeometricGains, Mode, Pilot,
    PilotCommand, VehicleLimits, damp_swing, reference_for, tracks,
};
use mjk_dynamics::{Clock, Model, Rate, RateError, RigidBodyCoordinates, RigidBodyState};
use mjk_env::wind::{WindField, WindSample};
use mjk_env::{Air, G0_M_S2};
use mjk_math::{Body, Rotation, StateHash, StateHasher, Vec3, World};

use super::Craft;
use super::contacts::Contacts;
use super::faults::{FaultError, Faults, Parts};
use super::plant::{PlantError, PlantState, VehiclePlant};
use super::sensing::{Instant, Sensing};
use super::slung::Slung;
use crate::allocator::{Allocator, AllocatorError};
use crate::config::{Airframe, CASCADED_PID, Fault, GEOMETRIC_SE3, RotorChoice};
use crate::rotor_inflow::VehicleInflow;

/// The rate loop's rate, Hz.
pub const RATE_HZ: u32 = 500;
/// The attitude loop's rate, Hz.
pub const ATTITUDE_HZ: u32 = 250;
/// The position and velocity loops' rate, Hz.
pub const OUTER_HZ: u32 = 50;

/// Fixed-point passes that settle the hover's duty cycle against the bus voltage it draws.
const HOVER_PASSES: u32 = 60;

/// How long a vehicle that lands has to touch the ground until its motors stop, s.
const LANDED_S: f64 = 0.2;

/// How far below its most a thrust the allocator rounds to full may fall, as a fraction.
const FULL_ROUNDING: f64 = 1e-12;

/// Why a flight could not be built.
#[derive(Clone, Debug, PartialEq)]
pub enum FlightError {
    /// The plant could not be built.
    Plant(PlantError),
    /// The allocator could not be built, or could not find the hover.
    Allocator(AllocatorError),
    /// The airframe names a controller other than the one asked for, or one there is not.
    Controller {
        /// The kind it names.
        kind: String,
    },
    /// The geometric controller was asked to fly acro, angle or altitude hold, or a pilot's
    /// commands, which only the cascade flies.
    Mode,
    /// A gain in the airframe file cannot be used.
    Gain(GainError),
    /// A loop rate does not divide the physics rate.
    Rate(RateError),
}

impl fmt::Display for FlightError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Plant(error) => write!(f, "{error}"),
            Self::Allocator(error) => write!(f, "{error}"),
            Self::Controller { kind } => write!(
                f,
                "the airframe's controller is `{kind}`, not `{CASCADED_PID}` or \
                 `{GEOMETRIC_SE3}` as asked"
            ),
            Self::Mode => write!(
                f,
                "the geometric controller flies positions, velocities, missions and \
                 trajectories; acro, angle, altitude hold and a pilot need `{CASCADED_PID}`"
            ),
            Self::Gain(error) => write!(f, "{error}"),
            Self::Rate(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for FlightError {}

/// The cascade's gains for `airframe`: the defaults, with every gain its `[controller]` table
/// names.
///
/// # Errors
///
/// [`FlightError::Controller`] for a controller other than the cascade, and
/// [`FlightError::Gain`] for a gain the cascade does not have or cannot use.
pub fn gains_for(airframe: &Airframe) -> Result<Gains, FlightError> {
    let Some(controller) = &airframe.controller else {
        return Ok(Gains::default());
    };
    if controller.kind != CASCADED_PID {
        return Err(FlightError::Controller {
            kind: controller.kind.clone(),
        });
    }
    controller
        .gains
        .iter()
        .try_fold(Gains::default(), |gains, (name, value)| {
            gains.with(name, *value)
        })
        .map_err(FlightError::Gain)
}

/// The geometric controller's gains for `airframe`: the defaults, with every gain its
/// `[controller]` table names.
///
/// # Errors
///
/// [`FlightError::Controller`] for a controller other than the geometric one, and
/// [`FlightError::Gain`] for a gain it does not have or cannot use.
pub fn geometric_gains_for(airframe: &Airframe) -> Result<GeometricGains, FlightError> {
    let Some(controller) = &airframe.controller else {
        return Ok(GeometricGains::default());
    };
    if controller.kind != GEOMETRIC_SE3 {
        return Err(FlightError::Controller {
            kind: controller.kind.clone(),
        });
    }
    controller
        .gains
        .iter()
        .try_fold(GeometricGains::default(), |gains, (name, value)| {
            gains.with(name, *value)
        })
        .map_err(FlightError::Gain)
}

/// The controller `airframe` names, with its gains: the cascade if it names none.
///
/// # Errors
///
/// [`FlightError::Controller`] for a kind that is neither controller, and
/// [`FlightError::Gain`] for a gain the controller does not have or cannot use.
pub fn controller_for(airframe: &Airframe) -> Result<FlightController, FlightError> {
    let kind = airframe
        .controller
        .as_ref()
        .map(|controller| controller.kind.as_str());
    if kind == Some(GEOMETRIC_SE3) {
        return Ok(FlightController::Geometric(Geometric::new(
            geometric_gains_for(airframe)?,
        )));
    }
    Ok(FlightController::Cascade(Cascade::new(gains_for(
        airframe,
    )?)))
}

/// The controller that flies the vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
#[expect(
    clippy::large_enum_variant,
    reason = "one controller per vehicle, held by value and copied with it"
)]
pub enum FlightController {
    /// The cascade, PX4's structure.
    Cascade(Cascade),
    /// The geometric controller on SE(3).
    Geometric(Geometric),
}

impl FlightController {
    /// The cascade, if it flies.
    #[must_use]
    pub const fn cascade(&self) -> Option<&Cascade> {
        match self {
            Self::Cascade(cascade) => Some(cascade),
            Self::Geometric(_) => None,
        }
    }

    /// The geometric controller, if it flies.
    #[must_use]
    pub const fn geometric(&self) -> Option<&Geometric> {
        match self {
            Self::Geometric(geometric) => Some(geometric),
            Self::Cascade(_) => None,
        }
    }

    /// The attitude it holds, if what it flies has one.
    #[must_use]
    pub const fn attitude_setpoint(&self) -> Option<Rotation<World, Body>> {
        match self {
            Self::Cascade(cascade) => cascade.attitude_setpoint(),
            Self::Geometric(geometric) => geometric.attitude_setpoint(),
        }
    }

    /// The body rates it holds, rad/s. The geometric controller has no rate loop of its own.
    #[must_use]
    pub const fn rate_setpoint(&self) -> Option<Vec3<Body>> {
        match self {
            Self::Cascade(cascade) => Some(cascade.rate_setpoint()),
            Self::Geometric(_) => None,
        }
    }

    /// True if this controller flies `mode`.
    #[must_use]
    pub fn flies(&self, mode: &Mode) -> bool {
        match (self, mode) {
            (Self::Geometric(_), Mode::Hold(setpoint)) => tracks(setpoint),
            _ => true,
        }
    }
}

/// The loops' schedules.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Schedule {
    rate: Rate,
    attitude: Rate,
    outer: Rate,
}

/// Notices when a mission's landing is over, and stops the motors.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Landing {
    /// When its descent starts, s.
    from_s: f64,
    /// How long it has touched the ground on end since, s.
    touching_s: f64,
}

impl Landing {
    fn is_over(&self) -> bool {
        self.touching_s >= LANDED_S
    }

    /// Counts a step of `dt_s` that ended at `time_s`. The motors do not start again.
    fn count(&mut self, time_s: f64, dt_s: f64, is_touching: bool) {
        if self.is_over() {
            return;
        }
        self.touching_s = if is_touching && time_s >= self.from_s {
            self.touching_s + dt_s
        } else {
            0.0
        };
    }
}

/// A multirotor with `N` rotors under the cascaded controller.
#[derive(Clone, Debug, PartialEq)]
pub struct Flight<const N: usize> {
    plant: VehiclePlant<N>,
    wind: Option<WindField>,
    contacts: Option<Contacts>,
    sensing: Option<Box<Sensing>>,
    landing: Option<Landing>,
    allocator: Allocator,
    controller: FlightController,
    mode: Mode,
    /// Flies instead of `mode` once there is one.
    pilot: Option<Pilot>,
    /// An autopilot's outputs, which fly instead of the controller once there are any.
    driven: Option<[f64; N]>,
    schedule: Schedule,
    escs: Vec<EscState>,
    commands: [f64; N],
    /// Where the controller was last told to be, if it was told a place.
    position_setpoint: Option<Vec3<World>>,
    limits: VehicleLimits,
    feedback: Feedback,
    wrench: Wrench,
    full_thrust: bool,
    refused: Option<AllocatorError>,
    cutoff: Option<CutoffEvent>,
    faults: Faults<N>,
}

impl<const N: usize> Flight<N> {
    /// The airframe flown in `mode`, every rotor with the tier and inflow of `choice`, or else
    /// those its propeller names, in `air`, at `physics_hz`, by the controller its file names, with its gains. Its rotors
    /// are stopped until [`Flight::hover_at`] or the first step.
    ///
    /// # Errors
    ///
    /// A [`FlightError`] if the plant, the allocator or the gains cannot be built, a loop rate
    /// does not divide `physics_hz`, or the controller does not fly `mode`.
    pub fn from_airframe<'a>(
        craft: impl Into<Craft<'a>>,
        choice: impl Into<RotorChoice>,
        air: Air,
        physics_hz: u32,
        mode: Mode,
    ) -> Result<Self, FlightError> {
        let craft = craft.into();
        let controller = controller_for(craft.design)?;
        Self::with_controller(craft, controller, choice, air, physics_hz, mode)
    }

    /// The airframe flown by `controller` in `mode`, whatever its file names, as
    /// [`Flight::from_airframe`] otherwise.
    ///
    /// # Errors
    ///
    /// A [`FlightError`] if the plant or the allocator cannot be built, a loop rate does not
    /// divide `physics_hz`, or `controller` does not fly `mode`.
    pub fn with_controller<'a>(
        craft: impl Into<Craft<'a>>,
        controller: FlightController,
        choice: impl Into<RotorChoice>,
        air: Air,
        physics_hz: u32,
        mode: Mode,
    ) -> Result<Self, FlightError> {
        if !controller.flies(&mode) {
            return Err(FlightError::Mode);
        }
        let Craft { airframe, design } = craft.into();
        let plant = VehiclePlant::from_airframe(airframe, choice, air, physics_hz)
            .map_err(FlightError::Plant)?;
        let allocator = Allocator::from_airframe(design).map_err(FlightError::Allocator)?;
        let schedule = Schedule {
            rate: Rate::new(physics_hz, RATE_HZ).map_err(FlightError::Rate)?,
            attitude: Rate::new(physics_hz, ATTITUDE_HZ).map_err(FlightError::Rate)?,
            outer: Rate::new(physics_hz, OUTER_HZ).map_err(FlightError::Rate)?,
        };
        let escs = plant.escs().iter().map(|esc| esc.start(0.0)).collect();
        let limits = VehicleLimits {
            mass_kg: design.mass.mass_kg(),
            inertia_kg_m2: design.mass.inertia_kg_m2(),
            max_thrust_n: 0.0,
            gravity_m_s2: G0_M_S2,
        };
        Ok(Self {
            plant,
            wind: None,
            contacts: None,
            sensing: None,
            landing: None,
            allocator,
            controller,
            mode,
            pilot: None,
            driven: None,
            schedule,
            escs,
            commands: [0.0; N],
            position_setpoint: None,
            limits,
            feedback: Feedback::default(),
            wrench: Wrench {
                thrust_n: 0.0,
                moment_b: Vec3::zero(),
            },
            full_thrust: false,
            refused: None,
            cutoff: None,
            faults: Faults::default(),
        })
    }

    /// The vehicle in steady hover at `position_w`, level, facing north: each rotor at the speed
    /// that carries its share of the weight, the ESCs at the duty cycle that holds it at the bus
    /// voltage that results, the battery's RC pair charged to that current, and the rotors'
    /// induced flow a hover's if it is a state. All this is what its controllers take for a hover: a
    /// craft that is not as designed starts a little out of it. Returns the state to start the world in.
    ///
    /// # Errors
    ///
    /// A [`FlightError::Allocator`] if the allocator refuses the hover.
    pub fn hover_at(&mut self, position_w: Vec3<World>) -> Result<PlantState<N>, FlightError> {
        let body = RigidBodyState::at_rest(position_w, Rotation::identity());
        let mut start = PlantState {
            body: RigidBodyCoordinates::from(body),
            power: mjk_aero::propulsion::PowerState::default(),
            inflow: VehicleInflow::default(),
        };
        let weight = Wrench {
            thrust_n: self.lifted().mass_kg * self.limits.gravity_m_s2,
            moment_b: Vec3::zero(),
        };
        let rc_ohm = self
            .plant
            .power()
            .pack()
            .cell()
            .rc()
            .map_or(0.0, |rc| rc.resistance_ohm());
        let mut duties = [0.0; N];
        for _ in 0..HOVER_PASSES {
            self.plant.set_duties(&duties);
            let bus = self.plant.bus(&start);
            let commands = self
                .allocator
                .commands(weight, bus.voltage_v)
                .map_err(FlightError::Allocator)?;
            for ((duty, speed), (command, held)) in duties
                .iter_mut()
                .zip(start.power.speeds.iter_mut())
                .zip(commands.duty.iter().zip(commands.speed_rad_s))
            {
                *duty = *command;
                *speed = MotorSpeed { speed_rad_s: held };
            }
            start.power.battery.rc_voltage_v = bus.current_a * rc_ohm;
        }
        let speeds = start.power.speeds.map(|speed| speed.speed_rad_s);
        start.inflow = self.plant.hover_inflow(&speeds);
        self.plant.set_duties(&duties);
        self.commands = duties;
        self.escs = self
            .plant
            .escs()
            .iter()
            .zip(&duties)
            .map(|(esc, duty)| esc.start(*duty))
            .collect();
        Ok(start)
    }

    /// The vehicle at rest at `body` with its rotors stopped and its battery rested. Returns the
    /// state to start the world in.
    #[must_use]
    pub fn stopped_at(&self, body: RigidBodyState) -> PlantState<N> {
        PlantState {
            body: RigidBodyCoordinates::from(body),
            power: mjk_aero::propulsion::PowerState::default(),
            inflow: VehicleInflow::default(),
        }
    }

    /// Stops the motors for good once the vehicle has touched the ground for 0.2 s on
    /// end, counted from `from_s`, when its descent starts. A pilot or an autopilot who has taken over keeps them.
    pub fn stop_when_landed(&mut self, from_s: f64) {
        self.landing = Some(Landing {
            from_s,
            touching_s: 0.0,
        });
    }

    /// True once the motors have stopped after a landing.
    #[must_use]
    pub fn has_landed(&self) -> bool {
        let is_own = self.pilot.is_none() && self.driven.is_none();
        is_own && self.landing.as_ref().is_some_and(Landing::is_over)
    }

    /// The wind it flies in, if there is any.
    #[must_use]
    pub const fn wind(&self) -> Option<&WindField> {
        self.wind.as_ref()
    }

    /// Flies in `wind` from the next tick on, starting `height_m` above the ground.
    pub fn set_wind(&mut self, wind: WindField, height_m: f64) {
        self.plant
            .set_wind(WindSample::steady(*wind.steady(), height_m));
        self.wind = Some(wind);
    }

    /// Reads the vehicle with `sensing` from the next tick on.
    pub fn set_sensing(&mut self, sensing: Sensing) {
        self.sensing = Some(Box::new(sensing));
    }

    /// The sensors, if they run.
    #[must_use]
    pub fn sensing(&self) -> Option<&Sensing> {
        self.sensing.as_deref()
    }

    /// Checks that the vehicle has what `fault` breaks.
    ///
    /// # Errors
    ///
    /// A [`FaultError`] if it does not.
    pub fn check_fault(&self, fault: &Fault) -> Result<(), FaultError> {
        Faults::check(&self.plant, self.sensing(), fault)
    }

    /// Breaks what `fault` says from the step that begins at `tick` on. A part that the vehicle does not
    /// have is left alone.
    pub fn fail(&mut self, fault: &Fault, tick: u64) {
        let parts = Parts {
            plant: &mut self.plant,
            sensing: self.sensing.as_deref_mut(),
            contacts: self.contacts.as_mut(),
        };
        self.faults.apply(fault, tick, parts);
    }

    /// Gives what can touch the vehicle.
    pub fn set_contacts(&mut self, contacts: Contacts) {
        self.contacts = Some(contacts);
    }

    /// What it touches, if it can touch anything.
    #[must_use]
    pub const fn contacts(&self) -> Option<&Contacts> {
        self.contacts.as_ref()
    }

    /// The plant.
    #[must_use]
    pub const fn plant(&self) -> &VehiclePlant<N> {
        &self.plant
    }

    /// The controller.
    #[must_use]
    pub const fn controller(&self) -> &FlightController {
        &self.controller
    }

    /// What the controller flies.
    #[must_use]
    pub const fn mode(&self) -> &Mode {
        &self.mode
    }

    /// Flies `mode` from the controller's next tick on, instead of a pilot if there was one.
    ///
    /// # Errors
    ///
    /// [`FlightError::Mode`] if the controller does not fly `mode`; the mode before is kept.
    pub fn set_mode(&mut self, mode: Mode) -> Result<(), FlightError> {
        if !self.controller.flies(&mode) {
            return Err(FlightError::Mode);
        }
        self.mode = mode;
        self.pilot = None;
        self.driven = None;
        Ok(())
    }

    /// Flies the pilot's `command` from the outer loops' next tick on, instead of the mode. It is
    /// the caller's to [check](PilotCommand::check).
    ///
    /// # Errors
    ///
    /// [`FlightError::Mode`] unless the cascade flies; what flew before is kept.
    pub fn ask(&mut self, command: PilotCommand) -> Result<(), FlightError> {
        if self.controller.cascade().is_none() {
            return Err(FlightError::Mode);
        }
        match &mut self.pilot {
            Some(pilot) => pilot.ask(command),
            None => self.pilot = Some(Pilot::new(command)),
        }
        self.driven = None;
        Ok(())
    }

    /// Gives the ESCs the commands `motors`, each from 0 to 1, from the next tick on until the next
    /// ones, instead of what the controller asks for: the outputs of an autopilot outside the engine.
    pub const fn drive(&mut self, motors: [f64; N]) {
        self.driven = Some(motors);
        self.pilot = None;
        self.position_setpoint = None;
    }

    /// True while an autopilot outside the engine drives the motors and the controller rests.
    #[must_use]
    pub const fn is_driven(&self) -> bool {
        self.driven.is_some()
    }

    /// The pilot, once one flies.
    #[must_use]
    pub const fn pilot(&self) -> Option<&Pilot> {
        self.pilot.as_ref()
    }

    /// The position the controller was last told to hold or to pass, world axes, m; none before it
    /// first runs, and while it is told something else, such as an angle.
    #[must_use]
    pub const fn position_setpoint(&self) -> Option<Vec3<World>> {
        self.position_setpoint
    }

    /// The wrench the rate loop asked for last.
    #[must_use]
    pub const fn wrench(&self) -> Wrench {
        self.wrench
    }

    /// What the allocator could not give on its last call.
    #[must_use]
    pub const fn feedback(&self) -> Feedback {
        self.feedback
    }

    /// True if the allocator's last call gave every rotor the most thrust it can hold.
    #[must_use]
    pub const fn at_full_thrust(&self) -> bool {
        self.full_thrust
    }

    /// The ESC commands, 0 to 1.
    #[must_use]
    pub const fn commands(&self) -> [f64; N] {
        self.commands
    }

    /// The allocator's last refusal, if any; the commands before it were kept.
    #[must_use]
    pub const fn refused(&self) -> Option<&AllocatorError> {
        self.refused.as_ref()
    }

    /// The battery's cutoff, once it has happened.
    #[must_use]
    pub const fn cutoff(&self) -> Option<CutoffEvent> {
        self.cutoff
    }

    /// The load that hangs from the vehicle, if one does.
    fn load(&self) -> Option<&Slung> {
        self.contacts.as_ref().and_then(Contacts::load)
    }

    /// The vehicle's limits, with the mass on its rope added to its own.
    fn lifted(&self) -> VehicleLimits {
        let carried_kg = self.load().map_or(0.0, Slung::carried_kg);
        VehicleLimits {
            mass_kg: self.limits.mass_kg + carried_kg,
            ..self.limits
        }
    }

    /// The loops due on `tick`, at `time_s`, for a vehicle in `state` on a bus at `bus_v`.
    fn control(&mut self, tick: u64, time_s: f64, state: &RigidBodyState, bus_v: f64) {
        let ceilings = self.allocator.max_thrust_n(bus_v);
        self.limits.max_thrust_n = ceilings.iter().take(N).sum();
        let limits = self.lifted();
        let swinging = self.load().and_then(|load| load.swinging(state));
        let damped = |setpoint| match &swinging {
            Some((ratio, load)) => damp_swing(setpoint, *ratio, load, limits.gravity_m_s2),
            None => setpoint,
        };
        let rate_due = self.schedule.rate.is_due(tick);
        let wrench = match &mut self.controller {
            FlightController::Cascade(cascade) => {
                if self.schedule.outer.is_due(tick) {
                    let setpoint = match &mut self.pilot {
                        Some(pilot) => pilot.setpoint(state, &limits, cascade.gains()),
                        None => self.mode.setpoint(state.position_m, time_s),
                    };
                    self.position_setpoint = setpoint.position_m();
                    let dt_s = 1.0 / f64::from(OUTER_HZ);
                    let setpoint = damped(setpoint);
                    cascade.outer(&setpoint, state, &limits, dt_s, self.feedback);
                }
                if self.schedule.attitude.is_due(tick) {
                    cascade.attitude(state);
                }
                let dt_s = 1.0 / f64::from(RATE_HZ);
                rate_due.then(|| cascade.rate(state, &limits, dt_s, self.feedback))
            }
            FlightController::Geometric(geometric) => rate_due.then(|| {
                let setpoint = self.mode.setpoint(state.position_m, time_s);
                self.position_setpoint = setpoint.position_m();
                let heading = state.q_wb.to_euler().yaw_rad;
                let setpoint = damped(setpoint);
                let reference = reference_for(&setpoint, state)
                    .unwrap_or_else(|| FlatOutput::hold(state.position_m, heading));
                geometric.update(&reference, state, &limits)
            }),
        };
        if let Some(wrench) = wrench {
            self.allocate(wrench, bus_v);
        }
    }

    /// The allocator's ESC commands for `wrench` on a bus at `bus_v`, and what it had to cut.
    fn allocate(&mut self, wrench: Wrench, bus_v: f64) {
        self.wrench = wrench;
        match self.allocator.commands(wrench, bus_v) {
            Ok(commands) => {
                let allocation = commands.allocation;
                let moved = allocation.achieved.thrust_n - wrench.thrust_n;
                self.feedback = Feedback {
                    roll_pitch_cut: allocation.roll_pitch_scale < 1.0,
                    yaw_cut: allocation.yaw_scale < 1.0,
                    thrust_cut: moved.abs() > 1e-9 * wrench.thrust_n.abs().max(1.0),
                };
                self.full_thrust = allocation
                    .thrust_n
                    .iter()
                    .zip(commands.max_thrust_n)
                    .take(N)
                    .all(|(thrust, most)| *thrust >= most * (1.0 - FULL_ROUNDING));
                for (command, duty) in self.commands.iter_mut().zip(commands.duty) {
                    *command = duty;
                }
                self.refused = None;
            }
            Err(error) => self.refused = Some(error),
        }
    }
}

impl<const N: usize> Model for Flight<N> {
    type System = VehiclePlant<N>;

    fn system(&self) -> &VehiclePlant<N> {
        &self.plant
    }

    fn update(&mut self, clock: &Clock, y: &PlantState<N>) {
        if let Some(contacts) = &mut self.contacts {
            contacts.begin(&y.body);
        }
        if let Some(sensing) = &mut self.sensing {
            sensing.begin(&y.body);
        }
        if let Some(state) = y.body.to_state() {
            if let Some(wind) = &mut self.wind {
                let height_m = -state.position_m.z;
                let sample = wind.step(clock.time_s(), height_m, state.velocity_m_s);
                self.plant.set_wind(sample);
            }
            if self.driven.is_none() {
                let bus_v = self.plant.bus(y).voltage_v;
                self.control(clock.tick(), clock.time_s(), &state, bus_v);
            }
        }
        if let Some(motors) = self.driven {
            self.commands = motors;
        }
        if self.has_landed() {
            self.commands = [0.0; N];
        }
        let mut duties = self.commands;
        for ((duty, esc), command) in duties.iter_mut().zip(&mut self.escs).zip(self.commands) {
            *duty = esc.update(command);
        }
        self.plant.set_duties(&duties);
        self.plant
            .release_undriven(&self.faults.driven(clock.tick()));
    }

    fn after_step(&mut self, clock: &Clock, y: &mut PlantState<N>) {
        if let Some(contacts) = &mut self.contacts {
            contacts.finish(&mut y.body, clock.dt_s());
            let times = (clock.time_s(), clock.dt_s());
            let mut speeds = y.power.speeds.map(|speed| speed.speed_rad_s);
            contacts.crash(times, &mut y.body, &mut speeds);
            if let Some(breakage) = contacts.breakage() {
                self.plant.lose(breakage);
            }
            y.power.speeds = speeds.map(|speed_rad_s| MotorSpeed { speed_rad_s });
            let is_touching = contacts.is_grounded();
            if let Some(landing) = &mut self.landing {
                landing.count(clock.time_s(), clock.dt_s(), is_touching);
            }
        }
        if let Some(event) = self.plant.check_cutoff(clock.time_s(), y) {
            self.cutoff = Some(event);
        }
        if let Some(sensing) = &mut self.sensing {
            let speeds = y.power.speeds.map(|speed| speed.speed_rad_s);
            sensing.finish(&Instant {
                clock,
                body: &y.body,
                gravity_w: self.plant.gravity_m_s2(),
                air: self.plant.air(),
                through_air_w: self.plant.through_air_w(y.body.velocity),
                speeds_rad_s: &speeds,
                current_a: self.plant.bus(y).current_a,
                contacts: self.contacts.as_ref(),
            });
        }
    }
}

impl<const N: usize> StateHash for Flight<N> {
    /// The plant's held duty cycles and cutoff latch, the commands, and the wind,
    /// the ground and the sensors if there are any.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.plant.hash_state(hasher);
        for command in &self.commands {
            command.hash_state(hasher);
        }
        if let Some(wind) = &self.wind {
            wind.hash_state(hasher);
        }
        if let Some(contacts) = &self.contacts {
            contacts.hash_state(hasher);
        }
        if let Some(landing) = &self.landing {
            landing.touching_s.hash_state(hasher);
        }
        if let Some(sensing) = &self.sensing {
            sensing.hash_state(hasher);
        }
    }
}
