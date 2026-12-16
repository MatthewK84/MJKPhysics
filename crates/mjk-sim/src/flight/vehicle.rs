//! A multirotor flown by the cascaded controller
//! ([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)): the vehicle plant, the cascade
//! at its loop rates, the allocator and the ESCs, as one model for the world loop.
//!
//! On each tick, before the step, reading the true state at its start:
//!
//! 1. the outer loops (position, velocity, thrust vector) run if due, at [`OUTER_HZ`];
//! 2. the attitude loop runs if due, at [`ATTITUDE_HZ`];
//! 3. the rate loop runs if due, at [`RATE_HZ`], and the allocator turns its wrench into ESC
//!    commands at the bus voltage; what it had to cut is fed back to the loops;
//! 4. every ESC takes its command and gives the duty cycle the plant holds for the step.
//!
//! The battery's cutoff is checked after each step.

use std::fmt;

use mjk_aero::propulsion::{CutoffEvent, EscState, MotorSpeed};
use mjk_aero::rotor::RotorTier;
use mjk_control::allocation::Wrench;
use mjk_control::multirotor::{Cascade, Feedback, GainError, Gains, Mode, VehicleLimits};
use mjk_dynamics::{Clock, Model, Rate, RateError, RigidBodyCoordinates, RigidBodyState};
use mjk_env::{Air, G0_M_S2};
use mjk_math::{Rotation, StateHash, StateHasher, Vec3, World};

use super::plant::{PlantError, PlantState, VehiclePlant};
use crate::allocator::{Allocator, AllocatorError};
use crate::config::{Airframe, CASCADED_PID};

/// The rate loop's rate, Hz.
pub const RATE_HZ: u32 = 500;
/// The attitude loop's rate, Hz.
pub const ATTITUDE_HZ: u32 = 250;
/// The position and velocity loops' rate, Hz.
pub const OUTER_HZ: u32 = 50;

/// Fixed-point passes that settle the hover's duty cycle against the bus voltage it draws.
const HOVER_PASSES: u32 = 60;

/// Why a flight could not be built.
#[derive(Clone, Debug, PartialEq)]
pub enum FlightError {
    /// The plant could not be built.
    Plant(PlantError),
    /// The allocator could not be built, or could not find the hover.
    Allocator(AllocatorError),
    /// The airframe names a controller other than the cascade.
    Controller {
        /// The kind it names.
        kind: String,
    },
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
                "the airframe's controller is `{kind}`, not `{CASCADED_PID}`, which is the one \
                 there is"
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

/// The loops' schedules.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Schedule {
    rate: Rate,
    attitude: Rate,
    outer: Rate,
}

/// A multirotor with `N` rotors under the cascaded controller.
#[derive(Clone, Debug, PartialEq)]
pub struct Flight<const N: usize> {
    plant: VehiclePlant<N>,
    allocator: Allocator,
    controller: Cascade,
    mode: Mode,
    schedule: Schedule,
    escs: Vec<EscState>,
    commands: [f64; N],
    limits: VehicleLimits,
    feedback: Feedback,
    wrench: Wrench,
    refused: Option<AllocatorError>,
    cutoff: Option<CutoffEvent>,
}

impl<const N: usize> Flight<N> {
    /// The airframe flown in `mode`, every rotor at `tier` or at the tier its propeller names,
    /// in `air`, at `physics_hz`, with its gains from the airframe file. Its rotors are stopped
    /// until [`Flight::hover_at`] or the first step.
    ///
    /// # Errors
    ///
    /// A [`FlightError`] if the plant, the allocator or the gains cannot be built, or a loop
    /// rate does not divide `physics_hz`.
    pub fn from_airframe(
        airframe: &Airframe,
        tier: Option<RotorTier>,
        air: Air,
        physics_hz: u32,
        mode: Mode,
    ) -> Result<Self, FlightError> {
        let gains = gains_for(airframe)?;
        let plant = VehiclePlant::from_airframe(airframe, tier, air, physics_hz)
            .map_err(FlightError::Plant)?;
        let allocator = Allocator::from_airframe(airframe).map_err(FlightError::Allocator)?;
        let schedule = Schedule {
            rate: Rate::new(physics_hz, RATE_HZ).map_err(FlightError::Rate)?,
            attitude: Rate::new(physics_hz, ATTITUDE_HZ).map_err(FlightError::Rate)?,
            outer: Rate::new(physics_hz, OUTER_HZ).map_err(FlightError::Rate)?,
        };
        let escs = plant.escs().iter().map(|esc| esc.start(0.0)).collect();
        let limits = VehicleLimits {
            mass_kg: airframe.mass.mass_kg(),
            inertia_kg_m2: airframe.mass.inertia_kg_m2(),
            max_thrust_n: 0.0,
            gravity_m_s2: G0_M_S2,
        };
        Ok(Self {
            plant,
            allocator,
            controller: Cascade::new(gains),
            mode,
            schedule,
            escs,
            commands: [0.0; N],
            limits,
            feedback: Feedback::default(),
            wrench: Wrench {
                thrust_n: 0.0,
                moment_b: Vec3::zero(),
            },
            refused: None,
            cutoff: None,
        })
    }

    /// The vehicle in steady hover at `position_w`, level, facing north: each rotor at the speed
    /// that carries its share of the weight, the ESCs at the duty cycle that holds it at the bus
    /// voltage that results, and the battery's RC pair charged to that current. Returns the
    /// state to start the world in.
    ///
    /// # Errors
    ///
    /// A [`FlightError::Allocator`] if the allocator refuses the hover.
    pub fn hover_at(&mut self, position_w: Vec3<World>) -> Result<PlantState<N>, FlightError> {
        let body = RigidBodyState::at_rest(position_w, Rotation::identity());
        let mut start = PlantState {
            body: RigidBodyCoordinates::from(body),
            power: mjk_aero::propulsion::PowerState::default(),
        };
        let weight = Wrench {
            thrust_n: self.limits.mass_kg * self.limits.gravity_m_s2,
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

    /// The plant.
    #[must_use]
    pub const fn plant(&self) -> &VehiclePlant<N> {
        &self.plant
    }

    /// The controller.
    #[must_use]
    pub const fn controller(&self) -> &Cascade {
        &self.controller
    }

    /// What the controller flies.
    #[must_use]
    pub const fn mode(&self) -> &Mode {
        &self.mode
    }

    /// Flies `mode` from the next outer-loop tick on.
    pub fn set_mode(&mut self, mode: Mode) {
        self.mode = mode;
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

    /// The loops due on `tick` for a vehicle in `state` on a bus at `bus_v`.
    fn control(&mut self, tick: u64, state: &RigidBodyState, bus_v: f64) {
        let ceilings = self.allocator.max_thrust_n(bus_v);
        self.limits.max_thrust_n = ceilings.iter().take(N).sum();
        if self.schedule.outer.is_due(tick) {
            let setpoint = self.mode.setpoint(state.position_m);
            let dt_s = 1.0 / f64::from(OUTER_HZ);
            self.controller
                .outer(&setpoint, state, &self.limits, dt_s, self.feedback);
        }
        if self.schedule.attitude.is_due(tick) {
            self.controller.attitude(state);
        }
        if !self.schedule.rate.is_due(tick) {
            return;
        }
        let dt_s = 1.0 / f64::from(RATE_HZ);
        self.wrench = self
            .controller
            .rate(state, &self.limits, dt_s, self.feedback);
        match self.allocator.commands(self.wrench, bus_v) {
            Ok(commands) => {
                let allocation = commands.allocation;
                let moved = allocation.achieved.thrust_n - self.wrench.thrust_n;
                self.feedback = Feedback {
                    roll_pitch_cut: allocation.roll_pitch_scale < 1.0,
                    yaw_cut: allocation.yaw_scale < 1.0,
                    thrust_cut: moved.abs() > 1e-9 * self.wrench.thrust_n.abs().max(1.0),
                };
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
        if let Some(state) = y.body.to_state() {
            let bus_v = self.plant.bus(y).voltage_v;
            self.control(clock.tick(), &state, bus_v);
        }
        let mut duties = self.commands;
        for ((duty, esc), command) in duties.iter_mut().zip(&mut self.escs).zip(self.commands) {
            *duty = esc.update(command);
        }
        self.plant.set_duties(&duties);
    }

    fn after_step(&mut self, clock: &Clock, y: &mut PlantState<N>) {
        if let Some(event) = self.plant.check_cutoff(clock.time_s(), y) {
            self.cutoff = Some(event);
        }
    }
}

impl<const N: usize> StateHash for Flight<N> {
    /// The plant's held duty cycles and cutoff latch, and the commands.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.plant.hash_state(hasher);
        for command in &self.commands {
            command.hash_state(hasher);
        }
    }
}
