//! A fixed-wing aircraft as one system
//! ([#46](https://github.com/MatthewK84/MJKPhysics/issues/46)), Eqs. (FWP-1) to (FWP-8): its
//! rigid body, the air's loads on it, its propeller and motor, and its control surfaces.
//!
//! Inside every integrator stage the surfaces' deflections become elevator, aileron and rudder
//! (ACT-7), the propeller's loads are found at the stage's speed and airspeed (FWP-2), and the
//! airframe feels the air (FWA-8), the propeller (FWP-5) and gravity. The duty cycle and the
//! surfaces' commands are inputs held for the step. A step allocates nothing.
//!
//! In wind ([#54](https://github.com/MatthewK84/MJKPhysics/issues/54)) the air's motion is held for
//! the step too, Eqs. (FWP-9) and (FWP-10).

mod controlled;
mod propulsor;
mod state;

use std::fmt;

use crate::flight::launch::LaunchPush;
use mjk_aero::actuator::{ActuatorError, MAX_SURFACES, Mixer, Servo, ServoData, ServoState};
use mjk_aero::fixed_wing::{AeroLoads, Deflections, FixedWingAero, FixedWingError, FlightPoint};
use mjk_aero::propulsion::{BatteryError, Bus, CutoffEvent, EscState, PowerState};
use mjk_aero::rotor::RotorError;
use mjk_dynamics::mass::MassProperties;
use mjk_dynamics::{
    Clock, Coordinates, LieSystem, Loads, Model, RigidBodyCoordinates, RigidBodyState,
    RigidBodyTangent, StateDerivative, System, derivative,
};
use mjk_env::wind::WindSample;
use mjk_env::{Air, Gravity};
use mjk_math::so3::right_jacobian_inverse;
use mjk_math::{Body, Quat, StateHash, StateHasher, UnitQuat, Vec3, World};

pub use controlled::{AUTOPILOT_HZ, WING_HZ, WingFlight, WingMode, motion, wing_state};
pub use propulsor::{Propulsor, PropulsorChoice, Push, SpeedTier};
pub use state::{FixedWingState, FixedWingTangent, Servos};

use crate::config::{Airframe, ControlSurface, DriveError, FixedWing};
use crate::vehicle::{RotorLoading, VehicleError};

/// Why an aircraft could not be built from an airframe.
#[derive(Clone, Debug, PartialEq)]
pub enum AircraftError {
    /// The airframe has no wings.
    NoWings,
    /// The airframe has a `drag` of its own beside its coefficients.
    Drag,
    /// There is not exactly one propeller.
    Propellers {
        /// How many there are.
        found: usize,
    },
    /// The propeller has no motor.
    NoMotor,
    /// There is neither a battery nor a supply.
    NoSupply,
    /// A steady speed was asked for, or is all the data allow, without what it needs.
    Steady,
    /// The propeller's induced flow is a state, which a fixed-wing aircraft does not have.
    Inflow,
    /// The aerodynamic data are not usable.
    Aerodynamics(FixedWingError),
    /// A servo or the mix is not usable.
    Actuator(ActuatorError),
    /// The propeller's polynomials are not usable.
    Propeller(RotorError),
    /// The propeller's rotor tier could not be built.
    Rotor(VehicleError),
    /// The motor or ESC could not be built.
    Drive(DriveError),
    /// The battery could not be built.
    Battery(BatteryError),
}

impl fmt::Display for AircraftError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoWings => f.write_str("the airframe has no [fixed_wing] table"),
            Self::Drag => {
                f.write_str("a fixed-wing aircraft's drag is in its coefficients, not in [drag]")
            }
            Self::Propellers { found } => {
                write!(
                    f,
                    "a fixed-wing aircraft needs one propeller; found {found}"
                )
            }
            Self::NoMotor => f.write_str("the propeller has no motor to turn it"),
            Self::NoSupply => f.write_str("the airframe has no battery or supply for its motor"),
            Self::Steady => f.write_str(
                "a steady propeller speed needs polynomials and a supply of fixed voltage",
            ),
            Self::Inflow => {
                f.write_str("a fixed-wing aircraft's propeller cannot have dynamic inflow")
            }
            Self::Aerodynamics(error) => write!(f, "aerodynamics: {error}"),
            Self::Actuator(error) => write!(f, "control surfaces: {error}"),
            Self::Propeller(error) => write!(f, "propeller: {error}"),
            Self::Rotor(error) => write!(f, "{error}"),
            Self::Drive(error) => write!(f, "{error}"),
            Self::Battery(error) => write!(f, "battery: {error}"),
        }
    }
}

impl std::error::Error for AircraftError {}

/// A control surface's servo, if it has one, and its limits.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Surface {
    servo: Option<Servo>,
    min_rad: f64,
    max_rad: f64,
}

/// What a model holds for a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HeldInputs {
    /// The ESC's duty cycle, from 0 to 1.
    pub duty: f64,
    /// Each surface's commanded deflection, rad.
    pub surfaces_rad: [f64; MAX_SURFACES],
}

/// A fixed-wing aircraft with one propeller.
#[derive(Clone, Debug, PartialEq)]
pub struct FixedWingPlant {
    props: MassProperties,
    aero: FixedWingAero,
    propulsor: Propulsor,
    surfaces: [Surface; MAX_SURFACES],
    mixer: Mixer,
    held_rad: [f64; MAX_SURFACES],
    air: Air,
    wind: Option<WindSample>,
    launch: Option<LaunchPush>,
    gravity_m_s2: Vec3<World>,
}

/// Everything that acts on the aircraft at one instant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AircraftLoads {
    /// The air's part, with the airspeed and its angles.
    pub aero: AeroLoads,
    /// The propeller's part.
    pub push: Push,
    /// Elevator, aileron and rudder.
    pub deflections: Deflections,
    /// The sum about the center of mass, without gravity or the propeller's inertia.
    pub total: Loads,
}

/// The surfaces of `wing`, in order, and their mix.
fn surfaces_of(wing: &FixedWing) -> Result<([Surface; MAX_SURFACES], Mixer), ActuatorError> {
    let rows: Vec<[f64; 3]> = wing.control_surfaces.iter().map(|s| s.mix).collect();
    let mixer = Mixer::new(&rows)?;
    let mut surfaces = [Surface::default(); MAX_SURFACES];
    for (slot, surface) in surfaces.iter_mut().zip(&wing.control_surfaces) {
        *slot = Surface {
            servo: servo_of(wing, surface)?,
            min_rad: surface.min_rad,
            max_rad: surface.max_rad,
        };
    }
    Ok((surfaces, mixer))
}

/// The servo that drives `surface`, within the surface's limits.
fn servo_of(wing: &FixedWing, surface: &ControlSurface) -> Result<Option<Servo>, ActuatorError> {
    let found = surface.servo.as_ref().and_then(|key| wing.servos.get(key));
    found
        .map(|servo| {
            Servo::new(ServoData {
                natural_frequency_rad_s: servo.natural_frequency_rad_s,
                damping: servo.damping,
                deadband_rad: servo.deadband_rad,
                backlash_rad: servo.backlash_rad,
                min_rad: surface.min_rad,
                max_rad: surface.max_rad,
                max_rate_rad_s: surface.max_rate_rad_s,
            })
        })
        .transpose()
}

/// The rates of the aircraft's state.
struct Rates {
    body: StateDerivative,
    power: PowerState<1>,
    servos: Servos,
}

impl FixedWingPlant {
    /// The airframe's aircraft with the propulsion models of `choice`, in `air` that is still
    /// until [`FixedWingPlant::set_wind`], under standard gravity, with its ESC at `physics_hz`.
    /// The duty cycle and the surfaces' commands start at zero.
    ///
    /// # Errors
    ///
    /// An [`AircraftError`] if the airframe has no wings, not one powered propeller, or data a
    /// model refuses.
    pub fn from_airframe(
        airframe: &Airframe,
        choice: PropulsorChoice,
        air: Air,
        physics_hz: u32,
    ) -> Result<Self, AircraftError> {
        let wing = airframe.fixed_wing.as_ref().ok_or(AircraftError::NoWings)?;
        if airframe.drag.is_some() {
            return Err(AircraftError::Drag);
        }
        let aero = FixedWingAero::new(wing.reference, wing.coefficients)
            .map_err(AircraftError::Aerodynamics)?;
        let (surfaces, mixer) = surfaces_of(wing).map_err(AircraftError::Actuator)?;
        Ok(Self {
            props: airframe.mass,
            aero,
            propulsor: Propulsor::from_airframe(airframe, choice, physics_hz)?,
            surfaces,
            mixer,
            held_rad: [0.0; MAX_SURFACES],
            air,
            wind: None,
            launch: None,
            gravity_m_s2: Gravity::Standard.acceleration_w(0.0),
        })
    }

    /// The same aircraft under gravity of `gravity_m_s2`, world axes, to compare it with a
    /// source that rounds it.
    #[must_use]
    pub const fn with_gravity(mut self, gravity_m_s2: Vec3<World>) -> Self {
        self.gravity_m_s2 = gravity_m_s2;
        self
    }

    /// The mass properties.
    #[must_use]
    pub const fn props(&self) -> &MassProperties {
        &self.props
    }

    /// The aerodynamics.
    #[must_use]
    pub const fn aero(&self) -> &FixedWingAero {
        &self.aero
    }

    /// The propeller and motor.
    #[must_use]
    pub const fn propulsor(&self) -> &Propulsor {
        &self.propulsor
    }

    /// The mix of elevator, aileron and rudder into the surfaces.
    #[must_use]
    pub const fn mixer(&self) -> &Mixer {
        &self.mixer
    }

    /// The air.
    #[must_use]
    pub const fn air(&self) -> &Air {
        &self.air
    }

    /// The wind held for the step, if the air is not still.
    #[must_use]
    pub const fn wind(&self) -> Option<&WindSample> {
        self.wind.as_ref()
    }

    /// Holds `wind` for the next step.
    pub const fn set_wind(&mut self, wind: WindSample) {
        self.wind = Some(wind);
    }

    /// Holds a launcher's push, or none, for the next step.
    pub const fn set_launch(&mut self, push: Option<LaunchPush>) {
        self.launch = push;
    }

    /// Gravity, world axes, m/s².
    #[must_use]
    pub const fn gravity_m_s2(&self) -> Vec3<World> {
        self.gravity_m_s2
    }

    /// Each surface's lowest and highest deflection, rad; zero past the last.
    #[must_use]
    pub fn surface_limits_rad(&self) -> [(f64, f64); MAX_SURFACES] {
        self.surfaces
            .map(|surface| (surface.min_rad, surface.max_rad))
    }

    /// What is held for the step.
    #[must_use]
    pub fn held(&self) -> HeldInputs {
        HeldInputs {
            duty: self.propulsor.duty(),
            surfaces_rad: self.held_rad,
        }
    }

    /// Holds `inputs` for the next step.
    pub fn hold(&mut self, inputs: &HeldInputs) {
        self.propulsor.set_duty(inputs.duty);
        self.held_rad = inputs.surfaces_rad;
    }

    /// Each surface's deflection in state `y`, rad: its servo's, or without one its command
    /// within its limits.
    #[must_use]
    pub fn surfaces_rad(&self, y: &FixedWingState) -> [f64; MAX_SURFACES] {
        let mut angles = self.held_rad;
        let slots = angles.iter_mut().zip(&self.surfaces).zip(&y.servos.0);
        for ((angle, surface), servo_state) in slots {
            let direct = angle.clamp(surface.min_rad, surface.max_rad);
            *angle = surface
                .servo
                .map_or(direct, |servo| servo.deflection(servo_state));
        }
        angles
    }

    /// The servos at rest where the surfaces are at `surfaces_rad`.
    #[must_use]
    pub fn resting_servos(&self, surfaces_rad: &[f64; MAX_SURFACES]) -> Servos {
        let mut servos = Servos::default();
        let slots = servos.0.iter_mut().zip(&self.surfaces).zip(surfaces_rad);
        for ((slot, surface), angle) in slots.filter(|((_, surface), _)| surface.servo.is_some()) {
            let held = angle.clamp(surface.min_rad, surface.max_rad);
            *slot = ServoState::resting(held);
        }
        servos
    }

    /// The velocity through the air, Eq. (FWP-9), of an aircraft whose center of mass moves at
    /// `velocity_m_s` over the ground, world axes.
    #[must_use]
    pub fn through_air_w(&self, velocity_m_s: Vec3<World>) -> Vec3<World> {
        self.wind
            .map_or(velocity_m_s, |wind| velocity_m_s - wind.at(Vec3::zero()))
    }

    /// The turning through the air of an aircraft in `state`, body axes, Eq. (FWP-10).
    fn turning_b(&self, state: &RigidBodyState) -> Vec3<Body> {
        self.wind.map_or(state.omega_rad_s, |wind| {
            state.omega_rad_s - state.q_wb.inverse().rotate(wind.rotation_rad_s)
        })
    }

    /// The aircraft's loads in `state`, whose other parts are those of `y`, without gravity, the
    /// sum of Eqs. (FWA-8) and (FWP-5); none if a model refuses it.
    #[must_use]
    pub fn loads_in(&self, state: &RigidBodyState, y: &FixedWingState) -> Option<AircraftLoads> {
        let through_w = self.through_air_w(state.velocity_m_s);
        let velocity_b = state.q_wb.inverse().rotate(through_w);
        let airspeed = velocity_b.norm();
        let deflections = self.mixer.controls(&self.surfaces_rad(y));
        let speed = self.propulsor.speed_rad_s(&y.power, airspeed, &self.air);
        let push = self
            .propulsor
            .push(state, (speed, airspeed), &self.air, self.wind.as_ref())?;
        let aero = self.aero.loads(&FlightPoint {
            air_velocity_b: velocity_b,
            rates_b: self.turning_b(state),
            deflections,
            thrust_coefficient: push.propeller.thrust_coefficient,
            density_kg_m3: self.air.density_kg_m3,
        });
        Some(AircraftLoads {
            aero,
            push,
            deflections,
            total: Loads {
                force_w: state.q_wb.rotate(aero.force_b + push.force_b),
                moment_b: aero.moment_b + push.moment_b,
            },
        })
    }

    /// The velocity of the center of mass through the air in `state`, and the turning through it,
    /// body axes, Eqs. (FWP-9) and (FWP-10).
    #[must_use]
    pub fn through_air_b(&self, state: &RigidBodyState) -> [Vec3<Body>; 2] {
        let through_w = self.through_air_w(state.velocity_m_s);
        [
            state.q_wb.inverse().rotate(through_w),
            self.turning_b(state),
        ]
    }

    /// Where on its disk the propeller carries its thrust in `state` with `loads`; none if its model
    /// refuses the state.
    #[must_use]
    pub fn propeller_loading(
        &self,
        state: &RigidBodyState,
        loads: &AircraftLoads,
    ) -> Option<RotorLoading> {
        let [velocity_b, turning_b] = self.through_air_b(state);
        let hub_velocity_b = velocity_b + turning_b.cross(self.propulsor.hub_b());
        let air = (&self.air, self.wind.as_ref());
        self.propulsor
            .loading(state, &loads.push, air, hub_velocity_b)
    }

    /// The loads in state `y`; none if a model refuses it.
    #[must_use]
    pub fn loads(&self, y: &FixedWingState) -> Option<AircraftLoads> {
        self.loads_in(&y.body.to_state()?, y)
    }

    /// The propeller's speed in state `y`, rad/s.
    #[must_use]
    pub fn propeller_speed_rad_s(&self, y: &FixedWingState) -> f64 {
        let airspeed_m_s = self.through_air_w(y.body.velocity).norm();
        self.propulsor
            .speed_rad_s(&y.power, airspeed_m_s, &self.air)
    }

    /// The supply in state `y`, Eqs. (BAT-6) and (BAT-7); none if a model refuses the state.
    #[must_use]
    pub fn bus(&self, y: &FixedWingState) -> Option<Bus> {
        let speed_rad_s = self.loads(y)?.push.speed_rad_s;
        Some(self.propulsor.bus(&y.power, speed_rad_s))
    }

    /// Checks the battery's cutoff at `time_s`, Eq. (BAT-8); once per step, by the model.
    pub fn check_cutoff(&mut self, time_s: f64, y: &FixedWingState) -> Option<CutoffEvent> {
        self.propulsor.power_mut()?.check_cutoff(time_s, &y.power)
    }

    /// `y` after a step, its servos held to their limits, Eqs. (ACT-3) to (ACT-5); once per step,
    /// by the model.
    #[must_use]
    pub fn settle(&self, y: &FixedWingState) -> FixedWingState {
        let mut settled = *y;
        for (state, surface) in settled.servos.0.iter_mut().zip(&self.surfaces) {
            if let Some(servo) = &surface.servo {
                *state = servo.settle(*state);
            }
        }
        settled
    }

    /// The servos' rates under the held commands, Eq. (ACT-1).
    fn servo_rates(&self, servos: &Servos) -> Servos {
        let mut rates = Servos::default();
        let slots = rates.0.iter_mut().zip(&self.surfaces);
        for ((rate, surface), (state, command)) in slots.zip(servos.0.iter().zip(&self.held_rad)) {
            if let Some(servo) = &surface.servo {
                *rate = servo.rate(*state, *command);
            }
        }
        rates
    }

    /// The rates in state `y`, Eq. (FWP-8); `None` when the state or a load is not usable.
    fn rates(&self, y: &FixedWingState) -> Option<Rates> {
        let state = y.body.to_state()?;
        let loads = self.loads_in(&state, y)?;
        let torque = loads.push.propeller.torque_n_m;
        let (power, inertial_b) = self.propulsor.turn(&y.power, torque, state.omega_rad_s);
        let pushed_w = self
            .launch
            .map_or(Vec3::zero(), |push| push.force_w(state.position_m));
        let force_w = loads.total.force_w + self.gravity_m_s2 * self.props.mass_kg() + pushed_w;
        let moment_b = loads.total.moment_b + inertial_b;
        Some(Rates {
            body: derivative(&state, &self.props, force_w, moment_b),
            power,
            servos: self.servo_rates(&y.servos),
        })
    }
}

impl StateHash for FixedWingPlant {
    /// The held inputs and the battery's cutoff latch.
    fn hash_state(&self, hasher: &mut StateHasher) {
        let held = self.held();
        held.duty.hash_state(hasher);
        held.surfaces_rad.hash_state(hasher);
        if let Some(power) = self.propulsor.power() {
            power.hash_state(hasher);
        }
    }
}

impl System for FixedWingPlant {
    type Coordinates = FixedWingState;

    fn rate(&self, _: f64, y: &FixedWingState) -> FixedWingState {
        let Some(rates) = self.rates(y) else {
            return *y * f64::NAN;
        };
        // Eq. (INT-4): q̇ = ½ q ⊗ (0, ω), with the raw stage quaternion.
        let omega = Quat::pure(rates.body.omega_rad_s.to_array());
        FixedWingState {
            body: RigidBodyCoordinates {
                position: rates.body.velocity_m_s,
                velocity: rates.body.acceleration_m_s2,
                attitude: y.body.attitude * omega * 0.5,
                angular_velocity: rates.body.angular_acceleration_rad_s2,
            },
            power: rates.power,
            servos: rates.servos,
        }
    }
}

impl LieSystem for FixedWingPlant {
    type Tangent = FixedWingTangent;

    fn retract(&self, base: &FixedWingState, u: &FixedWingTangent) -> FixedWingState {
        // Eq. (INT-6): q = q₀ ⊗ Exp(θ), increments on the right (CONV-10).
        let turn = UnitQuat::exp(u.body.rotation.to_array()).quat();
        FixedWingState {
            body: RigidBodyCoordinates {
                position: base.body.position + u.body.position,
                velocity: base.body.velocity + u.body.velocity,
                attitude: base.body.attitude * turn,
                angular_velocity: base.body.angular_velocity + u.body.angular_velocity,
            },
            // A propeller that runs down stops: it does not turn back.
            power: (base.power + u.power).project(),
            servos: base.servos + u.servos,
        }
    }

    fn tangent_rate(
        &self,
        _: f64,
        base: &FixedWingState,
        u: &FixedWingTangent,
    ) -> FixedWingTangent {
        let Some(rates) = self.rates(&self.retract(base, u)) else {
            return *u * f64::NAN;
        };
        FixedWingTangent {
            body: RigidBodyTangent {
                position: rates.body.velocity_m_s,
                velocity: rates.body.acceleration_m_s2,
                // Eq. (INT-6): θ̇ = J_r⁻¹(θ)·ω, Eq. (SO3-5).
                rotation: right_jacobian_inverse(u.body.rotation) * rates.body.omega_rad_s,
                angular_velocity: rates.body.angular_acceleration_rad_s2,
            },
            power: rates.power,
            servos: rates.servos,
        }
    }
}

/// What a pilot or controller asks of a fixed-wing aircraft.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ControlInputs {
    /// Elevator, aileron and rudder, rad.
    pub deflections: Deflections,
    /// Throttle, from 0 to 1.
    pub throttle: f64,
}

/// The aircraft flown open loop: each tick its held controls pass through the mix to the
/// surfaces and through the ESC to the motor, and after each step the servos and the battery's
/// cutoff are settled.
#[derive(Clone, Debug, PartialEq)]
pub struct OpenLoopWing {
    plant: FixedWingPlant,
    esc: EscState,
    controls: ControlInputs,
    cutoff: Option<CutoffEvent>,
}

impl OpenLoopWing {
    /// `plant` with its ESC at rest at, and everything commanded to, `controls`.
    #[must_use]
    pub fn new(mut plant: FixedWingPlant, controls: ControlInputs) -> Self {
        let esc = plant.propulsor.esc().start(controls.throttle);
        plant.hold(&HeldInputs {
            duty: esc.duty(),
            surfaces_rad: plant.mixer.surfaces(&controls.deflections),
        });
        Self {
            plant,
            esc,
            controls,
            cutoff: None,
        }
    }

    /// The aircraft.
    #[must_use]
    pub const fn plant(&self) -> &FixedWingPlant {
        &self.plant
    }

    /// Commands `controls` from the next tick on.
    pub const fn command(&mut self, controls: ControlInputs) {
        self.controls = controls;
    }

    /// The battery's cutoff, once it has happened.
    #[must_use]
    pub const fn cutoff(&self) -> Option<CutoffEvent> {
        self.cutoff
    }
}

impl Model for OpenLoopWing {
    type System = FixedWingPlant;

    fn system(&self) -> &FixedWingPlant {
        &self.plant
    }

    fn update(&mut self, _: &Clock, _: &FixedWingState) {
        let inputs = HeldInputs {
            duty: self.esc.update(self.controls.throttle),
            surfaces_rad: self.plant.mixer.surfaces(&self.controls.deflections),
        };
        self.plant.hold(&inputs);
    }

    fn after_step(&mut self, clock: &Clock, y: &mut FixedWingState) {
        *y = self.plant.settle(y);
        if let Some(event) = self.plant.check_cutoff(clock.time_s(), y) {
            self.cutoff = Some(event);
        }
    }
}

impl StateHash for OpenLoopWing {
    /// The plant's held inputs and cutoff latch, and the controls.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.plant.hash_state(hasher);
        let Deflections {
            elevator_rad,
            aileron_rad,
            rudder_rad,
        } = self.controls.deflections;
        [
            elevator_rad,
            aileron_rad,
            rudder_rad,
            self.controls.throttle,
        ]
        .hash_state(hasher);
    }
}
