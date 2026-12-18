//! The vehicle plant ([#114](https://github.com/MatthewK84/MJKPhysics/issues/114)), Eqs.
//! (VEH-1) to (VEH-4): a multirotor's rigid body, battery and rotor speeds as one system.
//!
//! Inside every integrator stage the bus voltage is solved (BAT-6, BAT-7), each rotor's
//! aerodynamic loads are found at the stage's state and speed (BODY-8), each motor is loaded by
//! its own rotor's torque `Q` (VEH-2), and the body feels the rotors' loads, the reaction to
//! their spin-up and their gyroscopic moment (VEH-3), and gravity (VEH-4). The ESC duty cycles
//! are inputs held for the step; a model sets them between steps with
//! [`VehiclePlant::set_duties`]. A step allocates nothing.

use core::ops::{Add, Mul};
use std::fmt;

use mjk_aero::propulsion::{
    BatteryError, Bus, BusRotor, ConstantLoad, CutoffEvent, DriveInput, Esc, EscState, MotorModel,
    PowerState, PowerSystem,
};
use mjk_aero::rotor::{RotorTier, Spin};
use mjk_dynamics::mass::MassProperties;
use mjk_dynamics::{
    Clock, Coordinates, LieSystem, Model, RigidBodyCoordinates, RigidBodyState, RigidBodyTangent,
    StateDerivative, System, derivative,
};
use mjk_env::{Air, Gravity};
use mjk_math::so3::right_jacobian_inverse;
use mjk_math::{Quat, StateHash, StateHasher, UnitQuat, Vec3, World};

use crate::config::{Airframe, DriveError, battery_model, drive_train};
use crate::vehicle::{Multirotor, VehicleError, VehicleLoads};

/// The state of a vehicle with `N` rotors, Eq. (VEH-1); the same type holds its rate of change.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlantState<const N: usize> {
    /// The rigid body.
    pub body: RigidBodyCoordinates,
    /// The battery and the rotor speeds.
    pub power: PowerState<N>,
}

impl<const N: usize> Add for PlantState<N> {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            body: self.body + rhs.body,
            power: self.power + rhs.power,
        }
    }
}

impl<const N: usize> Mul<f64> for PlantState<N> {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self {
            body: self.body * rhs,
            power: self.power * rhs,
        }
    }
}

impl<const N: usize> Coordinates for PlantState<N> {
    fn positions(self) -> Self {
        Self {
            body: self.body.positions(),
            power: self.power.positions(),
        }
    }

    fn velocities(self) -> Self {
        Self {
            body: self.body.velocities(),
            power: self.power.velocities(),
        }
    }

    fn project(self) -> Self {
        Self {
            body: self.body.project(),
            power: self.power.project(),
        }
    }
}

impl<const N: usize> StateHash for PlantState<N> {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.body.hash_state(hasher);
        self.power.hash_state(hasher);
    }
}

/// Tangent coordinates of the plant's chart: the rigid body's (INT-6), and the battery and
/// rotor speeds, which live in a vector space.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlantTangent<const N: usize> {
    /// The rigid body's tangent.
    pub body: RigidBodyTangent,
    /// The battery and the rotor speeds.
    pub power: PowerState<N>,
}

impl<const N: usize> Add for PlantTangent<N> {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            body: self.body + rhs.body,
            power: self.power + rhs.power,
        }
    }
}

impl<const N: usize> Mul<f64> for PlantTangent<N> {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self {
            body: self.body * rhs,
            power: self.power * rhs,
        }
    }
}

impl<const N: usize> Coordinates for PlantTangent<N> {
    fn positions(self) -> Self {
        Self {
            body: self.body.positions(),
            power: self.power.positions(),
        }
    }

    fn velocities(self) -> Self {
        Self {
            body: self.body.velocities(),
            power: self.power.velocities(),
        }
    }

    /// Tangent vectors live in a vector space with no constraint to restore.
    fn project(self) -> Self {
        self
    }
}

/// Why a plant could not be built from an airframe.
#[derive(Clone, Debug, PartialEq)]
pub enum PlantError {
    /// The airframe has a different number of rotors than the plant.
    RotorCount {
        /// The plant's rotors.
        expected: usize,
        /// The airframe's.
        found: usize,
    },
    /// The rotors or the drag could not be built.
    Vehicle(VehicleError),
    /// A rotor's motor or ESC could not be built.
    Drive(DriveError),
    /// A rotor has no motor.
    NoMotor {
        /// The rotor, counted from 0.
        index: usize,
    },
    /// The airframe has no battery.
    NoBattery,
    /// The battery could not be built.
    Battery(BatteryError),
}

impl fmt::Display for PlantError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::RotorCount { expected, found } => write!(
                f,
                "the airframe has {found} rotors, but this vehicle is built for {expected}"
            ),
            Self::Vehicle(error) => write!(f, "{error}"),
            Self::Drive(error) => write!(f, "{error}"),
            Self::NoMotor { index } => write!(f, "rotor {index} has no motor to turn it"),
            Self::NoBattery => write!(f, "the airframe has no battery to power its motors"),
            Self::Battery(error) => write!(f, "battery: {error}"),
        }
    }
}

impl std::error::Error for PlantError {}

/// A multirotor with `N` rotors: its body, its rotors and drag, and its battery and motors.
#[derive(Clone, Debug, PartialEq)]
pub struct VehiclePlant<const N: usize> {
    props: MassProperties,
    vehicle: Multirotor,
    power: PowerSystem<ConstantLoad, N>,
    escs: [Esc; N],
    air: Air,
    gravity_m_s2: Vec3<World>,
}

/// `+1` for a rotor whose spin points along its thrust axis, `−1` against it.
const fn spin_sense(spin: Spin) -> f64 {
    match spin {
        Spin::CounterClockwise => 1.0,
        Spin::Clockwise => -1.0,
    }
}

/// The rotor's turning inertia, kg·m²; the lag tier has none.
const fn turned_inertia(motor: &MotorModel) -> f64 {
    match motor {
        MotorModel::Dc(motor) => motor.inertia_kg_m2(),
        MotorModel::Lag(_) => 0.0,
    }
}

impl<const N: usize> VehiclePlant<N> {
    /// The airframe's vehicle, every rotor at `tier` or at the tier its propeller names, in
    /// `air` that is still relative to the ground, under standard gravity, with its ESCs at
    /// `physics_hz`. The duty cycles start at zero.
    ///
    /// # Errors
    ///
    /// A [`PlantError`] if the airframe does not have `N` rotors, each with a motor, and a
    /// battery, or if any of them cannot be built.
    pub fn from_airframe(
        airframe: &Airframe,
        tier: Option<RotorTier>,
        air: Air,
        physics_hz: u32,
    ) -> Result<Self, PlantError> {
        if airframe.rotors.len() != N {
            return Err(PlantError::RotorCount {
                expected: N,
                found: airframe.rotors.len(),
            });
        }
        let vehicle = Multirotor::from_airframe(airframe, tier).map_err(PlantError::Vehicle)?;
        let battery = airframe.battery.as_ref().ok_or(PlantError::NoBattery)?;
        let pack = battery_model(battery).map_err(PlantError::Battery)?;
        let mut rotors = Vec::with_capacity(N);
        let mut escs = Vec::with_capacity(N);
        for (index, rotor) in airframe.rotors.iter().enumerate() {
            let train = drive_train(airframe, rotor, physics_hz)
                .map_err(PlantError::Drive)?
                .ok_or(PlantError::NoMotor { index })?;
            rotors.push(BusRotor {
                motor: train.motor,
                load: ConstantLoad { torque_n_m: 0.0 },
                duty: 0.0,
                drive: train.esc.drive(),
            });
            escs.push(train.esc);
        }
        let count = PlantError::RotorCount {
            expected: N,
            found: airframe.rotors.len(),
        };
        let rotors: [BusRotor<ConstantLoad>; N] = rotors.try_into().map_err(|_| count.clone())?;
        let escs: [Esc; N] = escs.try_into().map_err(|_| count)?;
        Ok(Self {
            props: airframe.mass,
            vehicle,
            power: PowerSystem::new(pack, rotors),
            escs,
            air,
            gravity_m_s2: Gravity::Standard.acceleration_w(0.0),
        })
    }

    /// The mass properties.
    #[must_use]
    pub const fn props(&self) -> &MassProperties {
        &self.props
    }

    /// The rotors and drag.
    #[must_use]
    pub const fn vehicle(&self) -> &Multirotor {
        &self.vehicle
    }

    /// The battery and motors. Each rotor's load there is unused: the plant loads each motor
    /// with its rotor's torque at the stage's inflow instead.
    #[must_use]
    pub const fn power(&self) -> &PowerSystem<ConstantLoad, N> {
        &self.power
    }

    /// Each rotor's ESC model, for the model that steps their delay lines.
    #[must_use]
    pub const fn escs(&self) -> &[Esc; N] {
        &self.escs
    }

    /// The air.
    #[must_use]
    pub const fn air(&self) -> &Air {
        &self.air
    }

    /// The duty cycles held for the step.
    #[must_use]
    pub fn duties(&self) -> [f64; N] {
        self.power.rotors.map(|rotor| rotor.duty)
    }

    /// Holds `duties`, the ESCs' outputs, for the next step.
    pub fn set_duties(&mut self, duties: &[f64; N]) {
        for (rotor, duty) in self.power.rotors.iter_mut().zip(duties) {
            rotor.duty = *duty;
        }
    }

    /// The bus in state `y`, Eqs. (BAT-6) and (BAT-7).
    #[must_use]
    pub fn bus(&self, y: &PlantState<N>) -> Bus {
        self.power.bus(&y.power)
    }

    /// Checks the battery's cutoff at `time_s`, Eq. (BAT-8); once per step, by the model.
    pub fn check_cutoff(&mut self, time_s: f64, y: &PlantState<N>) -> Option<CutoffEvent> {
        self.power.check_cutoff(time_s, &y.power)
    }

    /// The aerodynamic loads on the body in `state` with the rotor speeds of `power`, Eq.
    /// (BODY-8), without gravity or the motors' reactions.
    ///
    /// # Errors
    ///
    /// A [`VehicleError`] when a rotor or drag model refuses its inputs, such as a negative
    /// rotor speed.
    pub fn aerodynamics(
        &self,
        state: &RigidBodyState,
        power: &PowerState<N>,
    ) -> Result<VehicleLoads, VehicleError> {
        let speeds = power.speeds.map(|speed| speed.speed_rad_s);
        self.vehicle.loads(state, &speeds, &self.air)
    }

    /// The rates of the body and of the power system in state `y`, Eqs. (VEH-2) to (VEH-4);
    /// `None` when the state or a load is not usable.
    fn rates(&self, y: &PlantState<N>) -> Option<(StateDerivative, PowerState<N>)> {
        let state = y.body.to_state()?;
        let aero = self.aerodynamics(&state, &y.power).ok()?;
        let bus = self.power.bus(&y.power);
        let mut power = PowerState {
            battery: self.power.pack().rate(&y.power.battery, bus.current_a),
            speeds: y.power.speeds,
        };
        let mut moment_b = aero.loads.moment_b;
        let rotors = power
            .speeds
            .iter_mut()
            .zip(&y.power.speeds)
            .zip(&self.power.rotors)
            .zip(self.vehicle.rotors())
            .zip(&aero.rotors);
        for ((((rate, now), bus_rotor), rotor), share) in rotors {
            let input = DriveInput {
                duty: bus_rotor.duty,
                supply_v: bus.voltage_v,
                drive: bus_rotor.drive,
            };
            // Eq. (VEH-2)
            rate.speed_rad_s =
                bus_rotor
                    .motor
                    .acceleration(now.speed_rad_s, &input, share.torque_n_m);
            // Eq. (VEH-3): the reaction to spinning the rotor up, and its gyroscopic moment.
            let spin_b = rotor.axis_b * (spin_sense(rotor.spin) * turned_inertia(&bus_rotor.motor));
            moment_b -=
                spin_b * rate.speed_rad_s + state.omega_rad_s.cross(spin_b * now.speed_rad_s);
        }
        // Eq. (VEH-4)
        let force_w = aero.loads.force_w + self.gravity_m_s2 * self.props.mass_kg();
        let body = derivative(&state, &self.props, force_w, moment_b);
        Some((body, power))
    }
}

impl<const N: usize> StateHash for VehiclePlant<N> {
    /// The held duty cycles and the battery's cutoff latch.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.power.hash_state(hasher);
    }
}

impl<const N: usize> System for VehiclePlant<N> {
    type Coordinates = PlantState<N>;

    fn rate(&self, _: f64, y: &PlantState<N>) -> PlantState<N> {
        let Some((body, power)) = self.rates(y) else {
            return *y * f64::NAN;
        };
        // Eq. (INT-4): q̇ = ½ q ⊗ (0, ω), with the raw stage quaternion.
        let omega = Quat::pure(body.omega_rad_s.to_array());
        PlantState {
            body: RigidBodyCoordinates {
                position: body.velocity_m_s,
                velocity: body.acceleration_m_s2,
                attitude: y.body.attitude * omega * 0.5,
                angular_velocity: body.angular_acceleration_rad_s2,
            },
            power,
        }
    }
}

impl<const N: usize> LieSystem for VehiclePlant<N> {
    type Tangent = PlantTangent<N>;

    fn retract(&self, base: &PlantState<N>, u: &PlantTangent<N>) -> PlantState<N> {
        // Eq. (INT-6): q = q₀ ⊗ Exp(θ), increments on the right (CONV-10).
        let turn = UnitQuat::exp(u.body.rotation.to_array()).quat();
        PlantState {
            body: RigidBodyCoordinates {
                position: base.body.position + u.body.position,
                velocity: base.body.velocity + u.body.velocity,
                attitude: base.body.attitude * turn,
                angular_velocity: base.body.angular_velocity + u.body.angular_velocity,
            },
            power: base.power + u.power,
        }
    }

    fn tangent_rate(&self, _: f64, base: &PlantState<N>, u: &PlantTangent<N>) -> PlantTangent<N> {
        let Some((body, power)) = self.rates(&self.retract(base, u)) else {
            return *u * f64::NAN;
        };
        PlantTangent {
            body: RigidBodyTangent {
                position: body.velocity_m_s,
                velocity: body.acceleration_m_s2,
                // Eq. (INT-6): θ̇ = J_r⁻¹(θ)·ω, Eq. (SO3-5).
                rotation: right_jacobian_inverse(u.body.rotation) * body.omega_rad_s,
                angular_velocity: body.angular_acceleration_rad_s2,
            },
            power,
        }
    }
}

/// The plant flown open loop: each tick its held commands pass through the ESCs' delay lines and
/// slew limits to become the duty cycles for the step, and after each step the battery's cutoff
/// is checked.
#[derive(Clone, Debug, PartialEq)]
pub struct OpenLoop<const N: usize> {
    plant: VehiclePlant<N>,
    escs: Vec<EscState>,
    commands: [f64; N],
    cutoff: Option<CutoffEvent>,
}

impl<const N: usize> OpenLoop<N> {
    /// `plant` with every ESC at rest at, and commanded to, `commands`.
    #[must_use]
    pub fn new(mut plant: VehiclePlant<N>, commands: [f64; N]) -> Self {
        let escs: Vec<EscState> = plant
            .escs
            .iter()
            .zip(&commands)
            .map(|(esc, command)| esc.start(*command))
            .collect();
        let mut held = commands;
        for (duty, esc) in held.iter_mut().zip(&escs) {
            *duty = esc.duty();
        }
        plant.set_duties(&held);
        Self {
            plant,
            escs,
            commands,
            cutoff: None,
        }
    }

    /// The plant.
    #[must_use]
    pub const fn plant(&self) -> &VehiclePlant<N> {
        &self.plant
    }

    /// Commands `commands` from the next tick on.
    pub fn command(&mut self, commands: [f64; N]) {
        self.commands = commands;
    }

    /// The battery's cutoff, once it has happened.
    #[must_use]
    pub const fn cutoff(&self) -> Option<CutoffEvent> {
        self.cutoff
    }
}

impl<const N: usize> Model for OpenLoop<N> {
    type System = VehiclePlant<N>;

    fn system(&self) -> &VehiclePlant<N> {
        &self.plant
    }

    fn update(&mut self, _: &Clock, _: &PlantState<N>) {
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

impl<const N: usize> StateHash for OpenLoop<N> {
    /// The plant's held duty cycles and cutoff latch, and the commands.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.plant.hash_state(hasher);
        for command in &self.commands {
            command.hash_state(hasher);
        }
    }
}
