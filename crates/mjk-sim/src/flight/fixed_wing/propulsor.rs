//! What pushes a fixed-wing aircraft
//! ([#46](https://github.com/MatthewK84/MJKPhysics/issues/46)), Eqs. (FWP-1) to (FWP-5): its
//! propeller, by polynomials or any rotor tier, and its motor, with the speed as a state or
//! always steady.

use core::f64::consts::TAU;

use mjk_aero::propulsion::{
    Bus, BusRotor, ConstantLoad, DriveInput, Esc, MotorSpeed, Pack, PowerState, PowerSystem,
    SteadyMotor,
};
use mjk_aero::rotor::{
    AdvancePropeller, DiskLoading, MAX_CUBIC_ADVANCE_RATIO, PropellerLoads, RotorTier, Spin,
};
use mjk_dynamics::RigidBodyState;
use mjk_env::Air;
use mjk_env::wind::WindSample;
use mjk_math::{Body, Vec3};

use super::AircraftError;
use crate::config::{Airframe, Rotor, battery_model, drive_train, steady_drive, turns_inertia};
use crate::flight::plant::{spin_sense, turned_inertia};
use crate::rotor_inflow::{DiskAxes, advancing_side};
use crate::vehicle::{MAX_ROTORS, Multirotor, RotorLoading, RotorShare, rotor_axes, still_axes};

/// A height at which the ground effect of a hovering rotor is exactly none, m: it has no meaning
/// for a propeller that pushes forward.
const OUT_OF_GROUND_EFFECT_M: f64 = 1e9;

/// How the propeller's speed follows the motor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpeedTier {
    /// The speed is a state: the motor accelerates its own and the propeller's inertia.
    Dynamic,
    /// The speed is the steady one at every instant, as in the textbook's model.
    Steady,
}

/// Which models push the aircraft; what is not said is chosen from the airframe's data.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PropulsorChoice {
    /// A rotor tier in place of the propeller's polynomials.
    pub tier: Option<RotorTier>,
    /// How the speed follows the motor: dynamic if the motor turns an inertia, else steady.
    pub speed: Option<SpeedTier>,
}

/// The propeller's model.
#[derive(Clone, Debug, PartialEq)]
enum Blades {
    /// Polynomials in the advance ratio.
    Polynomials(AdvancePropeller),
    /// Another rotor tier, as a vehicle of one rotor.
    Tier(Multirotor),
}

/// What turns it.
#[derive(Clone, Debug, PartialEq)]
enum Drive {
    /// The bus and a motor whose speed is a state; boxed because it is much the larger.
    Dynamic(Box<PowerSystem<ConstantLoad, 1>>),
    /// A steady motor on a supply of fixed voltage.
    Steady {
        motor: SteadyMotor,
        supply_v: f64,
        duty: f64,
    },
}

/// The propeller and motor of a fixed-wing aircraft.
#[derive(Clone, Debug, PartialEq)]
pub struct Propulsor {
    blades: Blades,
    drive: Drive,
    esc: Esc,
    /// The hub, from the center of mass, body axes, m.
    hub_b: Vec3<Body>,
    /// The unit direction of thrust, body axes.
    axis_b: Vec3<Body>,
    spin: Spin,
    diameter_m: f64,
}

/// The propeller's push on the airframe at one instant.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Push {
    /// Thrust, torque and advance ratio.
    pub propeller: PropellerLoads,
    /// Its speed, rad/s.
    pub speed_rad_s: f64,
    /// Its force on the airframe, body axes, N.
    pub force_b: Vec3<Body>,
    /// Its moment about the center of mass without the inertia's part, body axes, N·m.
    pub moment_b: Vec3<Body>,
}

/// The airframe's battery, or its supply of fixed voltage.
fn pack_of(airframe: &Airframe) -> Result<Pack, AircraftError> {
    let battery = airframe.battery.as_ref().map(battery_model);
    let supply = airframe
        .supply
        .as_ref()
        .map(|supply| Pack::fixed(supply.voltage_v));
    battery
        .or(supply)
        .ok_or(AircraftError::NoSupply)?
        .map_err(AircraftError::Battery)
}

/// The rotor's polynomials as a propeller, if it has them.
fn polynomials_of(
    airframe: &Airframe,
    rotor: &Rotor,
) -> Result<Option<AdvancePropeller>, AircraftError> {
    airframe
        .propellers
        .get(&rotor.propeller)
        .and_then(|propeller| Some((propeller.model.polynomials?, propeller.diameter_m)))
        .map(|(polynomials, diameter_m)| AdvancePropeller::new(polynomials, diameter_m))
        .transpose()
        .map_err(AircraftError::Propeller)
}

impl Blades {
    fn new(
        airframe: &Airframe,
        polynomials: Option<AdvancePropeller>,
        tier: Option<RotorTier>,
    ) -> Result<Self, AircraftError> {
        if let (Some(propeller), None) = (polynomials, tier) {
            return Ok(Self::Polynomials(propeller));
        }
        let vehicle = Multirotor::from_airframe(airframe, tier).map_err(AircraftError::Rotor)?;
        if vehicle.has_inflow_states() {
            return Err(AircraftError::Inflow);
        }
        Ok(Self::Tier(vehicle))
    }
}

/// A motor and ESC, its speed a state or steady.
fn drive_of(
    airframe: &Airframe,
    rotor: &Rotor,
    blades: &Blades,
    (speed, physics_hz): (Option<SpeedTier>, u32),
) -> Result<(Drive, Esc), AircraftError> {
    let turns = turns_inertia(airframe, rotor);
    let steady = speed.map_or(!turns, |tier| tier == SpeedTier::Steady);
    if !steady {
        let train = drive_train(airframe, rotor, physics_hz)
            .map_err(AircraftError::Drive)?
            .ok_or(AircraftError::NoMotor)?;
        let motor = BusRotor {
            motor: train.motor,
            load: ConstantLoad { torque_n_m: 0.0 },
            duty: 0.0,
            drive: train.esc.drive(),
        };
        let power = PowerSystem::new(pack_of(airframe)?, [motor]);
        return Ok((Drive::Dynamic(Box::new(power)), train.esc));
    }
    let (Blades::Polynomials(propeller), Some(supply)) = (blades, airframe.supply) else {
        return Err(AircraftError::Steady);
    };
    let (motor, esc) = steady_drive(airframe, rotor, *propeller, physics_hz)
        .map_err(AircraftError::Drive)?
        .ok_or(AircraftError::NoMotor)?;
    let drive = Drive::Steady {
        motor,
        supply_v: supply.voltage_v,
        duty: 0.0,
    };
    Ok((drive, esc))
}

impl Propulsor {
    /// The propulsor of `airframe`, which must have one rotor, with the models of `choice`, its
    /// ESC at `physics_hz` and its duty cycle zero.
    ///
    /// # Errors
    ///
    /// An [`AircraftError`] if there is not exactly one rotor with a motor and a supply, or a
    /// model cannot be built.
    pub fn from_airframe(
        airframe: &Airframe,
        choice: PropulsorChoice,
        physics_hz: u32,
    ) -> Result<Self, AircraftError> {
        let [rotor] = airframe.rotors.as_slice() else {
            let found = airframe.rotors.len();
            return Err(AircraftError::Propellers { found });
        };
        let polynomials = polynomials_of(airframe, rotor)?;
        let blades = Blades::new(airframe, polynomials, choice.tier)?;
        let (drive, esc) = drive_of(airframe, rotor, &blades, (choice.speed, physics_hz))?;
        let diameter_m = airframe
            .propellers
            .get(&rotor.propeller)
            .map_or(f64::NAN, |propeller| propeller.diameter_m);
        Ok(Self {
            blades,
            drive,
            esc,
            hub_b: rotor.position_m - airframe.mass.cg_m(),
            axis_b: rotor.axis,
            spin: rotor.spin.sense(),
            diameter_m,
        })
    }

    /// The ESC, for the model that steps its delay line.
    #[must_use]
    pub const fn esc(&self) -> &Esc {
        &self.esc
    }

    /// How the speed follows the motor.
    #[must_use]
    pub const fn speed_tier(&self) -> SpeedTier {
        match self.drive {
            Drive::Dynamic(_) => SpeedTier::Dynamic,
            Drive::Steady { .. } => SpeedTier::Steady,
        }
    }

    /// The duty cycle held for the step.
    #[must_use]
    pub fn duty(&self) -> f64 {
        match &self.drive {
            Drive::Dynamic(power) => power.rotors.iter().map(|rotor| rotor.duty).sum(),
            Drive::Steady { duty, .. } => *duty,
        }
    }

    /// Holds `duty`, the ESC's output, for the next step.
    pub fn set_duty(&mut self, duty: f64) {
        match &mut self.drive {
            Drive::Dynamic(power) => {
                for rotor in &mut power.rotors {
                    rotor.duty = duty;
                }
            }
            Drive::Steady { duty: held, .. } => *held = duty,
        }
    }

    /// The bus and the battery's electronics where the speed is a state.
    #[must_use]
    pub fn power(&self) -> Option<&PowerSystem<ConstantLoad, 1>> {
        match &self.drive {
            Drive::Dynamic(power) => Some(power),
            Drive::Steady { .. } => None,
        }
    }

    /// The same, to check its cutoff.
    pub fn power_mut(&mut self) -> Option<&mut PowerSystem<ConstantLoad, 1>> {
        match &mut self.drive {
            Drive::Dynamic(power) => Some(power),
            Drive::Steady { .. } => None,
        }
    }

    /// The propeller's speed in state `y` at `airspeed_m_s` in `air`, rad/s: the state's, or the
    /// steady one, Eq. (FWP-4).
    #[must_use]
    pub fn speed_rad_s(&self, y: &PowerState<1>, airspeed_m_s: f64, air: &Air) -> f64 {
        match &self.drive {
            Drive::Dynamic(_) => y.speeds.iter().map(|speed| speed.speed_rad_s).sum(),
            Drive::Steady {
                motor,
                supply_v,
                duty,
            } => motor.speed_rad_s(duty * supply_v, airspeed_m_s, air.density_kg_m3),
        }
    }

    /// The push on the airframe in `state` with the propeller at `speed_rad_s` and the aircraft at
    /// `airspeed_m_s` in `wind`, still air if none, Eq. (FWP-5) without the terms of the
    /// propeller's inertia; none if its model refuses the state.
    #[must_use]
    pub fn push(
        &self,
        state: &RigidBodyState,
        (speed_rad_s, airspeed_m_s): (f64, f64),
        air: &Air,
        wind: Option<&WindSample>,
    ) -> Option<Push> {
        match &self.blades {
            Blades::Polynomials(propeller) => {
                let loads = propeller.loads(speed_rad_s, airspeed_m_s, air.density_kg_m3);
                let force_b = self.axis_b * loads.thrust_n;
                let reaction = self.axis_b * (spin_sense(self.spin) * loads.torque_n_m);
                Some(Push {
                    propeller: loads,
                    speed_rad_s,
                    force_b,
                    moment_b: self.hub_b.cross(force_b) - reaction,
                })
            }
            Blades::Tier(vehicle) => {
                self.tier_push(vehicle, state, (speed_rad_s, airspeed_m_s), air, wind)
            }
        }
    }

    /// Where on its disk the propeller carries its thrust, for the arguments of
    /// [`Propulsor::push`] and the `push` it found, with the hub moving at `hub_velocity_b` through the
    /// air, body axes: evenly, but for the tiers with blades.
    #[must_use]
    pub fn loading(
        &self,
        state: &RigidBodyState,
        push: &Push,
        (air, wind): (&Air, Option<&WindSample>),
        hub_velocity_b: Vec3<Body>,
    ) -> Option<RotorLoading> {
        if let Blades::Tier(vehicle) = &self.blades {
            // Far from the ground, as its push.
            let shares = [RotorShare::default(); MAX_ROTORS];
            let speeds = [push.speed_rad_s];
            let found = vehicle.rotor_loadings(state, (&speeds, &[]), (air, wind), (&shares, &[]));
            return found.into_iter().next().flatten();
        }
        let ([x, y, z], relative) = rotor_axes(self.axis_b, hub_velocity_b);
        let axes = if relative.edgewise_m_s > 0.0 {
            DiskAxes { x, y }
        } else {
            still_axes(z)
        };
        let radius_m = 0.5 * self.diameter_m;
        let thrust_n = push.propeller.thrust_n;
        Some(RotorLoading {
            disk: DiskLoading::even(thrust_n, radius_m, air.density_kg_m3, relative),
            trailing_b: -axes.x,
            advancing_b: advancing_side(axes.y, self.spin),
            wind: relative,
        })
    }

    /// The hub, from the center of mass, body axes, m.
    #[must_use]
    pub const fn hub_b(&self) -> Vec3<Body> {
        self.hub_b
    }

    /// The push of another rotor tier, Eq. (BODY-7).
    fn tier_push(
        &self,
        vehicle: &Multirotor,
        state: &RigidBodyState,
        (speed_rad_s, airspeed_m_s): (f64, f64),
        air: &Air,
        wind: Option<&WindSample>,
    ) -> Option<Push> {
        let aloft = RigidBodyState {
            position_m: Vec3::new(0.0, 0.0, -OUT_OF_GROUND_EFFECT_M),
            ..*state
        };
        let loads = vehicle
            .loads_in(&aloft, &[speed_rad_s], &[], air, wind)
            .ok()?;
        let share = loads.rotors.first()?;
        let thrust_n = share.force_b.dot(self.axis_b);
        // C_T for the airframe's drag, no further than the advance ratio of Eq. (FWP-1).
        let slowest = airspeed_m_s / MAX_CUBIC_ADVANCE_RATIO;
        let step = (speed_rad_s / TAU * self.diameter_m).max(slowest);
        let scale = air.density_kg_m3 * self.diameter_m * self.diameter_m * step * step;
        let (thrust_coefficient, advance_ratio) = if scale > 0.0 {
            (thrust_n / scale, airspeed_m_s / step)
        } else {
            (0.0, 0.0)
        };
        Some(Push {
            propeller: PropellerLoads {
                thrust_n,
                torque_n_m: share.torque_n_m,
                advance_ratio,
                thrust_coefficient,
            },
            speed_rad_s,
            force_b: share.force_b,
            moment_b: share.moment_b,
        })
    }

    /// The rates of the battery and the propeller's speed in state `y` against `torque_n_m`,
    /// Eq. (FWP-6), and the moment of the propeller's inertia on an airframe turning at
    /// `omega_b`, the last terms of Eq. (FWP-5).
    #[must_use]
    pub fn turn(
        &self,
        y: &PowerState<1>,
        torque_n_m: f64,
        omega_b: Vec3<Body>,
    ) -> (PowerState<1>, Vec3<Body>) {
        let Drive::Dynamic(power) = &self.drive else {
            return (PowerState::default(), Vec3::zero());
        };
        let bus = power.bus(y);
        let mut moment_b = Vec3::zero();
        let mut speeds = [MotorSpeed::default(); 1];
        for ((rate, now), rotor) in speeds.iter_mut().zip(&y.speeds).zip(&power.rotors) {
            let input = DriveInput {
                duty: rotor.duty,
                supply_v: bus.voltage_v,
                drive: rotor.drive,
            };
            rate.speed_rad_s = rotor
                .motor
                .acceleration(now.speed_rad_s, &input, torque_n_m);
            let spin_b = self.axis_b * (spin_sense(self.spin) * turned_inertia(&rotor.motor));
            moment_b -= spin_b * rate.speed_rad_s + omega_b.cross(spin_b * now.speed_rad_s);
        }
        let battery = power.pack().rate(&y.battery, bus.current_a);
        (PowerState { battery, speeds }, moment_b)
    }

    /// The supply's voltage and current in state `y`, with a steady propeller at `speed_rad_s`.
    #[must_use]
    pub fn bus(&self, y: &PowerState<1>, speed_rad_s: f64) -> Bus {
        match &self.drive {
            Drive::Dynamic(power) => power.bus(y),
            Drive::Steady {
                motor,
                supply_v,
                duty,
            } => Bus {
                voltage_v: *supply_v,
                current_a: duty * motor.current_a(speed_rad_s, duty * supply_v),
            },
        }
    }
}
