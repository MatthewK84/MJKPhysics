//! The vehicles the report checks, and the rotors of those whose blades are described.

use core::f64::consts::PI;

use mjk_aero::propulsion::MotorModel;
use mjk_aero::rotor::{RelativeWind, RotorError, RotorLoads, RotorModel, RotorTier, Spin};
use mjk_dynamics::DEFAULT_PHYSICS_HZ;
use mjk_env::Air;
use mjk_math::Vec3;

use mjk_control::allocation::Wrench;

use super::MultirotorError;
use crate::allocator::{Allocator, AllocatorError};
use crate::config::{Airframe, drive_train, hover_thrust_n, load_airframe, rotor_model, sea_level};

/// Halvings of the bracket on a rotor's speed: more than a double's 53 bits need.
const HALVINGS: u32 = 60;

/// The bracket on a trimmed rotor's speed, as fractions of its hover speed.
const BRACKET: (f64, f64) = (0.5, 2.0);

/// A bus voltage for the allocator, V. The speed that gives a thrust does not depend on it.
const ANY_BUS_V: f64 = 10.0;

/// A vehicle and what the report calls it.
#[derive(Clone, Debug, PartialEq)]
pub struct Vehicle {
    /// Its name in the tables.
    pub name: &'static str,
    /// Its airframe.
    pub airframe: Airframe,
}

fn vehicle(name: &'static str, file: &str, text: &str) -> Result<Vehicle, MultirotorError> {
    let loaded = load_airframe(file, text).map_err(MultirotorError::Config)?;
    Ok(Vehicle {
        name,
        airframe: loaded.airframe,
    })
}

/// The example quadrotor, the Crazyflie 2.x and the Holybro X500 V2.
///
/// # Errors
///
/// [`MultirotorError::Config`] if a committed file were not valid, which tests rule out.
pub fn all() -> Result<[Vehicle; 3], MultirotorError> {
    Ok([
        vehicle(
            "Example",
            "example-quadrotor.toml",
            include_str!("../../../../../airframes/example-quadrotor.toml"),
        )?,
        vehicle(
            "Crazyflie",
            "crazyflie-2.toml",
            include_str!("../../../../../airframes/crazyflie-2.toml"),
        )?,
        vehicle(
            "X500",
            "holybro-x500-v2.toml",
            include_str!("../../../../../airframes/holybro-x500-v2.toml"),
        )?,
    ])
}

/// Each rotor's speed in hover, rad/s, by the allocator the flight uses.
///
/// # Errors
///
/// [`MultirotorError::Allocator`] if the airframe cannot be allocated.
pub fn hover_speeds_rad_s(vehicle: &Vehicle) -> Result<Vec<f64>, MultirotorError> {
    let airframe = &vehicle.airframe;
    let count = airframe.rotors.len();
    let weight = Wrench {
        thrust_n: hover_thrust_n(airframe) * f64::from(u32::try_from(count).unwrap_or(u32::MAX)),
        moment_b: Vec3::zero(),
    };
    let commands = Allocator::from_airframe(airframe)
        .and_then(|allocator| allocator.commands(weight, ANY_BUS_V))
        .map_err(MultirotorError::Allocator)?;
    Ok(commands.speed_rad_s.into_iter().take(count).collect())
}

/// How a rotor's moments follow its command in hover.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorResponse {
    /// The time constant of its speed, and so of its thrust and torque, s.
    pub lag_s: f64,
    /// The reaction to its spin-up over the rate of change of its torque, `J/(2·k_Q·ω)`, s.
    pub lead_s: f64,
}

/// The first rotor's response in hover: the lag tier's time constant with no reaction, as it has
/// no inertia, or the DC motor's small-signal ones, Eq. (MOT-6), under the tier 0 propeller's
/// torque.
///
/// # Errors
///
/// A [`MultirotorError`] if the vehicle has no rotor, motor or propeller.
pub fn motor_response(vehicle: &Vehicle) -> Result<MotorResponse, MultirotorError> {
    let airframe = &vehicle.airframe;
    let rotor = airframe
        .rotors
        .first()
        .ok_or(MultirotorError::Missing("rotor"))?;
    let train = drive_train(airframe, rotor, DEFAULT_PHYSICS_HZ)
        .map_err(|error| MultirotorError::Allocator(AllocatorError::Drive(error)))?
        .ok_or(MultirotorError::Missing("motor"))?;
    let motor = match train.motor {
        MotorModel::Lag(motor) => {
            return Ok(MotorResponse {
                lag_s: motor.time_constant_s(),
                lead_s: 0.0,
            });
        }
        MotorModel::Dc(motor) => motor,
    };
    let model = rotor_model(airframe, rotor, Some(RotorTier::Coefficients))
        .map_err(MultirotorError::Model)?;
    let Some(RotorModel::Coefficients(coefficients)) = model else {
        return Err(MultirotorError::Missing("rotor model"));
    };
    let speeds = hover_speeds_rad_s(vehicle)?;
    let hover_rad_s = speeds.first().ok_or(MultirotorError::Missing("rotor"))?;
    let torque_slope = 2.0 * coefficients.torque_n_m_s2() * hover_rad_s;
    Ok(MotorResponse {
        lag_s: motor.time_constant_s(torque_slope),
        lead_s: motor.inertia_kg_m2() / torque_slope,
    })
}

/// One rotor of a vehicle whose propeller has blades, at tier 3 in sea-level standard air.
#[derive(Clone, Debug, PartialEq)]
pub struct BladedRotor {
    /// The vehicle.
    pub vehicle: &'static str,
    /// The vehicle's mass over its rotor count, kg.
    pub mass_kg: f64,
    /// The rotor's radius, m.
    pub radius_m: f64,
    /// Its share of the weight, N.
    pub thrust_n: f64,
    /// Its speed in hover, rad/s.
    pub hover_rad_s: f64,
    model: RotorModel,
    spin: Spin,
    air: Air,
}

impl BladedRotor {
    /// The first rotor of `vehicle`.
    ///
    /// # Errors
    ///
    /// A [`MultirotorError`] if the vehicle has no rotor or its propeller has no blades.
    pub fn of(vehicle: &Vehicle) -> Result<Self, MultirotorError> {
        let airframe = &vehicle.airframe;
        let rotor = airframe
            .rotors
            .first()
            .ok_or(MultirotorError::Missing("rotor"))?;
        let propeller = airframe
            .propellers
            .get(&rotor.propeller)
            .ok_or(MultirotorError::Missing("propeller"))?;
        let model = rotor_model(airframe, rotor, Some(RotorTier::BemtOblique))
            .map_err(MultirotorError::Model)?
            .ok_or(MultirotorError::Missing("rotor model"))?;
        let speeds = hover_speeds_rad_s(vehicle)?;
        let count = f64::from(u32::try_from(airframe.rotors.len()).unwrap_or(u32::MAX));
        Ok(Self {
            vehicle: vehicle.name,
            mass_kg: airframe.mass.mass_kg() / count,
            radius_m: 0.5 * propeller.diameter_m,
            thrust_n: hover_thrust_n(airframe),
            hover_rad_s: *speeds.first().ok_or(MultirotorError::Missing("rotor"))?,
            model,
            spin: rotor.spin.sense(),
            air: sea_level(),
        })
    }

    /// The air's density, kg/m³.
    #[must_use]
    pub const fn density_kg_m3(&self) -> f64 {
        self.air.density_kg_m3
    }

    /// The disk's area, m².
    #[must_use]
    pub fn disk_m2(&self) -> f64 {
        PI * self.radius_m * self.radius_m
    }

    /// The rotor's loads turning at `speed_rad_s`, climbing at `climb_m_s` and moving edgewise at
    /// `edgewise_m_s`.
    ///
    /// # Errors
    ///
    /// A [`RotorError`] if the solver refuses the condition.
    pub fn loads(
        &self,
        speed_rad_s: f64,
        climb_m_s: f64,
        edgewise_m_s: f64,
    ) -> Result<RotorLoads, RotorError> {
        let wind = RelativeWind {
            axial_m_s: climb_m_s,
            edgewise_m_s,
        };
        self.model.loads(speed_rad_s, wind, self.spin, &self.air)
    }

    /// The speed, rad/s, at which the rotor carries its share of the weight climbing at
    /// `climb_m_s`, by bisection.
    ///
    /// # Errors
    ///
    /// A [`RotorError`] if the solver refuses a condition.
    pub fn trimmed_rad_s(&self, climb_m_s: f64) -> Result<f64, RotorError> {
        let mut low = BRACKET.0 * self.hover_rad_s;
        let mut high = BRACKET.1 * self.hover_rad_s;
        for _ in 0..HALVINGS {
            let middle = 0.5 * (low + high);
            if self.loads(middle, climb_m_s, 0.0)?.thrust_n < self.thrust_n {
                low = middle;
            } else {
                high = middle;
            }
        }
        Ok(high)
    }
}
