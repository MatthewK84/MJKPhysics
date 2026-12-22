//! A multirotor's control allocation from its airframe file
//! ([#25](https://github.com/MatthewK84/MJKPhysics/issues/25)), Eqs. (ALLOC-7) to (ALLOC-9):
//! the effectiveness from the rotors' geometry and tier 0 coefficients, and ESC commands linear
//! in thrust through the inverse of the steady motor and propeller curve at the bus voltage, up to
//! the thrust that the voltage and the current limit allow.
//!
//! The allocation itself is [`mjk_control::allocation`]. The allocator knows the rotors as tier 0
//! does, `k_T·ω²` and `k_Q·ω²`, generated at the hover calibration when the file gives blades
//! (#23), whatever tier the simulation flies.

use std::fmt;

use mjk_aero::propulsion::MotorModel;
use mjk_aero::rotor::{QuadraticCoefficients, RotorModel, RotorTier, Spin};
use mjk_control::allocation::{
    Allocation, AllocationError, Effectiveness, MAX_ROTORS, RotorGeometry, Thrusts, Turning, Wrench,
};
use mjk_dynamics::DEFAULT_PHYSICS_HZ;

use crate::config::{Airframe, DriveError, RotorModelError, drive_train, rotor_model};

/// Why an allocator could not be built or run.
#[derive(Clone, Debug, PartialEq)]
pub enum AllocatorError {
    /// A rotor's tier 0 model could not be built, such as a propeller that gives neither
    /// coefficients nor blades.
    Model(RotorModelError),
    /// A rotor has no propeller to give a tier 0 model.
    NoCoefficients {
        /// The rotor, counted from 0.
        index: usize,
    },
    /// A rotor's motor or ESC could not be built.
    Drive(DriveError),
    /// A rotor has no motor.
    NoMotor {
        /// The rotor, counted from 0.
        index: usize,
    },
    /// The allocation refused the layout or the request.
    Allocation(AllocationError),
    /// The bus voltage is not positive and finite.
    Voltage {
        /// The voltage given, V.
        bus_v: f64,
    },
}

impl fmt::Display for AllocatorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Model(error) => write!(f, "{error}"),
            Self::NoCoefficients { index } => write!(
                f,
                "rotor {index} has no propeller to give its thrust coefficients"
            ),
            Self::Drive(error) => write!(f, "{error}"),
            Self::NoMotor { index } => write!(f, "rotor {index} has no motor"),
            Self::Allocation(error) => write!(f, "{error}"),
            Self::Voltage { bus_v } => {
                write!(
                    f,
                    "the bus voltage must be positive and finite; found {bus_v}"
                )
            }
        }
    }
}

impl std::error::Error for AllocatorError {}

/// One rotor's thrust model, motor and current limit.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Drive {
    coefficients: QuadraticCoefficients,
    motor: MotorModel,
    current_limit_a: Option<f64>,
}

impl Drive {
    /// The steady speed at full command from a bus at `bus_v`, Eq. (MOT-7) at `d = 1`, rad/s.
    fn voltage_speed_rad_s(&self, bus_v: f64) -> f64 {
        let k_q = self.coefficients.torque_n_m_s2();
        self.motor.full_speed_rad_s(bus_v, k_q).max(0.0)
    }

    /// The steady speed at the current limit, rad/s, Eq. (ALLOC-9): zero if the limit is not
    /// above the no-load current. Without a limit, or for the lag tier, which has no current,
    /// there is no such speed and this is infinite.
    fn current_speed_rad_s(&self) -> f64 {
        let (MotorModel::Dc(motor), Some(limit_a)) = (&self.motor, self.current_limit_a) else {
            return f64::INFINITY;
        };
        let per_square = self.coefficients.torque_n_m_s2() * motor.kv_rad_s_v();
        ((limit_a - motor.no_load_current_a()).max(0.0) / per_square).sqrt()
    }

    /// The most thrust held from a bus at `bus_v`, N, Eq. (ALLOC-8).
    fn max_thrust_n(&self, bus_v: f64) -> f64 {
        let speed = self
            .voltage_speed_rad_s(bus_v)
            .min(self.current_speed_rad_s());
        self.coefficients.thrust_n_s2() * speed * speed
    }
}

/// ESC commands for one request.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Commands {
    /// The allocation of the request between the rotors.
    pub allocation: Allocation,
    /// Each rotor's ESC command, 0 to 1, holding its allocated thrust in steady state.
    pub duty: Thrusts,
    /// Each rotor's speed at its allocated thrust, rad/s.
    pub speed_rad_s: Thrusts,
    /// The most thrust each rotor holds at this bus voltage within its current limit, N.
    pub max_thrust_n: Thrusts,
    /// The rotor's largest thrust is set by its motor's or ESC's current limit, not by the bus
    /// voltage.
    pub current_limited: [bool; MAX_ROTORS],
}

/// A multirotor's control allocation.
#[derive(Clone, Debug, PartialEq)]
pub struct Allocator {
    effectiveness: Effectiveness,
    drives: Vec<Drive>,
}

/// The rotor's tier 0 coefficients: written in the file, or generated at the hover calibration.
fn coefficients(
    airframe: &Airframe,
    index: usize,
) -> Result<QuadraticCoefficients, AllocatorError> {
    let rotor = airframe
        .rotors
        .get(index)
        .ok_or(AllocatorError::NoCoefficients { index })?;
    let model = rotor_model(airframe, rotor, Some(RotorTier::Coefficients))
        .map_err(AllocatorError::Model)?;
    match model {
        Some(RotorModel::Coefficients(coefficients)) => Ok(coefficients),
        _ => Err(AllocatorError::NoCoefficients { index }),
    }
}

/// The rotor's motor and current limit.
fn drive(airframe: &Airframe, index: usize) -> Result<(MotorModel, Option<f64>), AllocatorError> {
    let rotor = airframe
        .rotors
        .get(index)
        .ok_or(AllocatorError::NoMotor { index })?;
    let train = drive_train(airframe, rotor, DEFAULT_PHYSICS_HZ)
        .map_err(AllocatorError::Drive)?
        .ok_or(AllocatorError::NoMotor { index })?;
    Ok((train.motor, train.esc.drive().current_limit_a))
}

impl Allocator {
    /// The airframe's allocator.
    ///
    /// # Errors
    ///
    /// An [`AllocatorError`] if a rotor has no tier 0 model or no motor, or the layout is
    /// refused, such as one that cannot yaw.
    pub fn from_airframe(airframe: &Airframe) -> Result<Self, AllocatorError> {
        let cg_m = airframe.mass.cg_m();
        let mut geometry = Vec::with_capacity(airframe.rotors.len());
        let mut drives = Vec::with_capacity(airframe.rotors.len());
        for (index, rotor) in airframe.rotors.iter().enumerate() {
            let coefficients = coefficients(airframe, index)?;
            let (motor, current_limit_a) = drive(airframe, index)?;
            let turning = match rotor.spin.sense() {
                Spin::CounterClockwise => Turning::CounterClockwise,
                Spin::Clockwise => Turning::Clockwise,
            };
            geometry.push(RotorGeometry {
                hub_b: rotor.position_m - cg_m,
                axis_b: rotor.axis,
                turning,
                torque_ratio_m: coefficients.torque_n_m_s2() / coefficients.thrust_n_s2(),
            });
            drives.push(Drive {
                coefficients,
                motor,
                current_limit_a,
            });
        }
        let effectiveness = Effectiveness::new(&geometry).map_err(AllocatorError::Allocation)?;
        Ok(Self {
            effectiveness,
            drives,
        })
    }

    /// The effectiveness matrix and its pseudo-inverse.
    #[must_use]
    pub const fn effectiveness(&self) -> &Effectiveness {
        &self.effectiveness
    }

    /// The most thrust each rotor holds from a bus at `bus_v` within its current limit,
    /// Eq. (ALLOC-8).
    #[must_use]
    pub fn max_thrust_n(&self, bus_v: f64) -> Thrusts {
        let mut limits = [0.0; MAX_ROTORS];
        for (limit, drive) in limits.iter_mut().zip(&self.drives) {
            *limit = drive.max_thrust_n(bus_v);
        }
        limits
    }

    /// The ESC commands for `request` from a bus at `bus_v`: the allocation within each rotor's
    /// largest thrust, then each thrust's command, Eqs. (ALLOC-7) to (ALLOC-9).
    ///
    /// # Errors
    ///
    /// An [`AllocatorError`] for a bus voltage that is not positive and finite, or a request
    /// that is not finite.
    pub fn commands(&self, request: Wrench, bus_v: f64) -> Result<Commands, AllocatorError> {
        if !(bus_v.is_finite() && bus_v > 0.0) {
            return Err(AllocatorError::Voltage { bus_v });
        }
        let max_thrust_n = self.max_thrust_n(bus_v);
        let limits = max_thrust_n.get(..self.drives.len()).unwrap_or_default();
        let allocation = self
            .effectiveness
            .allocate(request, limits)
            .map_err(AllocatorError::Allocation)?;
        let mut duty = [0.0; MAX_ROTORS];
        let mut speed_rad_s = [0.0; MAX_ROTORS];
        let mut current_limited = [false; MAX_ROTORS];
        let rows = duty
            .iter_mut()
            .zip(speed_rad_s.iter_mut())
            .zip(current_limited.iter_mut())
            .zip(allocation.thrust_n)
            .zip(&self.drives);
        for ((((command, held), limited), thrust), drive) in rows {
            let k_q = drive.coefficients.torque_n_m_s2();
            let speed = (thrust / drive.coefficients.thrust_n_s2()).sqrt();
            *held = speed;
            *command = drive
                .motor
                .duty_for_speed(speed, bus_v, k_q)
                .clamp(0.0, 1.0);
            *limited = drive.current_speed_rad_s() < drive.voltage_speed_rad_s(bus_v);
        }
        Ok(Commands {
            allocation,
            duty,
            speed_rad_s,
            max_thrust_n,
            current_limited,
        })
    }
}
