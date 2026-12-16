//! A multirotor's control allocation from its airframe file
//! ([#25](https://github.com/MatthewK84/MJKPhysics/issues/25)), Eqs. (ALLOC-7) and (ALLOC-8):
//! the effectiveness from the rotors' geometry and tier 0 coefficients, and ESC commands linear
//! in thrust through the inverse of the steady motor and propeller curve at the bus voltage.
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

/// ESC commands for one request.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Commands {
    /// The allocation of the request between the rotors.
    pub allocation: Allocation,
    /// Each rotor's ESC command, 0 to 1, holding its allocated thrust in steady state.
    pub duty: Thrusts,
    /// Each rotor's speed at its allocated thrust, rad/s.
    pub speed_rad_s: Thrusts,
    /// Each rotor's thrust at full command at this bus voltage, N.
    pub max_thrust_n: Thrusts,
    /// The rotor's steady current at its command is above its motor's or ESC's limit.
    pub over_current: [bool; MAX_ROTORS],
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

    /// Each rotor's thrust at full command from a bus at `bus_v`, Eq. (ALLOC-8).
    #[must_use]
    pub fn max_thrust_n(&self, bus_v: f64) -> Thrusts {
        let mut limits = [0.0; MAX_ROTORS];
        for (limit, drive) in limits.iter_mut().zip(&self.drives) {
            let k_q = drive.coefficients.torque_n_m_s2();
            let speed = drive.motor.full_speed_rad_s(bus_v, k_q).max(0.0);
            *limit = drive.coefficients.thrust_n_s2() * speed * speed;
        }
        limits
    }

    /// The ESC commands for `request` from a bus at `bus_v`: the allocation within each rotor's
    /// thrust at full command, then each thrust's command, Eqs. (ALLOC-7) and (ALLOC-8).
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
        let mut over_current = [false; MAX_ROTORS];
        let rows = duty
            .iter_mut()
            .zip(speed_rad_s.iter_mut())
            .zip(over_current.iter_mut())
            .zip(allocation.thrust_n)
            .zip(&self.drives);
        for ((((command, held), over), thrust), drive) in rows {
            let k_q = drive.coefficients.torque_n_m_s2();
            let speed = (thrust / drive.coefficients.thrust_n_s2()).sqrt();
            *held = speed;
            *command = drive
                .motor
                .duty_for_speed(speed, bus_v, k_q)
                .clamp(0.0, 1.0);
            *over = steady_current_a(&drive.motor, speed, k_q)
                > drive.current_limit_a.unwrap_or(f64::INFINITY);
        }
        Ok(Commands {
            allocation,
            duty,
            speed_rad_s,
            max_thrust_n,
            over_current,
        })
    }
}

/// The motor's current holding `speed_rad_s` against `k_q·ω²`: `I₀ + k_Q·ω²·K_v` for the DC
/// model, zero for the lag tier, which has no current.
fn steady_current_a(motor: &MotorModel, speed_rad_s: f64, k_q: f64) -> f64 {
    match motor {
        MotorModel::Dc(dc) => {
            dc.no_load_current_a() + k_q * speed_rad_s * speed_rad_s * dc.kv_rad_s_v()
        }
        MotorModel::Lag(_) => 0.0,
    }
}
