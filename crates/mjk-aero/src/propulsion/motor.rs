//! The brushless motor ([#19](https://github.com/MatthewK84/MJKPhysics/issues/19)): a DC-equivalent
//! model, Eqs. (MOT-1) to (MOT-7), and a first-order lag tier, Eq. (MOT-8).
//!
//! The DC-equivalent model treats the motor and its commutation as a DC motor with back-EMF
//! constant `1/K_v`. Winding inductance is neglected, so the current follows the applied voltage
//! at once: L/R is short next to the mechanical time constant of tens of milliseconds. The only
//! state is the rotor's speed, a non-negative magnitude; the direction it turns comes from the
//! airframe.

use std::fmt;

/// What the ESC does when the applied voltage is below the motor's back-EMF.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Braking {
    /// The ESC drives the winding down to the applied voltage, so current can reverse and brake
    /// the motor, returning energy to the supply.
    Active,
    /// The current cannot reverse: the motor coasts, slowed only by its friction and its load.
    None,
}

/// How the ESC drives the motor: its braking, and the largest current it allows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drive {
    /// Braking.
    pub braking: Braking,
    /// The largest current, A; none means unlimited.
    pub current_limit_a: Option<f64>,
}

/// What the motor sees in one step: the ESC's duty cycle, the supply voltage, and how it drives.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriveInput {
    /// Duty cycle, from 0 to 1.
    pub duty: f64,
    /// Supply voltage, V.
    pub supply_v: f64,
    /// Braking and current limit.
    pub drive: Drive,
}

impl DriveInput {
    /// The average voltage at the motor's terminals, Eq. (MOT-9).
    #[must_use]
    pub fn voltage_v(&self) -> f64 {
        self.duty * self.supply_v
    }
}

/// Why a motor's parameters are not usable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorError {
    /// The parameter.
    pub name: &'static str,
    /// Its value.
    pub value: f64,
    /// True if zero is allowed.
    pub zero_allowed: bool,
}

impl std::error::Error for MotorError {}

impl fmt::Display for MotorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let rule = if self.zero_allowed {
            "finite and not negative"
        } else {
            "positive and finite"
        };
        write!(f, "{} must be {rule}; found {}", self.name, self.value)
    }
}

pub(super) fn check(name: &'static str, value: f64, zero_allowed: bool) -> Result<f64, MotorError> {
    let usable = value.is_finite() && (value > 0.0 || (zero_allowed && value >= 0.0));
    if usable {
        return Ok(value);
    }
    Err(MotorError {
        name,
        value,
        zero_allowed,
    })
}

/// A DC-equivalent brushless motor turning a rotor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DcMotor {
    kv_rad_s_v: f64,
    resistance_ohm: f64,
    no_load_current_a: f64,
    inertia_kg_m2: f64,
}

/// The motor's electrical and mechanical state at one instant, Eq. (MOT-10).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OperatingPoint {
    /// Winding current, A; negative while braking.
    pub current_a: f64,
    /// Torque on the rotor, N·m.
    pub torque_n_m: f64,
    /// Power into the winding, V·i, W.
    pub electrical_power_w: f64,
    /// Power to the rotor, τ·ω, W.
    pub mechanical_power_w: f64,
    /// Current drawn from the supply through a lossless ESC, d·i, A.
    pub supply_current_a: f64,
}

impl DcMotor {
    /// A motor with speed constant `kv_rad_s_v`, winding resistance `resistance_ohm`, no-load
    /// current `no_load_current_a`, turning a rotor of inertia `inertia_kg_m2` (motor and
    /// propeller together).
    ///
    /// # Errors
    ///
    /// A [`MotorError`] if the speed constant, resistance or inertia is not positive and finite,
    /// or the no-load current is negative or not finite.
    pub fn new(
        kv_rad_s_v: f64,
        resistance_ohm: f64,
        no_load_current_a: f64,
        inertia_kg_m2: f64,
    ) -> Result<Self, MotorError> {
        Ok(Self {
            kv_rad_s_v: check("the speed constant", kv_rad_s_v, false)?,
            resistance_ohm: check("the resistance", resistance_ohm, false)?,
            no_load_current_a: check("the no-load current", no_load_current_a, true)?,
            inertia_kg_m2: check("the inertia", inertia_kg_m2, false)?,
        })
    }

    /// Speed constant, rad/(s·V).
    #[must_use]
    pub const fn kv_rad_s_v(&self) -> f64 {
        self.kv_rad_s_v
    }

    /// Winding resistance, Ω.
    #[must_use]
    pub const fn resistance_ohm(&self) -> f64 {
        self.resistance_ohm
    }

    /// No-load current, A.
    #[must_use]
    pub const fn no_load_current_a(&self) -> f64 {
        self.no_load_current_a
    }

    /// Inertia of the rotor, kg·m².
    #[must_use]
    pub const fn inertia_kg_m2(&self) -> f64 {
        self.inertia_kg_m2
    }

    /// The winding current at `speed_rad_s` with `voltage_v` applied, Eqs. (MOT-1) and (MOT-2):
    /// the free current, held within the drive's limits. Without active braking it cannot
    /// reverse.
    #[must_use]
    pub fn current_a(&self, speed_rad_s: f64, voltage_v: f64, drive: Drive) -> f64 {
        // Eq. (MOT-1)
        let free = (voltage_v - speed_rad_s / self.kv_rad_s_v) / self.resistance_ohm;
        if free.is_nan() {
            // Seen, not hidden: `min` and `max` would replace it with a limit.
            return free;
        }
        let limit = drive.current_limit_a.unwrap_or(f64::INFINITY);
        let floor = match drive.braking {
            Braking::Active => -limit,
            Braking::None => 0.0,
        };
        // Eq. (MOT-2)
        free.min(limit).max(floor)
    }

    /// The torque on the rotor from `current_a`, Eq. (MOT-3): `K_t = 1/K_v` in SI units, less
    /// the friction the no-load current stands for.
    #[must_use]
    pub fn torque_n_m(&self, current_a: f64) -> f64 {
        (current_a - self.no_load_current_a) / self.kv_rad_s_v
    }

    /// The rotor's angular acceleration, Eq. (MOT-4). At rest, a net torque against the spin
    /// direction holds it at rest rather than reversing it.
    #[must_use]
    pub fn acceleration(
        &self,
        speed_rad_s: f64,
        voltage_v: f64,
        load_n_m: f64,
        drive: Drive,
    ) -> f64 {
        let torque = self.torque_n_m(self.current_a(speed_rad_s, voltage_v, drive));
        let rate = (torque - load_n_m) / self.inertia_kg_m2;
        if speed_rad_s <= 0.0 && rate < 0.0 {
            return 0.0;
        }
        rate
    }

    /// Current, torque and power at `speed_rad_s` with `input` applied, Eq. (MOT-10).
    #[must_use]
    pub fn operating_point(&self, speed_rad_s: f64, input: &DriveInput) -> OperatingPoint {
        let voltage = input.voltage_v();
        let current_a = self.current_a(speed_rad_s, voltage, input.drive);
        let torque_n_m = self.torque_n_m(current_a);
        OperatingPoint {
            current_a,
            torque_n_m,
            electrical_power_w: voltage * current_a,
            mechanical_power_w: torque_n_m * speed_rad_s,
            supply_current_a: input.duty * current_a,
        }
    }

    /// The steady speed under a constant load torque, Eq. (MOT-5), while the current is within
    /// its limits and the speed positive.
    #[must_use]
    pub fn steady_speed(&self, voltage_v: f64, load_n_m: f64) -> f64 {
        let current = self.no_load_current_a + load_n_m * self.kv_rad_s_v;
        self.kv_rad_s_v * (voltage_v - self.resistance_ohm * current)
    }

    /// The steady speed under a propeller-like load `coefficient·ω²`, Eq. (MOT-7), while the
    /// current is within its limits and the speed positive.
    #[must_use]
    pub fn steady_speed_quadratic(&self, voltage_v: f64, coefficient_n_m_s2: f64) -> f64 {
        let damping = self.back_emf_damping();
        let drive = (voltage_v / self.resistance_ohm - self.no_load_current_a) / self.kv_rad_s_v;
        // The root of k·ω² + a·ω − c = 0 written without cancellation; it is c/a when k = 0.
        let discriminant = damping * damping + 4.0 * coefficient_n_m_s2 * drive;
        2.0 * drive / (damping + discriminant.sqrt())
    }

    /// The duty cycle that holds `speed_rad_s` steady against a propeller-like load
    /// `coefficient·ω²` from a supply of `supply_v`, the inverse of Eq. (MOT-7) used by control
    /// allocation, Eq. (ALLOC-7): `(ω/K_v + R·(I₀ + coefficient·ω²·K_v)) / V`. It may be above 1,
    /// where the speed is out of reach, and it ignores any current limit.
    #[must_use]
    pub fn duty_for_speed(&self, speed_rad_s: f64, supply_v: f64, coefficient_n_m_s2: f64) -> f64 {
        let current = self.no_load_current_a
            + coefficient_n_m_s2 * speed_rad_s * speed_rad_s * self.kv_rad_s_v;
        (speed_rad_s / self.kv_rad_s_v + self.resistance_ohm * current) / supply_v
    }

    /// The small-signal time constant of the rotor's speed, Eq. (MOT-6), where the load's
    /// torque grows by `load_slope` per rad/s of speed.
    #[must_use]
    pub fn time_constant_s(&self, load_slope: f64) -> f64 {
        self.inertia_kg_m2 / (self.back_emf_damping() + load_slope)
    }

    /// The torque per rad/s with which back-EMF opposes a change of speed, `1/(R·K_v²)`.
    fn back_emf_damping(&self) -> f64 {
        1.0 / (self.resistance_ohm * self.kv_rad_s_v * self.kv_rad_s_v)
    }
}

/// The most points a lag motor's speed map holds. The map is stored inline, so it never
/// allocates; twelve keeps a lag motor small enough to copy with each rotor, and holds a thrust
/// stand's table at 10% steps of the command.
pub const MAX_SPEED_MAP_POINTS: usize = 12;

/// Why a speed map is not usable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpeedMapError {
    /// Too few or too many points.
    Length {
        /// The number of points given.
        points: usize,
    },
    /// A duty cycle out of order: they rise strictly from exactly 0 to exactly 1.
    Duty {
        /// The point, counted from 0.
        index: usize,
        /// Its duty cycle.
        duty: f64,
    },
    /// A speed that is negative, not finite, or not above the one before it.
    Speed {
        /// The point, counted from 0.
        index: usize,
        /// Its speed, rad/s.
        speed_rad_s: f64,
    },
}

impl fmt::Display for SpeedMapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Length { points } => write!(
                f,
                "a speed map needs 2 to {MAX_SPEED_MAP_POINTS} points; found {points}"
            ),
            Self::Duty { index, duty } => write!(
                f,
                "a speed map's duty cycles rise strictly from 0 to 1; point {index} has {duty}"
            ),
            Self::Speed { index, speed_rad_s } => write!(
                f,
                "a speed map's speeds are finite, not negative and rising strictly; point {index} \
                 has {speed_rad_s} rad/s"
            ),
        }
    }
}

/// A lag motor's steady speed against its duty cycle, `S(d)` of Eq. (MOT-8): linear between the
/// points, and along the end segments beyond them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpeedMap {
    duty: [f64; MAX_SPEED_MAP_POINTS],
    speed_rad_s: [f64; MAX_SPEED_MAP_POINTS],
    len: usize,
}

impl SpeedMap {
    /// A map through `points`, each a duty cycle and a speed, rad/s.
    ///
    /// # Errors
    ///
    /// A [`SpeedMapError`] for fewer than 2 or more than [`MAX_SPEED_MAP_POINTS`] points, duty
    /// cycles that do not rise strictly from exactly 0 to exactly 1, or speeds that are negative,
    /// not finite or not rising strictly.
    pub fn new(points: &[(f64, f64)]) -> Result<Self, SpeedMapError> {
        let len = points.len();
        if !(2..=MAX_SPEED_MAP_POINTS).contains(&len) {
            return Err(SpeedMapError::Length { points: len });
        }
        let mut map = Self {
            duty: [0.0; MAX_SPEED_MAP_POINTS],
            speed_rad_s: [0.0; MAX_SPEED_MAP_POINTS],
            len,
        };
        let mut previous = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        let slots = map.duty.iter_mut().zip(map.speed_rad_s.iter_mut());
        for (index, ((duty, speed), slot)) in points.iter().copied().zip(slots).enumerate() {
            let end = if index == 0 { Some(0.0) } else { None };
            let end = if index + 1 == len { Some(1.0) } else { end };
            let rising = (0.0..=1.0).contains(&duty) && duty > previous.0;
            if !rising || end.is_some_and(|at| duty.to_bits() != f64::to_bits(at)) {
                return Err(SpeedMapError::Duty { index, duty });
            }
            if !(speed.is_finite() && speed >= 0.0 && speed > previous.1) {
                return Err(SpeedMapError::Speed {
                    index,
                    speed_rad_s: speed,
                });
            }
            *slot.0 = duty;
            *slot.1 = speed;
            previous = (duty, speed);
        }
        Ok(map)
    }

    /// The points, as given: duty cycle and speed, rad/s.
    pub fn points(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.duty
            .iter()
            .copied()
            .zip(self.speed_rad_s.iter().copied())
            .take(self.len)
    }

    /// The steady speed at `duty`, rad/s, `S(d)` of Eq. (MOT-8).
    #[must_use]
    pub fn speed_rad_s(&self, duty: f64) -> f64 {
        let (duties, speeds) = self.columns();
        interpolate(duties, speeds, duty)
    }

    /// The duty cycle whose steady speed is `speed_rad_s`, the inverse of
    /// [`SpeedMap::speed_rad_s`].
    #[must_use]
    pub fn duty(&self, speed_rad_s: f64) -> f64 {
        let (duties, speeds) = self.columns();
        interpolate(speeds, duties, speed_rad_s)
    }

    /// The speed at full duty, rad/s.
    #[must_use]
    pub fn top_speed_rad_s(&self) -> f64 {
        self.speed_rad_s(1.0)
    }

    fn columns(&self) -> (&[f64], &[f64]) {
        let duties = self.duty.get(..self.len).unwrap_or_default();
        let speeds = self.speed_rad_s.get(..self.len).unwrap_or_default();
        (duties, speeds)
    }
}

/// `ys` at `x`: linear between the points of the strictly rising `xs`, and along the end segments
/// beyond them. Both columns hold at least two points.
fn interpolate(xs: &[f64], ys: &[f64], x: f64) -> f64 {
    let last_segment = xs.len().saturating_sub(2);
    let segment = xs
        .partition_point(|upper| *upper <= x)
        .saturating_sub(1)
        .min(last_segment);
    let at = |index: usize| {
        let x_k = xs.get(index).copied().unwrap_or(f64::NAN);
        let y_k = ys.get(index).copied().unwrap_or(f64::NAN);
        (x_k, y_k)
    };
    let (x0, y0) = at(segment);
    let (x1, y1) = at(segment + 1);
    y0 + (y1 - y0) * (x - x0) / (x1 - x0)
}

/// A motor known only by its speed's time constant and its steady speed against duty cycle,
/// Eq. (MOT-8): for airframes where that is all that is published.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LagMotor {
    time_constant_s: f64,
    speeds: SpeedMap,
}

impl LagMotor {
    /// A motor whose speed follows `duty · max_speed_rad_s` with time constant
    /// `time_constant_s`: a speed map from no speed at no duty to `max_speed_rad_s` at full duty.
    ///
    /// # Errors
    ///
    /// A [`MotorError`] if either is not positive and finite.
    pub fn new(time_constant_s: f64, max_speed_rad_s: f64) -> Result<Self, MotorError> {
        let time_constant_s = check("the time constant", time_constant_s, false)?;
        let top = check("the largest speed", max_speed_rad_s, false)?;
        let speeds = SpeedMap::new(&[(0.0, 0.0), (1.0, top)]).map_err(|_| MotorError {
            name: "the largest speed",
            value: top,
            zero_allowed: false,
        })?;
        Ok(Self {
            time_constant_s,
            speeds,
        })
    }

    /// A motor whose speed follows `speeds` with time constant `time_constant_s`.
    ///
    /// # Errors
    ///
    /// A [`MotorError`] if the time constant is not positive and finite.
    pub fn with_speed_map(time_constant_s: f64, speeds: SpeedMap) -> Result<Self, MotorError> {
        Ok(Self {
            time_constant_s: check("the time constant", time_constant_s, false)?,
            speeds,
        })
    }

    /// The time constant, s.
    #[must_use]
    pub const fn time_constant_s(&self) -> f64 {
        self.time_constant_s
    }

    /// The steady speed against duty cycle.
    #[must_use]
    pub const fn speed_map(&self) -> &SpeedMap {
        &self.speeds
    }

    /// The speed at full duty, rad/s.
    #[must_use]
    pub fn max_speed_rad_s(&self) -> f64 {
        self.speeds.top_speed_rad_s()
    }

    /// The duty cycle whose steady speed is `speed_rad_s`.
    #[must_use]
    pub fn duty_for_speed(&self, speed_rad_s: f64) -> f64 {
        self.speeds.duty(speed_rad_s)
    }

    /// The rotor's angular acceleration, Eq. (MOT-8).
    #[must_use]
    pub fn acceleration(&self, speed_rad_s: f64, duty: f64) -> f64 {
        (self.speeds.speed_rad_s(duty) - speed_rad_s) / self.time_constant_s
    }
}

/// A motor of either tier.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MotorModel {
    /// The DC-equivalent model.
    Dc(DcMotor),
    /// The first-order lag tier.
    Lag(LagMotor),
}

impl MotorModel {
    /// The duty cycle that holds `speed_rad_s` steady against a propeller-like load
    /// `coefficient·ω²` from a supply of `supply_v`, Eq. (ALLOC-7): the inverse of Eq. (MOT-7)
    /// for the DC model, and of the speed map `S(d)` for the lag tier, Eq. (MOT-8).
    #[must_use]
    pub fn duty_for_speed(&self, speed_rad_s: f64, supply_v: f64, coefficient_n_m_s2: f64) -> f64 {
        match self {
            Self::Dc(motor) => motor.duty_for_speed(speed_rad_s, supply_v, coefficient_n_m_s2),
            Self::Lag(motor) => motor.duty_for_speed(speed_rad_s),
        }
    }

    /// The steady speed at full duty from a supply of `supply_v` against a propeller-like load
    /// `coefficient·ω²`: Eq. (MOT-7) for the DC model, `S(1)` for the lag tier.
    #[must_use]
    pub fn full_speed_rad_s(&self, supply_v: f64, coefficient_n_m_s2: f64) -> f64 {
        match self {
            Self::Dc(motor) => motor.steady_speed_quadratic(supply_v, coefficient_n_m_s2),
            Self::Lag(motor) => motor.max_speed_rad_s(),
        }
    }

    /// The rotor's angular acceleration at `speed_rad_s` with `input` applied and load torque
    /// `load_n_m`. The lag tier's time constant already includes its load.
    #[must_use]
    pub fn acceleration(&self, speed_rad_s: f64, input: &DriveInput, load_n_m: f64) -> f64 {
        match self {
            Self::Dc(motor) => {
                motor.acceleration(speed_rad_s, input.voltage_v(), load_n_m, input.drive)
            }
            Self::Lag(motor) => motor.acceleration(speed_rad_s, input.duty),
        }
    }
}
