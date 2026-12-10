//! The battery study of [#20](https://github.com/MatthewK84/MJKPhysics/issues/20): the pack
//! through the simulation loop, `World` with RKMK4 at 1 kHz, against its closed forms,
//! Eqs. (BAT-9) to (BAT-11).
//!
//! The test pack is three illustrative LiPo-like cells in series: 3000 mAh, `R₀` = 10 mΩ and an
//! RC pair of 8 mΩ and 2500 F (τ = 20 s) per cell, with an open-circuit voltage linear from 3.5 V
//! empty to 4.2 V full, so the closed forms hold exactly. The motor is the motor study's. Each
//! tolerance comes from an error estimate computed before the run, as in the analytic suite.

use core::f64::consts::PI;
use std::fmt;

use mjk_aero::propulsion::{
    BatteryError, BatteryState, Braking, BusRotor, Cell, ConstantCurrent, ConstantLoad, DcMotor,
    Drive, MotorError, MotorModel, OcvTable, Pack, PowerState, PowerSystem, RcPair,
};
use mjk_dynamics::{Clock, Model, RateError, Rkmk4, World};

use super::check::{Check, tolerance_from};

pub use super::check::markdown;

/// The physics rate.
pub const PHYSICS_HZ: u32 = 1000;

/// The physics step, s.
const STEP_S: f64 = 1.0 / 1000.0;

/// Cells in series.
const CELLS: u32 = 3;

/// Capacity of a cell, A·s (3000 mAh).
const CAPACITY_A_S: f64 = 10_800.0;

/// Series resistance of a cell, Ω.
const R0: f64 = 0.01;

/// The RC pair of a cell, Ω and F.
const R1: f64 = 0.008;
const C1: f64 = 2500.0;

/// The open-circuit voltage of a cell, empty and full, V.
const EMPTY_V: f64 = 3.5;
const FULL_V: f64 = 4.2;

/// The flat pack's open-circuit voltage per cell, V, and its RC capacitance, F.
const FLAT_V: f64 = 3.7;
const FLAT_C1: f64 = 250.0;

/// The discharge current, A.
const CURRENT_A: f64 = 10.0;

const EPSILON: f64 = f64::EPSILON;

/// Why the study could not run. None of these happen with its fixed configuration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BatteryStudyError {
    /// The test pack's parameters are not usable.
    Battery(BatteryError),
    /// The test motor's parameters are not usable.
    Motor(MotorError),
    /// The physics rate is not usable.
    Rate(RateError),
}

impl fmt::Display for BatteryStudyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Battery(error) => write!(f, "the test pack is not usable: {error}"),
            Self::Motor(error) => write!(f, "the test motor is not usable: {error}"),
            Self::Rate(error) => write!(f, "the physics rate is not usable: {error}"),
        }
    }
}

impl From<BatteryError> for BatteryStudyError {
    fn from(error: BatteryError) -> Self {
        Self::Battery(error)
    }
}

impl From<MotorError> for BatteryStudyError {
    fn from(error: MotorError) -> Self {
        Self::Motor(error)
    }
}

impl From<RateError> for BatteryStudyError {
    fn from(error: RateError) -> Self {
        Self::Rate(error)
    }
}

/// The test pack, with a cutoff at `cutoff_v` per cell if one is given.
///
/// # Errors
///
/// None with these parameters; the type is the constructors'.
pub fn test_pack(cutoff_v: Option<f64>) -> Result<Pack, BatteryError> {
    let ocv = OcvTable::new(&[(0.0, EMPTY_V), (1.0, FULL_V)])?;
    let mut cell = Cell::new(ocv, CAPACITY_A_S, R0)?.with_rc(RcPair::new(R1, C1)?);
    if let Some(cutoff) = cutoff_v {
        cell = cell.with_cutoff(cutoff)?;
    }
    Pack::new(cell, CELLS)
}

/// The test pack's cell voltage after `t_s` at constant `current_a` from full and at rest,
/// Eq. (BAT-9).
#[must_use]
pub fn cell_voltage(t_s: f64, current_a: f64) -> f64 {
    let soc = 1.0 - current_a * t_s / CAPACITY_A_S;
    let ocv = EMPTY_V + (FULL_V - EMPTY_V) * soc;
    let polarization = current_a * R1 * (1.0 - libm::exp(-t_s / (R1 * C1)));
    ocv - current_a * R0 - polarization
}

fn count(steps: u32) -> f64 {
    f64::from(steps)
}

fn pack_count() -> f64 {
    f64::from(CELLS)
}

/// A pack on a constant-current load.
struct Bench {
    system: ConstantCurrent,
}

impl Model for Bench {
    type System = ConstantCurrent;

    fn system(&self) -> &ConstantCurrent {
        &self.system
    }

    fn update(&mut self, _: &Clock, _: &BatteryState) {}
}

/// The state after `steps` steps at `current_a`, from `start`.
fn discharge(
    pack: &Pack,
    current_a: f64,
    start: BatteryState,
    steps: u32,
) -> Result<BatteryState, BatteryStudyError> {
    let model = Bench {
        system: ConstantCurrent {
            pack: *pack,
            current_a,
        },
    };
    let mut world = World::new(model, Rkmk4, start, PHYSICS_HZ)?;
    for _ in 0..steps {
        world.step();
    }
    Ok(*world.current())
}

/// The instantaneous drop `n·i·R₀` when the load is applied, Eq. (BAT-4).
fn instant_drop(pack: &Pack) -> Check {
    let full = BatteryState::default();
    let closed = pack_count() * (FULL_V - CURRENT_A * R0);
    let simulated = pack.terminal_v(&full, CURRENT_A);
    let estimate = 10.0 * EPSILON * closed;
    let why = format!(
        "Eq. (BAT-4) at the full, rested state is a few operations: rounding, 10ε·V = \
         {estimate:.1e} V."
    );
    Check::new(
        "Terminal voltage as 10 A is applied, full",
        closed,
        simulated,
        "V",
    )
    .with_tolerance(tolerance_from(estimate), why)
}

/// The terminal voltage one RC time constant into the discharge, Eq. (BAT-9).
fn transient(pack: &Pack) -> Result<Check, BatteryStudyError> {
    let tau = R1 * C1;
    let steps = 20_000;
    let state = discharge(pack, CURRENT_A, BatteryState::default(), steps)?;
    let closed = pack_count() * cell_voltage(tau, CURRENT_A);
    let simulated = pack.terminal_v(&state, CURRENT_A);
    let truncation = count(steps) * libm::pow(STEP_S / tau, 5.0) / 120.0 * CURRENT_A * R1;
    let rounding = count(steps) * EPSILON * closed;
    let estimate = truncation + rounding;
    let why = format!(
        "RK4's truncation of e^(−h/τ), N·(h/τ)⁵/120·i·R₁ = {truncation:.1e}, is negligible \
         beside rounding, N·ε·V = {rounding:.1e} over N = {steps} steps: {estimate:.1e} V. \
         Charge counting is linear in time, which RK4 integrates exactly."
    );
    Ok(Check::new(
        "Terminal voltage at t = τ = 20 s, 10 A",
        closed,
        simulated,
        "V",
    )
    .with_tolerance(tolerance_from(estimate), why))
}

/// After fifteen time constants the voltage sits `n·i·(R₀ + R₁)` below the open-circuit
/// voltage, Eq. (BAT-10), and the state of charge has fallen by `i·t/Q`, Eq. (BAT-1).
fn steady_state(pack: &Pack) -> Result<Vec<Check>, BatteryStudyError> {
    let steps = 300_000;
    let t = count(steps) * STEP_S;
    let state = discharge(pack, CURRENT_A, BatteryState::default(), steps)?;
    let soc = pack.state_of_charge(&state);
    let open = pack_count() * pack.cell().ocv().voltage_v(soc);
    let drop = open - pack.terminal_v(&state, CURRENT_A);
    let closed_drop = pack_count() * CURRENT_A * (R0 + R1);
    let tail = pack_count() * CURRENT_A * R1 * libm::exp(-t / (R1 * C1));
    let rounding = count(steps) * EPSILON * open;
    let estimate = tail + rounding;
    let why_drop = format!(
        "The transient left after T = 15τ, n·i·R₁·e^(−T/τ) = {tail:.1e}, plus rounding N·ε·V = \
         {rounding:.1e} over N = {steps} steps: {estimate:.1e} V."
    );
    let closed_soc = 100.0 * (1.0 - CURRENT_A * t / CAPACITY_A_S);
    let soc_estimate = 100.0 * count(steps) * EPSILON;
    let why_soc = format!(
        "Charge counting integrates a constant current, which RK4 does exactly: rounding, \
         N·ε·100 % = {soc_estimate:.1e} %."
    );
    Ok(vec![
        Check::new(
            "Steady-state drop below OCV, 10 A, after 300 s",
            closed_drop,
            drop,
            "V",
        )
        .with_tolerance(tolerance_from(estimate), why_drop),
        Check::new(
            "State of charge after 300 s at 10 A",
            closed_soc,
            100.0 * soc,
            "%",
        )
        .with_tolerance(tolerance_from(soc_estimate), why_soc),
    ])
}

/// The RC pair relaxing after the load is removed: the voltage recovers toward the
/// open-circuit voltage as `e^(−t/τ)`, Eq. (BAT-11).
fn recovery(pack: &Pack) -> Result<Check, BatteryStudyError> {
    let tau = R1 * C1;
    let steps = 20_000;
    let start = BatteryState {
        charge_drawn_a_s: 0.0,
        rc_voltage_v: CURRENT_A * R1,
    };
    let state = discharge(pack, 0.0, start, steps)?;
    let closed = pack_count() * (FULL_V - CURRENT_A * R1 * libm::exp(-1.0));
    let simulated = pack.terminal_v(&state, 0.0);
    let rounding = count(steps) * EPSILON * closed;
    let why = format!(
        "RK4's truncation of e^(−h/τ) is negligible at h/τ = {:.0e}; rounding, N·ε·V = \
         {rounding:.1e} V over N = {steps} steps.",
        STEP_S / tau
    );
    Ok(Check::new(
        "Voltage recovery τ = 20 s after a 10 A load ends",
        closed,
        simulated,
        "V",
    )
    .with_tolerance(tolerance_from(rounding), why))
}

/// The study's motor: the motor study's 2212-class outrunner.
fn test_motor() -> Result<DcMotor, MotorError> {
    DcMotor::new(920.0 * 2.0 * PI / 60.0, 0.117, 0.4, 8.5e-5)
}

/// A pack driving one rotor, its cutoff checked after every step.
struct Vehicle {
    system: PowerSystem<ConstantLoad, 1>,
}

impl Model for Vehicle {
    type System = PowerSystem<ConstantLoad, 1>;

    fn system(&self) -> &PowerSystem<ConstantLoad, 1> {
        &self.system
    }

    fn update(&mut self, _: &Clock, _: &PowerState<1>) {}

    fn after_step(&mut self, clock: &Clock, y: &mut PowerState<1>) {
        let _: Option<_> = self.system.check_cutoff(clock.time_s(), y);
    }
}

type VehicleWorld = World<Vehicle, Rkmk4>;

fn vehicle(pack: &Pack, rotor: BusRotor<ConstantLoad>) -> Result<VehicleWorld, BatteryStudyError> {
    let model = Vehicle {
        system: PowerSystem::new(*pack, [rotor]),
    };
    Ok(World::new(model, Rkmk4, PowerState::default(), PHYSICS_HZ)?)
}

/// The motor test's pack: the test cell's resistances, a flat 3.7 V open-circuit voltage so the
/// operating point holds still as charge is drawn, and a 2 s RC pair (250 F) so it settles in a
/// minute.
///
/// # Errors
///
/// None with these parameters; the type is the constructors'.
pub fn flat_pack() -> Result<Pack, BatteryError> {
    let ocv = OcvTable::new(&[(0.0, FLAT_V), (1.0, FLAT_V)])?;
    let cell = Cell::new(ocv, CAPACITY_A_S, R0)?.with_rc(RcPair::new(R1, FLAT_C1)?);
    Pack::new(cell, CELLS)
}

/// A motor at full duty fed by the flat pack, settled under a constant load: the bus sags by the
/// pack's resistance times the motor's current, and the motor turns at its steady speed for
/// that voltage, Eqs. (BAT-6) and (MOT-5).
fn battery_fed_motor() -> Result<Vec<Check>, BatteryStudyError> {
    let pack = flat_pack()?;
    let motor = test_motor()?;
    let load = 0.05;
    let rotor = BusRotor {
        motor: MotorModel::Dc(motor),
        load: ConstantLoad { torque_n_m: load },
        duty: 1.0,
        drive: Drive {
            braking: Braking::Active,
            current_limit_a: None,
        },
    };
    let mut world = vehicle(&pack, rotor)?;
    let steps = 60_000;
    for _ in 0..steps {
        world.step();
    }
    let y = *world.current();
    let bus = world.model().system.bus(&y);
    let current = motor.no_load_current_a() + load * motor.kv_rad_s_v();
    let open = pack_count() * FLAT_V;
    let closed_v = open - pack_count() * (R0 + R1) * current;
    let closed_speed = motor.steady_speed(closed_v, load);
    let tail = pack_count() * current * R1 * libm::exp(-count(steps) * STEP_S / (R1 * FLAT_C1));
    let rounding = count(steps) * EPSILON * open;
    let estimate = tail + rounding;
    let why = format!(
        "The RC transient left after T = 30τ, n·i·R₁·e^(−T/τ) = {tail:.1e} V, plus rounding \
         N·ε·V = {rounding:.1e}: {estimate:.1e} V, and K_v times that in speed. The motor's \
         own transient, τ = 0.09 s, is gone."
    );
    let speed_estimate = motor.kv_rad_s_v() * estimate;
    Ok(vec![
        Check::new(
            "Bus voltage, motor at 0.05 N·m, after 60 s",
            closed_v,
            bus.voltage_v,
            "V",
        )
        .with_tolerance(tolerance_from(estimate), why.clone()),
        Check::new(
            "Motor speed on the sagging bus, 0.05 N·m",
            closed_speed,
            y.speeds[0].speed_rad_s,
            "rad/s",
        )
        .with_tolerance(tolerance_from(speed_estimate), why),
    ])
}

/// The time at which the closed form, Eq. (BAT-9), reaches `cutoff_v` at `current_a`, by
/// bisection: the voltage falls monotonically under a constant discharge.
fn crossing_s(cutoff_v: f64, current_a: f64) -> f64 {
    let (mut low, mut high) = (0.0, CAPACITY_A_S / current_a);
    for _ in 0..200 {
        let middle = 0.5 * (low + high);
        if cell_voltage(middle, current_a) > cutoff_v {
            low = middle;
        } else {
            high = middle;
        }
    }
    high
}

/// A stalled rotor held at its 30 A current limit is a constant-current load: the cutoff fires
/// when the closed form says, to within a step, and the pack then delivers nothing, Eq. (BAT-8).
fn cutoff() -> Result<Vec<Check>, BatteryStudyError> {
    let (cutoff_v, limit) = (3.3, 30.0);
    let rotor = BusRotor {
        motor: MotorModel::Dc(test_motor()?),
        load: ConstantLoad { torque_n_m: 1.0 },
        duty: 1.0,
        drive: Drive {
            braking: Braking::Active,
            current_limit_a: Some(limit),
        },
    };
    let mut world = vehicle(&test_pack(Some(cutoff_v))?, rotor)?;
    // The closed form crosses at about 185 s; 400 s of steps is ample.
    for _ in 0..400_000 {
        if !world.model().system.connected() {
            break;
        }
        world.step();
    }
    let event_s = world
        .model()
        .system
        .cutoff()
        .map_or(f64::NAN, |event| event.time_s);
    world.step();
    let after = world.model().system.bus(world.current());
    let closed = crossing_s(cutoff_v, limit);
    let why_time = format!(
        "The cutoff is checked after each step, so it fires up to one step, h = {STEP_S:.0e} s, \
         after the crossing; the voltage's own error, about 10⁻¹⁰ V, moves the crossing by \
         under 10⁻⁷ s."
    );
    let why_current = "Exact: a disconnected pack gives 0 V and 0 A.".to_owned();
    Ok(vec![
        Check::new(
            "Cutoff at 3.3 V a cell, stalled rotor at 30 A",
            closed,
            event_s,
            "s",
        )
        .with_tolerance(tolerance_from(STEP_S), why_time),
        Check::new("Pack current after the cutoff", 0.0, after.current_a, "A")
            .with_tolerance(0.0, why_current),
    ])
}

/// Every check of the study.
///
/// # Errors
///
/// Only if the test pack or motor were not usable, which tests rule out.
pub fn battery_study() -> Result<Vec<Check>, BatteryStudyError> {
    let pack = test_pack(None)?;
    let mut checks = vec![instant_drop(&pack), transient(&pack)?];
    checks.extend(steady_state(&pack)?);
    checks.push(recovery(&pack)?);
    checks.extend(battery_fed_motor()?);
    checks.extend(cutoff()?);
    Ok(checks)
}

/// True if every check passed.
#[must_use]
pub fn passed(checks: &[Check]) -> bool {
    checks.iter().all(Check::passed)
}
