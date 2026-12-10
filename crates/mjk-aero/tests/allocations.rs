//! An ESC update allocates nothing (#19), nor does a step of a battery driving four motors (#20):
//! 10⁵ ESC updates with a latency and a slew limit, and 10⁴ RKMK4 steps of the power system with
//! a cutoff check after each, under a counting global allocator.
//!
//! This test runs without the test harness (`harness = false`), so no other thread allocates
//! while it measures; `main` panics through an assertion on any allocation.

use mjk_aero::propulsion::{Braking, Drive, Esc};
use mjk_aero::propulsion::{
    BusRotor, Cell, ConstantLoad, DcMotor, MotorModel, OcvTable, Pack, PowerState, PowerSystem,
    RcPair,
};
use mjk_alloc_counter::{CountingAllocator, allocations};
use mjk_dynamics::{Integrator, Rkmk4};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const UPDATES: u32 = 100_000;

fn main() {
    let drive = Drive {
        braking: Braking::Active,
        current_limit_a: Some(20.0),
    };
    let esc = Esc::new(0.002, Some(40.0), drive, 1000);
    assert!(esc.is_ok(), "a usable ESC");
    let Ok(esc) = esc else { return };
    let mut state = esc.start(0.0);
    let before = allocations();
    for tick in 0..UPDATES {
        let command = if tick % 500 < 250 { 0.8 } else { 0.2 };
        let _: f64 = state.update(command);
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "{UPDATES} ESC updates allocated {during} times");
    println!("allocations: {UPDATES} ESC updates with no allocation");
    power_steps(drive);
}

const STEPS: u32 = 10_000;

/// A 3-cell pack with a cutoff driving four motors, stepped by RKMK4 at 1 kHz.
fn power_steps(drive: Drive) {
    let built = OcvTable::new(&[(0.0, 3.5), (0.5, 3.8), (1.0, 4.2)])
        .and_then(|ocv| Cell::new(ocv, 10_800.0, 0.01))
        .and_then(|cell| Ok(cell.with_rc(RcPair::new(0.008, 2500.0)?)))
        .and_then(|cell| cell.with_cutoff(3.3))
        .and_then(|cell| Pack::new(cell, 3));
    let motor = DcMotor::new(96.3, 0.117, 0.4, 8.5e-5);
    assert!(built.is_ok() && motor.is_ok(), "a usable pack and motor");
    let (Ok(pack), Ok(motor)) = (built, motor) else {
        return;
    };
    let rotor = BusRotor {
        motor: MotorModel::Dc(motor),
        load: ConstantLoad { torque_n_m: 0.02 },
        duty: 0.7,
        drive,
    };
    let mut system = PowerSystem::new(pack, [rotor; 4]);
    let mut y = PowerState::<4>::default();
    let before = allocations();
    for tick in 0..STEPS {
        let time_s = f64::from(tick) * 1e-3;
        y = Rkmk4.step(&system, time_s, &y, 1e-3);
        let _: Option<_> = system.check_cutoff(time_s, &y);
    }
    let during = allocations() - before;
    assert_eq!(
        during, 0,
        "{STEPS} power-system steps allocated {during} times"
    );
    println!("allocations: {STEPS} power-system steps with no allocation");
}
