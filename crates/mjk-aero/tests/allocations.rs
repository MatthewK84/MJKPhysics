//! An ESC update allocates nothing (#19), nor does a step of a battery driving four motors (#20),
//! nor a propeller solve (#21), nor a rotor solve in oblique flow (#22) or in a given induced flow
//! (#109), nor a calibration of the rotor tiers and their loads (#23): 10⁵ ESC updates with a
//! latency and a slew limit, 10⁴ RKMK4 steps of the power system with a cutoff check after each,
//! 10³ BEMT solves, 40 solves of each kind with flapping blades, and a hover calibration, a
//! generated table and 40 loads of each tier, under a counting global allocator.
//!
//! This test runs without the test harness (`harness = false`), so no other thread allocates
//! while it measures; `main` panics through an assertion on any allocation.

use mjk_aero::propulsion::{Braking, Drive, Esc};
use mjk_aero::propulsion::{
    BusRotor, Cell, ConstantLoad, DcMotor, MotorModel, OcvTable, Pack, PowerState, PowerSystem,
    RcPair,
};
use mjk_aero::rotor::{
    Blade, FlapHinge, Losses, Polar, PolarRow, Propeller, RelativeWind, RotorError, RotorModel,
    RotorTier, Spin, Station, advance_table, calibrate,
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
    propeller_solves();
    oblique_solves();
    tier_loads();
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

const SOLVES: u32 = 1000;

fn test_propeller() -> Result<Propeller, RotorError> {
    let degree = core::f64::consts::PI / 180.0;
    let lift: Vec<f64> = (0..61)
        .map(|k| 2.0 * core::f64::consts::PI * (f64::from(k) * 0.5 - 10.0) * degree)
        .collect();
    let drag = vec![0.02; lift.len()];
    let row = PolarRow {
        reynolds: 1e5,
        first_alpha_rad: -10.0 * degree,
        alpha_step_rad: 0.5 * degree,
        lift: &lift,
        drag: &drag,
    };
    let station = |radius_ratio, chord_ratio, twist_deg: f64| Station {
        radius_ratio,
        chord_ratio,
        twist_rad: twist_deg * degree,
    };
    let stations = [station(0.15, 0.11, 21.0), station(1.0, 0.04, 5.0)];
    let losses = Losses {
        tip: true,
        root: true,
    };
    let blade = Blade::new(0.127, 2, &stations, 40, losses)?;
    Ok(Propeller::new(blade, Polar::new(&[row], 5.0)?))
}

/// A two-bladed 10-inch propeller with a thin-airfoil polar, solved across climb speeds.
fn propeller_solves() {
    let built = test_propeller();
    let air = mjk_env::Atmosphere::standard().at(0.0);
    assert!(built.is_ok() && air.is_ok(), "a usable propeller and air");
    let (Ok(propeller), Ok(air)) = (built, air) else {
        return;
    };
    let mut solved = 0_u32;
    let before = allocations();
    for solve in 0..SOLVES {
        let climb_m_s = f64::from(solve % 20);
        solved += u32::from(propeller.solve(600.0, climb_m_s, &air).is_ok());
    }
    let during = allocations() - before;
    assert_eq!(
        during, 0,
        "{SOLVES} propeller solves allocated {during} times"
    );
    assert_eq!(solved, SOLVES, "every solve succeeds");
    println!("allocations: {SOLVES} propeller solves with no allocation");
}

const OBLIQUE_SOLVES: u32 = 40;

/// The same propeller on a flap hinge, solved across edgewise speeds and both spins.
fn oblique_solves() {
    let built = test_propeller()
        .and_then(|propeller| Ok(propeller.with_flap_hinge(FlapHinge::new(5.0, 1.2)?)));
    let air = mjk_env::Atmosphere::standard().at(0.0);
    assert!(built.is_ok() && air.is_ok(), "a usable propeller and air");
    let (Ok(propeller), Ok(air)) = (built, air) else {
        return;
    };
    let mut solved = 0_u32;
    let before = allocations();
    for solve in 0..OBLIQUE_SOLVES {
        let wind = RelativeWind {
            axial_m_s: 1.0,
            edgewise_m_s: f64::from(solve % 10),
        };
        let spin = if solve % 2 == 0 {
            Spin::CounterClockwise
        } else {
            Spin::Clockwise
        };
        solved += u32::from(propeller.solve_oblique(600.0, wind, spin, &air).is_ok());
        let unsteady = propeller.inflow_profile(600.0, &air).and_then(|profile| {
            let hover = profile.hover();
            propeller.solve_with_inflow(600.0, wind, spin, &air, &profile, &hover)
        });
        solved += u32::from(unsteady.is_ok());
    }
    let during = allocations() - before;
    assert_eq!(
        during, 0,
        "{OBLIQUE_SOLVES} oblique solves allocated {during} times"
    );
    assert_eq!(solved, 2 * OBLIQUE_SOLVES, "every solve succeeds");
    println!("allocations: {OBLIQUE_SOLVES} oblique solves of each kind with no allocation");
}

const TIER_LOADS: u32 = 40;

/// Tiers 0 and 1 generated from the hinged propeller at 2 N of hover thrust, then every tier's
/// loads across edgewise speeds.
fn tier_loads() {
    let built = test_propeller()
        .and_then(|propeller| Ok(propeller.with_flap_hinge(FlapHinge::new(5.0, 1.2)?)));
    let air = mjk_env::Atmosphere::standard().at(0.0);
    assert!(built.is_ok() && air.is_ok(), "a usable propeller and air");
    let (Ok(propeller), Ok(air)) = (built, air) else {
        return;
    };
    let before = allocations();
    let generated = calibrate(&propeller, 2.0, &air).and_then(|calibration| {
        let table = advance_table(&propeller, calibration.speed_rad_s, &air, 0.8, 17)?;
        Ok((calibration, calibration.coefficients()?, table))
    });
    assert!(generated.is_ok(), "a calibration");
    let Ok((calibration, coefficients, table)) = generated else {
        return;
    };
    let mut solved = 0_u32;
    for tier in RotorTier::ALL {
        let model = match tier {
            RotorTier::Coefficients => RotorModel::Coefficients(coefficients),
            RotorTier::Table => RotorModel::Table(table),
            RotorTier::Bemt => RotorModel::Bemt(propeller),
            RotorTier::BemtOblique => RotorModel::BemtOblique(propeller),
        };
        for solve in 0..TIER_LOADS {
            let wind = RelativeWind {
                axial_m_s: 1.0,
                edgewise_m_s: f64::from(solve % 10),
            };
            let loads = model.loads(calibration.speed_rad_s, wind, Spin::Clockwise, &air);
            solved += u32::from(loads.is_ok());
        }
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "the rotor tiers allocated {during} times");
    assert_eq!(solved, 4 * TIER_LOADS, "every load succeeds");
    println!("allocations: a calibration and {TIER_LOADS} loads of each tier with no allocation");
}
