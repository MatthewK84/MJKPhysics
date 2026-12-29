//! The battery (#20): the open-circuit voltage table, each tier's equations, the bus-voltage
//! solve that couples the pack to its motors, and the low-voltage cutoff.

use mjk_aero::propulsion::{
    BatteryError, BatteryState, Braking, BusRotor, Cell, ConstantCurrent, ConstantLoad, DcMotor,
    Drive, LagMotor, MAX_OCV_POINTS, MotorError, MotorModel, MotorSpeed, OcvTable, Pack,
    PowerState, PowerSystem, RcPair,
};
use mjk_dynamics::{Coordinates, LieSystem, System};
use mjk_math::state_hash;

/// 920 rpm/V in rad/(s·V).
const KV: f64 = 920.0 * 2.0 * core::f64::consts::PI / 60.0;
const CAPACITY: f64 = 10_800.0;
const R0: f64 = 0.01;
const R1: f64 = 0.008;
const C1: f64 = 2500.0;

const ACTIVE: Drive = Drive {
    braking: Braking::Active,
    current_limit_a: None,
};
const COAST: Drive = Drive {
    braking: Braking::None,
    current_limit_a: None,
};

fn close(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs().max(1.0)
}

fn linear() -> Result<OcvTable, BatteryError> {
    OcvTable::new(&[(0.0, 3.5), (1.0, 4.2)])
}

fn thevenin(cells: u32) -> Result<Pack, BatteryError> {
    let cell = Cell::new(linear()?, CAPACITY, R0)?.with_rc(RcPair::new(R1, C1)?);
    Pack::new(cell, cells)
}

fn motor() -> Result<MotorModel, MotorError> {
    DcMotor::new(KV, 0.117, 0.4, 8.5e-5).map(MotorModel::Dc)
}

fn rotor(duty: f64, drive: Drive) -> Result<BusRotor<ConstantLoad>, MotorError> {
    Ok(BusRotor {
        motor: motor()?,
        load: ConstantLoad { torque_n_m: 0.02 },
        duty,
        drive,
    })
}

#[test]
fn a_table_rises_strictly_within_zero_to_one() {
    assert_eq!(
        OcvTable::new(&[(0.0, 3.5)]),
        Err(BatteryError::TableLength { points: 1 })
    );
    let many = [(0.5, 3.7); MAX_OCV_POINTS + 1];
    assert_eq!(
        OcvTable::new(&many),
        Err(BatteryError::TableLength {
            points: MAX_OCV_POINTS + 1
        })
    );
    assert_eq!(
        OcvTable::new(&[(0.0, 3.5), (0.0, 3.6)]),
        Err(BatteryError::TableOrder { index: 1, soc: 0.0 })
    );
    assert_eq!(
        OcvTable::new(&[(-0.1, 3.5), (1.0, 4.2)]),
        Err(BatteryError::TableOrder {
            index: 0,
            soc: -0.1
        })
    );
    assert_eq!(
        OcvTable::new(&[(0.0, 3.5), (1.5, 4.2)]),
        Err(BatteryError::TableOrder { index: 1, soc: 1.5 })
    );
    assert!(matches!(
        OcvTable::new(&[(0.0, 0.0), (1.0, 4.2)]),
        Err(BatteryError::Parameter { value, .. }) if value == 0.0
    ));
}

#[test]
fn the_table_interpolates_and_extends_its_end_segments() {
    let table = OcvTable::new(&[(0.0, 3.0), (0.2, 3.6), (0.8, 3.9), (1.0, 4.2)]).expect("usable");
    assert!(close(table.voltage_v(0.0), 3.0, 1e-15));
    assert!(close(table.voltage_v(0.1), 3.3, 1e-15));
    assert!(close(table.voltage_v(0.2), 3.6, 1e-15));
    assert!(close(table.voltage_v(0.5), 3.75, 1e-15));
    assert!(close(table.voltage_v(1.0), 4.2, 1e-15));
    // Beyond the table: along the end segments, not held, and flagged.
    assert!(close(table.voltage_v(-0.1), 2.7, 1e-15));
    assert!(close(table.voltage_v(1.1), 4.35, 1e-15));
    assert!(table.contains(0.0) && table.contains(1.0));
    assert!(!table.contains(-0.01) && !table.contains(1.01));
    assert!(table.voltage_v(f64::NAN).is_nan(), "a NaN is seen");
    assert_eq!(table.points().count(), 4);
}

#[test]
fn parameters_must_be_usable() {
    let cases = [
        (
            Cell::new(linear().expect("usable"), 0.0, R0),
            "the capacity",
            0.0,
            false,
        ),
        (
            Cell::new(linear().expect("usable"), CAPACITY, -R0),
            "the cell resistance",
            -R0,
            true,
        ),
    ];
    for (result, name, value, zero_allowed) in cases {
        assert_eq!(
            result,
            Err(BatteryError::Parameter {
                name,
                value,
                zero_allowed
            })
        );
    }
    assert!(
        Cell::new(linear().expect("usable"), CAPACITY, 0.0).is_ok(),
        "the ideal tier"
    );
    assert!(RcPair::new(R1, f64::NAN).is_err());
    assert!(RcPair::new(0.0, C1).is_err());
    let cell = Cell::new(linear().expect("usable"), CAPACITY, R0).expect("usable");
    assert!(cell.with_cutoff(-3.0).is_err());
    assert_eq!(Pack::new(cell, 0), Err(BatteryError::Cells));
}

#[test]
fn a_cell_reports_its_parameters() {
    let pack = thevenin(3).expect("usable");
    let cell = pack.cell();
    assert!(close(cell.capacity_a_s(), CAPACITY, 1e-15));
    assert!(close(cell.resistance_ohm(), R0, 1e-15));
    let rc = cell.rc().expect("an RC pair");
    assert!(close(rc.resistance_ohm(), R1, 1e-15) && close(rc.capacitance_f(), C1, 1e-15));
    assert!(close(rc.time_constant_s(), 20.0, 1e-15));
    assert_eq!(cell.cutoff_v(), None);
}

#[test]
fn errors_explain_themselves() {
    let cases = [
        (
            BatteryError::Parameter {
                name: "the capacity",
                value: 0.0,
                zero_allowed: false,
            },
            "the capacity must be positive and finite; found 0".to_owned(),
        ),
        (
            BatteryError::Parameter {
                name: "the cell resistance",
                value: -1.0,
                zero_allowed: true,
            },
            "the cell resistance must be finite and not negative; found -1".to_owned(),
        ),
        (
            BatteryError::TableLength { points: 1 },
            format!("an open-circuit voltage table needs 2 to {MAX_OCV_POINTS} points; found 1"),
        ),
        (
            BatteryError::TableOrder { index: 2, soc: 0.4 },
            "the states of charge of an open-circuit voltage table rise strictly from 0 to 1; \
             point 2 has 0.4"
                .to_owned(),
        ),
        (
            BatteryError::Cells,
            "a pack needs at least one cell".to_owned(),
        ),
    ];
    for (error, message) in cases {
        assert_eq!(error.to_string(), message);
    }
}

#[test]
fn the_pack_scales_one_cell_by_its_count() {
    let pack = thevenin(3).expect("usable");
    let state = BatteryState {
        charge_drawn_a_s: 0.25 * CAPACITY,
        rc_voltage_v: 0.05,
    };
    assert!(close(pack.state_of_charge(&state), 0.75, 1e-15));
    // Eq. (BAT-4): n·(OCV − v₁ − i·R₀).
    let ocv = 3.5 + 0.7 * 0.75;
    assert!(close(
        pack.terminal_v(&state, 10.0),
        3.0 * (ocv - 0.05 - 10.0 * R0),
        1e-15
    ));
    assert!(close(pack.resistance_ohm(), 3.0 * R0, 1e-15));
    assert!(pack.within_table(&state));
    let overdrawn = BatteryState {
        charge_drawn_a_s: 1.1 * CAPACITY,
        rc_voltage_v: 0.0,
    };
    assert!(!pack.within_table(&overdrawn), "flagged, not clamped");
    assert!(pack.state_of_charge(&overdrawn) < 0.0);
}

#[test]
fn charge_is_counted_and_the_rc_pair_charges_toward_i_r1() {
    let pack = thevenin(3).expect("usable");
    let state = BatteryState {
        charge_drawn_a_s: 100.0,
        rc_voltage_v: 0.02,
    };
    let rate = pack.rate(&state, 10.0);
    // Eqs. (BAT-2) and (BAT-3).
    assert!(close(rate.charge_drawn_a_s, 10.0, 1e-15));
    assert!(close(
        rate.rc_voltage_v,
        10.0 / C1 - 0.02 / (R1 * C1),
        1e-15
    ));
    let settled = BatteryState {
        charge_drawn_a_s: 0.0,
        rc_voltage_v: 10.0 * R1,
    };
    assert!(pack.rate(&settled, 10.0).rc_voltage_v.abs() < 1e-18);
    let resistive = Pack::new(
        Cell::new(linear().expect("usable"), CAPACITY, R0).expect("usable"),
        3,
    )
    .expect("ok");
    assert!(resistive.rate(&state, 10.0).rc_voltage_v.abs() < f64::EPSILON);
}

#[test]
fn the_battery_state_is_a_first_order_state() {
    let a = BatteryState {
        charge_drawn_a_s: 1.0,
        rc_voltage_v: 2.0,
    };
    let b = a + a * 3.0;
    assert!(close(b.charge_drawn_a_s, 4.0, 1e-15) && close(b.rc_voltage_v, 8.0, 1e-15));
    assert_eq!(a.positions(), BatteryState::default());
    assert_eq!(a.velocities(), a);
    assert_eq!(a.project(), a);
    assert_ne!(state_hash(&a), state_hash(&b));
    let system = ConstantCurrent {
        pack: thevenin(3).expect("usable"),
        current_a: 10.0,
    };
    assert_eq!(system.rate(0.0, &a), system.pack.rate(&a, 10.0));
    assert!(close(system.rate(0.0, &a).charge_drawn_a_s, 10.0, 1e-15));
    let u = a * 0.5;
    assert_eq!(system.retract(&a, &u), a + u);
    assert_eq!(system.tangent_rate(0.0, &a, &u), system.rate(0.0, &(a + u)));
}

fn one_rotor(
    pack: &Pack,
    duty: f64,
    drive: Drive,
) -> Result<PowerSystem<ConstantLoad, 1>, MotorError> {
    Ok(PowerSystem::new(*pack, [rotor(duty, drive)?]))
}

fn spinning(speed_rad_s: f64) -> PowerState<1> {
    PowerState {
        battery: BatteryState::default(),
        speeds: [MotorSpeed { speed_rad_s }],
    }
}

#[test]
fn the_bus_voltage_closes_the_loop_with_the_motors() {
    let pack = thevenin(3).expect("usable");
    for (duty, speed, drive) in [
        (1.0, 0.0, ACTIVE),
        (0.8, 500.0, ACTIVE),
        (0.3, 1000.0, ACTIVE),
        (0.0, 1000.0, ACTIVE),
        (0.3, 1000.0, COAST),
    ] {
        let system = one_rotor(&pack, duty, drive).expect("usable");
        let y = spinning(speed);
        let bus = system.bus(&y);
        // Eq. (BAT-6): V = E − R·I.
        let terminal = pack.terminal_v(&y.battery, bus.current_a);
        assert!(close(bus.voltage_v, terminal, 1e-13), "{duty} {speed}");
        let MotorModel::Dc(dc) = motor().expect("usable") else {
            panic!("the electrical tier")
        };
        let current = duty * dc.current_a(speed, duty * bus.voltage_v, drive);
        assert!(close(bus.current_a, current, 1e-13), "{duty} {speed}");
    }
}

#[test]
fn braking_motors_raise_the_bus_above_the_source() {
    let pack = thevenin(3).expect("usable");
    let system = one_rotor(&pack, 0.3, ACTIVE).expect("usable");
    let bus = system.bus(&spinning(1000.0));
    assert!(bus.current_a < 0.0, "energy returns to the pack");
    assert!(bus.voltage_v > pack.source_v(&BatteryState::default()));
}

#[test]
fn the_ideal_tier_does_not_sag_and_the_lag_tier_draws_nothing() {
    let ideal = Pack::new(
        Cell::new(linear().expect("usable"), CAPACITY, 0.0).expect("usable"),
        3,
    )
    .expect("ok");
    let bus = one_rotor(&ideal, 1.0, ACTIVE)
        .expect("usable")
        .bus(&spinning(0.0));
    assert!(close(bus.voltage_v, 12.6, 1e-15));
    assert!(bus.current_a > 50.0, "a stalled motor draws V/R");
    let lag = BusRotor {
        motor: MotorModel::Lag(LagMotor::new(0.03, 2500.0).expect("usable")),
        load: ConstantLoad { torque_n_m: 0.0 },
        duty: 1.0,
        drive: ACTIVE,
    };
    let system = PowerSystem::new(thevenin(3).expect("usable"), [lag]);
    let lag_bus = system.bus(&spinning(100.0));
    assert!(lag_bus.current_a.abs() < f64::EPSILON);
    assert!(close(lag_bus.voltage_v, 12.6, 1e-15));
}

#[test]
fn a_nan_is_seen_not_hidden() {
    let system = one_rotor(&thevenin(3).expect("usable"), 1.0, ACTIVE).expect("usable");
    let bus = system.bus(&spinning(f64::NAN));
    assert!(bus.voltage_v.is_nan() || bus.current_a.is_nan());
}

#[test]
fn the_rate_drives_each_motor_from_the_sagging_bus() {
    let system = one_rotor(&thevenin(3).expect("usable"), 1.0, ACTIVE).expect("usable");
    let y = spinning(400.0);
    let bus = system.bus(&y);
    let rate = system.rate(0.0, &y);
    let MotorModel::Dc(dc) = motor().expect("usable") else {
        panic!("the electrical tier")
    };
    let expected = dc.acceleration(400.0, bus.voltage_v, 0.02, ACTIVE);
    assert!(close(rate.speeds[0].speed_rad_s, expected, 1e-15));
    assert!(close(rate.battery.charge_drawn_a_s, bus.current_a, 1e-15));
    assert!(bus.voltage_v < 12.6, "the bus sags under load");
    let u = y * 0.1;
    assert_eq!(system.retract(&y, &u), y + u);
    assert_eq!(system.tangent_rate(0.0, &y, &u), system.rate(0.0, &(y + u)));
}

#[test]
fn power_state_coordinates_project_each_rotor() {
    let y = PowerState {
        battery: BatteryState {
            charge_drawn_a_s: 5.0,
            rc_voltage_v: 0.1,
        },
        speeds: [
            MotorSpeed { speed_rad_s: -1.0 },
            MotorSpeed { speed_rad_s: 3.0 },
        ],
    };
    let sum = y + y * 3.0;
    assert!(close(sum.battery.charge_drawn_a_s, 20.0, 1e-15));
    assert!(close(sum.battery.rc_voltage_v, 0.4, 1e-15));
    assert!(close(sum.speeds[0].speed_rad_s, -4.0, 1e-15));
    assert!(close(sum.speeds[1].speed_rad_s, 12.0, 1e-15));
    let projected = y.project();
    assert!(projected.speeds[0].speed_rad_s.abs() < f64::EPSILON);
    assert_eq!(projected.battery, y.battery);
    assert_eq!(y.positions(), PowerState::default());
    assert_eq!(y.velocities(), y);
    assert_ne!(state_hash(&y), state_hash(&projected));
}

#[test]
fn the_cutoff_latches_and_disconnects_the_pack() {
    let cell = Cell::new(linear().expect("usable"), CAPACITY, R0)
        .expect("usable")
        .with_cutoff(3.3)
        .expect("usable");
    let pack = Pack::new(cell, 3).expect("usable");
    let mut system = one_rotor(&pack, 1.0, ACTIVE).expect("usable");
    let before = state_hash(&system);
    let mut y = spinning(800.0);
    assert_eq!(system.check_cutoff(1.0, &y), None, "full, above the cutoff");
    // Nearly empty, with the rotor stalled: the sag takes each cell below 3.3 V.
    y.battery.charge_drawn_a_s = 0.95 * CAPACITY;
    y.speeds[0].speed_rad_s = 0.0;
    let event = system.check_cutoff(2.0, &y).expect("below the cutoff");
    assert!(close(event.time_s, 2.0, 1e-15));
    assert!(event.cell_voltage_v < 3.3);
    assert!(!system.connected());
    assert_eq!(system.cutoff(), Some(event));
    assert_ne!(state_hash(&system), before);
    // Latched: no second event, and the bus is dead even once the voltage would recover.
    y.battery.charge_drawn_a_s = 0.0;
    y.speeds[0].speed_rad_s = 800.0;
    assert_eq!(system.check_cutoff(3.0, &y), None);
    let bus = system.bus(&y);
    assert!(bus.voltage_v.abs() < f64::EPSILON && bus.current_a.abs() < f64::EPSILON);
    // At zero supply an active ESC brakes and a coasting one does not.
    let braking = system.rate(0.0, &y).speeds[0].speed_rad_s;
    system.rotors[0].drive = COAST;
    let coasting = system.rate(0.0, &y).speeds[0].speed_rad_s;
    assert!(braking < coasting && coasting < 0.0);
}

#[test]
fn the_cutoff_time_and_voltage_are_in_the_state_hash() {
    let cell = Cell::new(linear().expect("usable"), CAPACITY, R0)
        .expect("usable")
        .with_cutoff(3.3)
        .expect("usable");
    let pack = Pack::new(cell, 3).expect("usable");
    let mut y = spinning(0.0);
    y.battery.charge_drawn_a_s = 0.95 * CAPACITY;
    let mut early = one_rotor(&pack, 1.0, ACTIVE).expect("usable");
    let mut late = early;
    assert!(early.check_cutoff(1.0, &y).is_some());
    assert!(late.check_cutoff(2.0, &y).is_some());
    assert_ne!(state_hash(&early), state_hash(&late));
}

/// A pack that has fallen off gives nothing, though it was never empty.
#[test]
fn a_lost_pack_gives_nothing() {
    let mut system = one_rotor(&thevenin(3).expect("usable"), 1.0, ACTIVE).expect("usable");
    let y = spinning(500.0);
    let before = state_hash(&system);
    assert!(system.connected() && system.bus(&y).voltage_v > 9.0);
    system.unplug();
    assert!(!system.connected());
    assert_eq!(system.cutoff(), None);
    assert_ne!(state_hash(&system), before);
    let bus = system.bus(&y);
    assert!(bus.voltage_v.abs() < f64::EPSILON && bus.current_a.abs() < f64::EPSILON);
}

#[test]
fn without_a_cutoff_voltage_there_is_no_cutoff() {
    let mut system = one_rotor(&thevenin(3).expect("usable"), 1.0, ACTIVE).expect("usable");
    let mut y = spinning(0.0);
    y.battery.charge_drawn_a_s = 2.0 * CAPACITY;
    assert_eq!(system.check_cutoff(1.0, &y), None);
    assert!(system.connected());
}

/// Eq. (FLT-3).
#[test]
fn failed_cells_take_their_voltage_and_resistance() -> Result<(), BatteryError> {
    let state = BatteryState {
        charge_drawn_a_s: 0.25 * CAPACITY,
        rc_voltage_v: 0.05,
    };
    let mut pack = thevenin(4)?;
    for (failed, working) in [(1, 3), (2, 1)] {
        pack.fail_cells(failed);
        let smaller = thevenin(working)?;
        assert!(close(
            pack.source_v(&state),
            smaller.source_v(&state),
            1e-15
        ));
        assert!(close(
            pack.resistance_ohm(),
            smaller.resistance_ohm(),
            1e-15
        ));
        assert_eq!(pack.cells(), 4);
    }
    // A pack that drives motors loses them too.
    let mut system = one_rotor(&thevenin(4)?, 1.0, ACTIVE).expect("usable");
    system.fail_cells(3);
    assert_eq!(system.pack(), &pack);
    // There is one left, and then none.
    for _ in 0..2 {
        pack.fail_cells(3);
        assert!(pack.source_v(&state).abs() <= 0.0);
        assert!(pack.resistance_ohm().abs() <= 0.0);
    }
    Ok(())
}
