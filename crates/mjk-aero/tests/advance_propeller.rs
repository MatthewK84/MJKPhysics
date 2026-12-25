//! Propellers given by polynomials in the advance ratio, and the motor that turns one at its
//! steady speed (#46): the loads against the polynomials themselves, thrust against airspeed at
//! fixed throttle against a separate solve of the published equations, and their limits.

use core::f64::consts::TAU;

use mjk_aero::propulsion::{BatteryState, Braking, DcMotor, Drive, MotorError, Pack, SteadyMotor};
use mjk_aero::rotor::{
    AdvancePolynomials, AdvancePropeller, MAX_CUBIC_ADVANCE_RATIO, PropellerLoads, RotorError,
};

type Failure = Box<dyn std::error::Error>;

/// The textbook's 20-inch propeller for the Aerosonde.
const P20: AdvancePolynomials = AdvancePolynomials {
    thrust: [0.093_57, -0.060_44, -0.1079, 0.0],
    torque: [0.005_230, 0.004_970, -0.016_64, 0.0],
};

/// The X8's 14 × 8 inch folding propeller, whose thrust is a cubic.
const CAM14X8: AdvancePolynomials = AdvancePolynomials {
    thrust: [0.14, -0.03, -0.237, 0.0847],
    torque: [0.0082, 0.0112, -0.0211, 0.0],
};

const INCH_M: f64 = 0.0254;

fn p20() -> Result<AdvancePropeller, RotorError> {
    AdvancePropeller::new(P20, 20.0 * INCH_M)
}

fn cam14x8() -> Result<AdvancePropeller, RotorError> {
    AdvancePropeller::new(CAM14X8, 14.0 * INCH_M)
}

// Throttle, airspeed (m/s), and the speed (rad/s), thrust (N) and torque (N·m) at which a separate
// program's bisection balances the published torques. Air of 1.2682 kg/m³ for the Aerosonde at
// 44.4 V, 1.2 kg/m³ for the X8 at 15.8 V.
const AEROSONDE: [[f64; 5]; 12] = [
    [
        0.5,
        0.0,
        330.137_262_632_969_1,
        21.817_680_754_436_054,
        0.619_494_356_477_673_3,
    ],
    [
        0.5,
        10.0,
        330.658_180_283_087_4,
        13.067_132_668_563_783,
        0.565_701_260_275_697_4,
    ],
    [
        0.5,
        20.0,
        336.277_101_712_594_34,
        -2.244_514_050_257_752_7,
        -0.014_542_432_638_457_716,
    ],
    [
        0.5,
        25.0,
        340.966_482_932_015_2,
        -12.430_725_345_972_109,
        -0.498_796_200_977_377,
    ],
    [
        0.5,
        30.0,
        346.891_528_281_139_24,
        -24.336_767_222_168_32,
        -1.110_652_094_887_117,
    ],
    [
        0.5,
        40.0,
        362.394_059_906_275_6,
        -53.394_330_465_289_63,
        -2.711_536_946_640_052_7,
    ],
    [
        1.0,
        0.0,
        649.975_835_290_282_7,
        84.569_529_099_169_91,
        2.401_279_338_375_960_3,
    ],
    [
        1.0,
        10.0,
        648.560_251_514_671_1,
        70.297_975_906_041_59,
        2.547_461_050_986_661,
    ],
    [
        1.0,
        20.0,
        652.102_124_284_737_2,
        50.140_651_472_657_716,
        2.181_705_921_337_931,
    ],
    [
        1.0,
        25.0,
        655.703_107_026_103_8,
        37.779_480_554_160_49,
        1.809_846_739_787_847_7,
    ],
    [
        1.0,
        30.0,
        660.508_045_226_430_8,
        23.860_573_744_579_55,
        1.313_659_861_120_873_9,
    ],
    [
        1.0,
        40.0,
        673.679_923_004_940_7,
        -8.746_701_286_471_35,
        -0.046_547_627_220_375_754,
    ],
];
const X8: [[f64; 5]; 12] = [
    [
        0.5,
        0.0,
        480.607_286_635_371_85,
        15.717_275_153_490_21,
        0.327_359_406_896_894_1,
    ],
    [
        0.5,
        8.0,
        476.971_880_073_199_66,
        12.439_468_094_516_801,
        0.380_070_663_573_942_04,
    ],
    [
        0.5,
        14.0,
        480.179_993_155_309_26,
        8.206_405_198_517_997,
        0.333_554_911_008_696,
    ],
    [
        0.5,
        18.0,
        485.035_817_799_597_4,
        4.837_538_972_220_714,
        0.263_148_310_033_955_5,
    ],
    [
        0.5,
        22.0,
        491.996_843_756_937_1,
        1.191_294_008_232_149_5,
        0.162_217_528_373_681_34,
    ],
    [
        0.5,
        26.0,
        501.004_252_814_609_8,
        -2.620_351_291_739_809_5,
        0.031_615_395_513_343_594,
    ],
    [
        1.0,
        0.0,
        923.082_835_015_980_1,
        57.979_959_096_101_02,
        1.207_606_588_053_592,
    ],
    [
        1.0,
        8.0,
        912.739_591_253_203_8,
        52.632_423_957_905_1,
        1.357_577_538_352_811_3,
    ],
    [
        1.0,
        14.0,
        910.631_450_865_41,
        46.777_364_564_532_01,
        1.388_144_333_893_240_9,
    ],
    [
        1.0,
        18.0,
        911.826_358_712_930_1,
        42.146_503_101_399_07,
        1.370_818_872_991_169_7,
    ],
    [
        1.0,
        22.0,
        915.044_634_306_497_5,
        37.024_720_182_382_31,
        1.324_155_769_987_731_5,
    ],
    [
        1.0,
        26.0,
        920.237_056_574_307_2,
        31.485_297_402_890_524,
        1.248_868_701_470_529_8,
    ],
];

fn close(found: f64, wanted: f64, scale: f64) -> bool {
    (found - wanted).abs() < 1e-11 * scale
}

/// The steady speed and loads of each row, at `supply_v` and `density_kg_m3`.
fn check_curve(
    motor: &SteadyMotor,
    supply_v: f64,
    density_kg_m3: f64,
    rows: &[[f64; 5]],
) -> Result<(), Failure> {
    let [kv, resistance, no_load] = [
        motor.kv_rad_s_v(),
        motor.resistance_ohm(),
        motor.no_load_current_a(),
    ];
    let dynamic = DcMotor::new(kv, resistance, no_load, 1e-4)?;
    let drive = Drive {
        braking: Braking::Active,
        current_limit_a: None,
    };
    for [throttle, airspeed, speed, thrust, torque] in rows {
        let volts = throttle * supply_v;
        let found = motor.speed_rad_s(volts, *airspeed, density_kg_m3);
        assert!(close(found, *speed, *speed), "{airspeed} m/s: {found}");
        let loads = motor.propeller().loads(found, *airspeed, density_kg_m3);
        assert!(close(loads.thrust_n, *thrust, 100.0), "{loads:?}");
        assert!(close(loads.torque_n_m, *torque, 3.0), "{loads:?}");
        // The motor with an inertia neither speeds up nor slows down there.
        let rate = dynamic.acceleration(found, volts, loads.torque_n_m, drive);
        assert!(rate.abs() < 1e-6, "{rate}");
    }
    Ok(())
}

#[test]
fn thrust_against_airspeed_is_the_textbooks() -> Result<(), Failure> {
    let motor = SteadyMotor::new(145.0 * TAU / 60.0, 0.042, 1.5, p20()?)?;
    check_curve(&motor, 44.4, 1.2682, &AEROSONDE)
}

#[test]
fn thrust_against_airspeed_is_the_x8s() -> Result<(), Failure> {
    let motor = SteadyMotor::new(1.0 / 0.0157, 0.017, 0.0, cam14x8()?)?;
    check_curve(&motor, 15.8, 1.2, &X8)
}

#[test]
fn the_loads_are_the_polynomials() -> Result<(), RotorError> {
    let (propeller, density) = (cam14x8()?, 1.1);
    let diameter = propeller.diameter_m();
    for ratio in [0.0, 0.3, 0.8, 1.5] {
        let speed = 500.0;
        let turns = speed / TAU;
        let airspeed = ratio * turns * diameter;
        let loads = propeller.loads(speed, airspeed, density);
        let cubic = |[c0, c1, c2, c3]: [f64; 4]| c0 + ratio * (c1 + ratio * (c2 + ratio * c3));
        let force = density * turns * turns * libm::pow(diameter, 4.0);
        assert!((loads.advance_ratio - ratio).abs() < 1e-14);
        assert!((loads.thrust_coefficient - cubic(CAM14X8.thrust)).abs() < 1e-14);
        assert!((loads.thrust_n - force * cubic(CAM14X8.thrust)).abs() < 1e-11);
        let torque = force * diameter * cubic(CAM14X8.torque);
        assert!((loads.torque_n_m - torque).abs() < 1e-12);
    }
    Ok(())
}

#[test]
fn a_stopped_propellers_loads_grow_as_the_airspeed_squared() -> Result<(), RotorError> {
    let propeller = cam14x8()?;
    let stopped = |airspeed| propeller.loads(0.0, airspeed, 1.2);
    let slow = stopped(10.0);
    let area = 1.2 * libm::pow(14.0 * INCH_M, 2.0) * 100.0;
    let drag = (-0.237 + 0.0847 * MAX_CUBIC_ADVANCE_RATIO) * area;
    assert!((slow.thrust_n - drag).abs() < 1e-13, "{slow:?}");
    assert!((stopped(20.0).thrust_n - 4.0 * drag).abs() < 1e-12);
    assert!((slow.advance_ratio - MAX_CUBIC_ADVANCE_RATIO).abs() < 1e-15);
    let still = stopped(0.0);
    assert!(still.thrust_n.abs() <= 0.0 && still.torque_n_m.abs() <= 0.0);
    assert!(still.thrust_coefficient.is_finite());
    // Continuous where the cubic is first held.
    let step = 300.0 / TAU * propeller.diameter_m();
    let at = |ratio: f64| propeller.loads(300.0, ratio * step, 1.2).thrust_n;
    let gap = at(MAX_CUBIC_ADVANCE_RATIO + 1e-9) - at(MAX_CUBIC_ADVANCE_RATIO - 1e-9);
    assert!(gap.abs() < 1e-7, "{gap}");
    Ok(())
}

#[test]
fn without_power_friction_holds_it_until_the_air_turns_it() -> Result<(), Failure> {
    let motor = SteadyMotor::new(145.0 * TAU / 60.0, 0.042, 1.5, p20()?)?;
    assert!(motor.speed_rad_s(0.0, 5.0, 1.2682).abs() <= 0.0);
    let windmilling = motor.speed_rad_s(0.0, 30.0, 1.2682);
    assert!(windmilling > 0.0);
    assert!(
        motor.current_a(windmilling, 0.0) < 0.0,
        "it gives power back"
    );
    // 1 V drives (1 − Ω/K_v)/R through the winding.
    let kv = motor.kv_rad_s_v();
    assert!((motor.current_a(0.5 * kv, 1.0) - 0.5 / 0.042).abs() < 1e-12);
    Ok(())
}

#[test]
fn impossible_propellers_and_motors_are_refused() -> Result<(), RotorError> {
    let refused = |polynomials, diameter_m| AdvancePropeller::new(polynomials, diameter_m).err();
    let parameter = |name| Some(RotorError::Parameter { name, value: 0.0 });
    assert_eq!(refused(P20, 0.0), parameter("the diameter"));
    let mut flawed = P20;
    flawed.thrust = [0.0; 4];
    assert_eq!(
        refused(flawed, 0.5),
        parameter("the static thrust coefficient")
    );
    flawed = P20;
    flawed.torque = [0.0; 4];
    assert_eq!(
        refused(flawed, 0.5),
        parameter("the static torque coefficient")
    );
    for index in 0..4 {
        flawed = P20;
        for (slot, value) in flawed.torque.iter_mut().enumerate() {
            *value = if slot == index { f64::NAN } else { *value };
        }
        assert!(refused(flawed, 0.5).is_some());
    }
    let good = p20()?;
    let name = |result: Result<SteadyMotor, MotorError>| result.err().map(|error| error.name);
    assert_eq!(
        name(SteadyMotor::new(0.0, 1.0, 0.0, good)),
        Some("the speed constant")
    );
    assert_eq!(
        name(SteadyMotor::new(1.0, 0.0, 0.0, good)),
        Some("the resistance")
    );
    assert_eq!(
        name(SteadyMotor::new(1.0, 1.0, -1.0, good)),
        Some("the no-load current")
    );
    assert_eq!(name(SteadyMotor::new(1.0, 1.0, 0.0, good)), None);
    flawed = P20;
    flawed.torque = [0.005, 0.0, 0.0, -0.1];
    let cubic = AdvancePropeller::new(flawed, 0.5)?;
    let why = name(SteadyMotor::new(1.0, 1.0, 0.0, cubic));
    assert!(why.is_some_and(|text| text.starts_with("the torque's cubic coefficient")));
    assert_eq!(cubic.polynomials(), &flawed);
    Ok(())
}

#[test]
fn a_fixed_supply_keeps_its_voltage() -> Result<(), Failure> {
    let pack = Pack::fixed(15.8)?;
    let mut state = BatteryState::default();
    for charge in [0.0, 1e3, 1e9] {
        state.charge_drawn_a_s = charge;
        assert!((pack.terminal_v(&state, 60.0) - 15.8).abs() < 1e-15);
        assert!(pack.within_table(&state));
    }
    assert!(Pack::fixed(0.0).is_err());
    assert_eq!(PropellerLoads::default().thrust_n.to_bits(), 0);
    Ok(())
}
