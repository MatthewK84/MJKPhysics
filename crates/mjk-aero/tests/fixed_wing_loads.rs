//! The loads on a fixed-wing aircraft (#44): the textbook's equations, the X8's of 2025 and those
//! of 2018 in wind axes, each against reference values from a separate program that writes the
//! published equations out with rotation matrices, in Python; the lift through the
//! stall; and the behavior at rest and at low speed.

use core::f64::consts::{FRAC_PI_2, PI};

use mjk_aero::fixed_wing::{
    AeroLoads, AirData, Coefficients, Deflections, DragTerms, FixedWingAero, FixedWingError,
    FlightPoint, ForceAxes, Lateral, Longitudinal, MIN_RATE_AIRSPEED_M_S, Reference, Stall,
};
use mjk_math::{Body, Vec3};

const fn longitudinal(zero: f64, alpha: f64, pitch_rate: f64, elevator: f64) -> Longitudinal {
    Longitudinal {
        zero,
        alpha,
        pitch_rate,
        elevator,
    }
}

const fn lateral(terms: [f64; 6]) -> Lateral {
    let [zero, beta, roll_rate, yaw_rate, aileron, rudder] = terms;
    Lateral {
        zero,
        beta,
        roll_rate,
        yaw_rate,
        aileron,
        rudder,
    }
}

/// The textbook's Aerosonde.
fn textbook() -> Result<FixedWingAero, FixedWingError> {
    let reference = Reference {
        area_m2: 0.55,
        chord_m: 0.18994,
        span_m: 2.8956,
    };
    let coefficients = Coefficients {
        force_axes: ForceAxes::Stability,
        lift: longitudinal(0.23, 5.61, 7.95, 0.13),
        drag: DragTerms {
            zero: 0.043,
            elevator: 0.0135,
            oswald_efficiency: Some(0.9),
            ..DragTerms::default()
        },
        side_force: lateral([0.0, -0.98, 0.0, 0.0, 0.075, 0.19]),
        roll: lateral([0.0, -0.13, -0.51, 0.25, 0.17, 0.0024]),
        pitch: longitudinal(0.0135, -2.74, -38.21, -0.99),
        yaw: lateral([0.0, 0.073, 0.069, -0.095, -0.011, -0.069]),
        stall: Some(Stall {
            angle_rad: 0.47,
            sharpness_per_rad: 50.0,
        }),
    };
    FixedWingAero::new(reference, coefficients)
}

/// The Skywalker X8 of Løw-Hansen and others (2025), whose drag follows the lift and the thrust.
fn x8() -> Result<FixedWingAero, FixedWingError> {
    let reference = Reference {
        area_m2: 0.75,
        chord_m: 0.36,
        span_m: 2.1,
    };
    let coefficients = Coefficients {
        force_axes: ForceAxes::Stability,
        lift: longitudinal(-0.077, 2.573, 17.119, 1.369),
        drag: DragTerms {
            zero: 0.058,
            pitch_rate: 0.48,
            thrust: -0.217,
            lift: -0.034,
            lift_squared: 0.225,
            ..DragTerms::default()
        },
        side_force: lateral([0.011, -0.285, -0.27, 0.108, 0.097, 0.0]),
        roll: lateral([0.007, -0.108, -0.313, 0.037, 0.102, 0.0]),
        pitch: longitudinal(0.027, -0.274, -1.608, -0.276),
        yaw: lateral([-6.3e-4, 0.022, -0.009, -0.05, -0.007, 0.0]),
        stall: None,
    };
    FixedWingAero::new(reference, coefficients)
}

/// The Skywalker X8 of Gryte and others (2018), in wind axes and with quadratic drag.
fn x8_2018() -> Result<FixedWingAero, FixedWingError> {
    let reference = Reference {
        area_m2: 0.75,
        chord_m: 0.357,
        span_m: 2.1,
    };
    let coefficients = Coefficients {
        force_axes: ForceAxes::Wind,
        lift: longitudinal(0.0867, 4.02, 3.87, 0.278),
        drag: DragTerms {
            zero: 0.0197,
            alpha: 0.0791,
            alpha_squared: 1.06,
            beta: -0.005_84,
            beta_squared: 0.148,
            elevator_squared: 0.0633,
            ..DragTerms::default()
        },
        side_force: lateral([0.003_16, -0.224, -0.137, 0.0839, 0.0433, 0.0]),
        roll: lateral([0.004_13, -0.0849, -0.404, 0.0555, 0.12, 0.0]),
        pitch: longitudinal(0.0302, -0.126, -1.3, -0.206),
        yaw: lateral([-0.000_471, 0.0283, 0.004_37, -0.012, -0.003_39, 0.0]),
        stall: None,
    };
    FixedWingAero::new(reference, coefficients)
}

/// Air velocity, rates, deflections, thrust coefficient and density.
type Row = ([f64; 3], [f64; 3], [f64; 3], f64, f64);

/// Cruise; a climbing turn; slow, near the stall; a dive with the wing pushed down; and tail first.
fn points() -> [FlightPoint; 5] {
    let rows: [Row; 5] = [
        (
            [35.0, 0.0, 1.5],
            [0.0, 0.0, 0.0],
            [-0.1, 0.0, 0.0],
            0.05,
            1.2682,
        ),
        (
            [24.0, 3.0, 4.0],
            [0.6, -0.4, 0.3],
            [0.12, -0.2, 0.15],
            0.08,
            1.225,
        ),
        (
            [12.0, -2.5, 6.2],
            [-1.5, 0.9, -0.7],
            [-0.3, 0.25, -0.1],
            0.13,
            1.1,
        ),
        (
            [15.0, 1.0, -9.0],
            [0.2, 1.1, 0.4],
            [0.05, 0.1, 0.2],
            0.0,
            1.0,
        ),
        (
            [-6.0, 2.0, 3.0],
            [1.0, -2.0, 0.5],
            [0.2, 0.1, -0.3],
            0.14,
            1.225,
        ),
    ];
    rows.map(
        |(velocity, rates, [elevator_rad, aileron_rad, rudder_rad], thrust, density)| FlightPoint {
            air_velocity_b: Vec3::from_array(velocity),
            rates_b: Vec3::from_array(rates),
            deflections: Deflections {
                elevator_rad,
                aileron_rad,
                rudder_rad,
            },
            thrust_coefficient: thrust,
            density_kg_m3: density,
        },
    )
}

// The reference program's force, N, and moment, N·m, at each point.
const TEXTBOOK_LOADS: [[f64; 6]; 5] = [
    [
        -11.624_043_611_962_408,
        0.0,
        -196.398_708_101_464_7,
        0.0,
        -0.394_835_468_488_871_5,
        0.0,
    ],
    [
        23.494_508_352_854_375,
        -21.608_037_277_557_976,
        -234.131_288_901_103_4,
        -37.068_834_802_295_49,
        -19.173_911_808_290_846,
        0.918_932_366_371_947_2,
    ],
    [
        25.676_449_203_283_884,
        10.223_211_069_558_847,
        -78.891_865_682_142_85,
        21.194_705_294_823_7,
        -13.377_798_539_075_636,
        -2.166_787_421_057_463_4,
    ],
    [
        3.960_378_054_057_314,
        -0.883_251_263_097_322_6,
        43.651_621_933_563_7,
        2.418_016_268_791_17,
        19.514_337_413_054_673,
        -3.112_247_619_590_413,
    ],
    [
        76.327_736_532_921_38,
        -5.504_327_526_809_314,
        -48.267_902_963_959_69,
        -4.828_327_259_947_624,
        -20.333_364_615_319_333,
        2.160_375_601_079_654,
    ],
];

const X8_LOADS: [[f64; 6]; 5] = [
    [
        -33.551_906_122_014_81,
        6.420_143_606_25,
        59.139_733_307_910_15,
        8.579_646_455_625_001,
        9.006_385_697_868_698,
        -0.772_168_181_006_250_1,
    ],
    [
        1.485_095_998_056_781_3,
        -13.504_566_062_972_124,
        -129.043_293_633_629_3,
        -19.838_570_017_589_472,
        -4.636_375_736_729_636_5,
        1.504_649_995_372_219_4,
    ],
    [
        19.605_706_832_160_71,
        8.763_322_815_415_325,
        -72.331_566_920_659_67,
        14.085_410_964_048_767,
        -1.116_117_503_902_66,
        -0.441_174_561_949_640_6,
    ],
    [
        28.817_445_872_754_696,
        0.434_958_296_470_188_4,
        144.570_153_737_897_7,
        1.974_781_040_481_894_8,
        5.930_937_339_491_417,
        -0.333_659_406_706_096_34,
    ],
    [
        232.800_107_600_512_06,
        -2.122_166_653_285_929,
        39.800_467_136_840_005,
        -2.754_318_837_295_828_3,
        -5.504_296_876_640_782,
        -0.002_621_698_276_544_187_7,
    ],
];

const X8_2018_LOADS: [[f64; 6]; 5] = [
    [
        -9.191_069_367_919_08,
        1.844_332_163_25,
        -135.387_617_843_406_67,
        5.061_991_408_818_75,
        9.460_361_164_115_68,
        -0.577_287_640_085_625,
    ],
    [
        18.927_142_233_921_515,
        -11.871_724_312_343_655,
        -213.114_703_877_148_66,
        -23.164_706_290_322_95,
        -1.137_655_911_612_860_8,
        2.108_624_893_707_259,
    ],
    [
        49.968_443_415_069_05,
        9.461_028_927_984_518,
        -146.394_117_459_181_96,
        15.204_462_138_709_816,
        0.464_262_114_436_562_4,
        -1.039_047_156_547_840_3,
    ],
    [
        91.909_566_339_282_69,
        -2.451_557_960_354_699_5,
        217.198_363_529_030_76,
        1.878_534_286_508_435_3,
        3.017_727_007_087_132,
        0.137_991_354_240_416_59,
    ],
    [
        258.790_342_533_432_75,
        -52.008_609_610_559_72,
        140.142_098_487_099_13,
        -3.068_153_433_923_700_7,
        -2.267_081_763_878_250_6,
        0.337_764_282_870_4,
    ],
];

/// Every load is the reference's to a relative 10⁻¹² of the whole force or moment.
fn check(aero: &FixedWingAero, expected: &[[f64; 6]; 5]) {
    for (point, wanted) in points().iter().zip(expected) {
        let [fx, fy, fz, mx, my, mz] = *wanted;
        let loads = aero.loads(point);
        let (force, moment) = (Vec3::new(fx, fy, fz), Vec3::new(mx, my, mz));
        let force_error = (loads.force_b - force).norm() / force.norm();
        let moment_error = (loads.moment_b - moment).norm() / moment.norm();
        assert!(force_error < 1e-12, "{point:?}: {:?}", loads.force_b);
        assert!(moment_error < 1e-12, "{point:?}: {:?}", loads.moment_b);
    }
}

#[test]
fn the_textbooks_loads_match_the_reference() -> Result<(), FixedWingError> {
    check(&textbook()?, &TEXTBOOK_LOADS);
    Ok(())
}

#[test]
fn the_x8s_loads_match_the_reference() -> Result<(), FixedWingError> {
    check(&x8()?, &X8_LOADS);
    Ok(())
}

#[test]
fn loads_in_wind_axes_match_the_reference() -> Result<(), FixedWingError> {
    check(&x8_2018()?, &X8_2018_LOADS);
    Ok(())
}

// ---------------------------------------------------------------- air data

#[test]
fn air_data_follow_the_conventions() {
    let data = |x, y, z| AirData::from_velocity(Vec3::<Body>::new(x, y, z));
    let climb = data(3.0, 0.0, 4.0);
    assert!((climb.airspeed_m_s - 5.0).abs() < 1e-15);
    assert!((climb.alpha_rad - libm::atan(4.0 / 3.0)).abs() < 1e-15);
    let slip = data(0.0, 5.0, 0.0);
    assert!((slip.beta_rad - FRAC_PI_2).abs() < 1e-15);
    let both = data(2.0, -6.0, 3.0);
    assert!((both.airspeed_m_s - 7.0).abs() < 1e-14);
    assert!((both.beta_rad + libm::asin(6.0 / 7.0)).abs() < 1e-14);
    assert!((data(-1.0, 0.0, 0.0).alpha_rad - PI).abs() < 1e-15);
    assert_eq!(data(0.0, 0.0, 0.0), AirData::default());
}

// ---------------------------------------------------------------- stall

/// The published form of the blend, which overflows far from the stall.
fn published_blend(alpha: f64, stall: Stall) -> f64 {
    let (m, a0) = (stall.sharpness_per_rad, stall.angle_rad);
    let (below, above) = (libm::exp(-m * (alpha - a0)), libm::exp(m * (alpha + a0)));
    (1.0 + below + above) / ((1.0 + below) * (1.0 + above))
}

#[test]
fn the_blend_is_the_published_sigmoid() {
    let stall = Stall {
        angle_rad: 0.47,
        sharpness_per_rad: 50.0,
    };
    for step in -60..=60 {
        let alpha = f64::from(step) * 0.05;
        let error = (stall.blend(alpha) - published_blend(alpha, stall)).abs();
        assert!(error < 1e-14, "{alpha}: {error}");
    }
    let sharp = Stall {
        angle_rad: 0.3,
        sharpness_per_rad: 1e4,
    };
    assert!(sharp.blend(0.0).abs() < 1e-15);
    assert!((sharp.blend(PI) - 1.0).abs() < 1e-15);
    assert!((sharp.blend(-PI) - 1.0).abs() < 1e-15);
    assert!(
        (sharp.blend(0.3) - 0.5).abs() < 1e-12,
        "halfway at the angle"
    );
}

#[test]
fn lift_is_linear_then_a_flat_plates() -> Result<(), FixedWingError> {
    let aero = textbook()?;
    let linear = 0.23 + 5.61 * 0.1;
    assert!((aero.steady_lift(0.1) - linear).abs() < 1e-7);
    for alpha in [0.8, 1.2, 2.0, 3.0] {
        let plate = 2.0 * libm::pow(libm::sin(alpha), 2.0) * libm::cos(alpha);
        assert!((aero.steady_lift(alpha) - plate).abs() < 1e-5, "{alpha}");
        assert!((aero.steady_lift(-alpha) + plate).abs() < 1e-5, "-{alpha}");
    }
    let attached = x8()?;
    assert!((attached.steady_lift(1.5) - (-0.077 + 2.573 * 1.5)).abs() < 1e-15);
    Ok(())
}

#[test]
fn lift_is_continuous_across_the_stall() -> Result<(), FixedWingError> {
    let aero = textbook()?;
    // The steepest slope: the linear lift falling to the plate's over the blend's width.
    let steepest = 0.25 * 50.0 * (0.23 + 5.61 * 0.6) + 5.61;
    for spacing in [1e-3, 1e-5, 1e-7] {
        let jump = (-300..300)
            .flat_map(|coarse| [0.0, 0.25, 0.5, 0.75].map(|part| f64::from(coarse) + part))
            .map(|step| 0.01 * step)
            .map(|alpha| (aero.steady_lift(alpha + spacing) - aero.steady_lift(alpha)).abs())
            .fold(0.0, f64::max);
        assert!(jump < steepest * spacing + 1e-13, "{spacing}: {jump}");
    }
    let peak = (0..90)
        .map(|degrees| aero.steady_lift(f64::from(degrees).to_radians()))
        .fold(0.0, f64::max);
    assert!((2.4..2.8).contains(&peak), "the most lift: {peak}");
    Ok(())
}

// ---------------------------------------------------------------- rest and low speed

fn slowly(aero: &FixedWingAero, speed: f64) -> AeroLoads {
    let [_, point, ..] = points();
    let direction = point.air_velocity_b * (speed / point.air_velocity_b.norm());
    aero.loads(&FlightPoint {
        air_velocity_b: direction,
        rates_b: Vec3::new(3.0, -5.0, 2.0),
        ..point
    })
}

#[test]
fn at_rest_there_is_no_load_even_while_turning() -> Result<(), FixedWingError> {
    for aero in [textbook()?, x8()?, x8_2018()?] {
        let loads = slowly(&aero, 0.0);
        assert!(loads.force_b.norm() <= 0.0 && loads.moment_b.norm() <= 0.0);
        assert!(loads.totals.lift.is_finite() && loads.totals.drag.is_finite());
        assert_eq!(loads.air, AirData::default());
    }
    Ok(())
}

#[test]
fn below_the_least_airspeed_loads_fall_with_the_speed_squared() -> Result<(), FixedWingError> {
    let least = MIN_RATE_AIRSPEED_M_S;
    for aero in [textbook()?, x8()?, x8_2018()?] {
        let at = slowly(&aero, least);
        let half = slowly(&aero, 0.5 * least);
        assert!((half.force_b * 4.0 - at.force_b).norm() < 1e-13 * at.force_b.norm());
        assert!((half.moment_b * 4.0 - at.moment_b).norm() < 1e-13 * at.moment_b.norm());
        let above = slowly(&aero, least * (1.0 + 1e-9));
        let gap = (above.force_b - at.force_b).norm() / at.force_b.norm();
        assert!(gap < 1e-8, "continuous at the least airspeed: {gap}");
    }
    Ok(())
}

// ---------------------------------------------------------------- the data

/// The message data are refused with.
fn refusal(reference: Reference, coefficients: &Coefficients) -> Option<String> {
    let refused = FixedWingAero::new(reference, *coefficients).err();
    refused.map(|error| error.to_string())
}

fn out_of_range(name: &str) -> String {
    format!("{name} must be finite and in range; found 0")
}

#[test]
fn impossible_references_are_refused() -> Result<(), FixedWingError> {
    let coefficients = *textbook()?.coefficients();
    let unit = Reference {
        area_m2: 1.0,
        chord_m: 1.0,
        span_m: 1.0,
    };
    let no_area = Reference {
        area_m2: 0.0,
        ..unit
    };
    let no_chord = Reference {
        chord_m: 0.0,
        ..unit
    };
    let no_span = Reference {
        span_m: 0.0,
        ..unit
    };
    for (name, reference) in [
        ("the wing area", no_area),
        ("the chord", no_chord),
        ("the span", no_span),
    ] {
        let expected = Some(out_of_range(name));
        assert_eq!(refusal(reference, &coefficients), expected);
    }
    let endless = Reference {
        span_m: f64::INFINITY,
        ..unit
    };
    assert!(refusal(endless, &coefficients).is_some());
    assert!(refusal(unit, &coefficients).is_none());
    Ok(())
}

#[test]
fn impossible_efficiencies_and_stalls_are_refused() -> Result<(), FixedWingError> {
    let good = textbook()?;
    let (reference, coefficients) = (*good.reference(), *good.coefficients());
    let mut drag = coefficients.drag;
    drag.oswald_efficiency = Some(0.0);
    let inefficient = Coefficients {
        drag,
        ..coefficients
    };
    let expected = Some(out_of_range("Oswald's efficiency"));
    assert_eq!(refusal(reference, &inefficient), expected);
    for (name, angle_rad, sharpness_per_rad) in [
        ("the stall angle", 0.0, 50.0),
        ("the stall's sharpness", 0.5, 0.0),
    ] {
        let stall = Some(Stall {
            angle_rad,
            sharpness_per_rad,
        });
        let flawed = Coefficients {
            stall,
            ..coefficients
        };
        assert_eq!(refusal(reference, &flawed), Some(out_of_range(name)));
    }
    Ok(())
}
