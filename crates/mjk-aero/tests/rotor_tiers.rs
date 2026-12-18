//! Rotor fidelity tiers (#23): every tier gives the calibration point's thrust and torque, tier 0
//! scales with the speed squared, tier 1 follows the advance ratio and flags the table's ends,
//! tier 2 ignores the edgewise wind and tier 3 does not, and the errors.

use core::f64::consts::PI;

use mjk_aero::rotor::{
    AdvancePoint, AdvanceTable, Blade, CALIBRATION_DOUBLINGS, Calibration, FlapHinge, Losses,
    MAX_TABLE_POINTS, Polar, PolarRow, Propeller, QuadraticCoefficients, RelativeWind, RotorError,
    RotorLoads, RotorModel, RotorTier, Spin, Station, advance_table, calibrate,
};
use mjk_env::{Air, Atmosphere};

const DEGREE: f64 = PI / 180.0;
const FIRST_ALPHA_RAD: f64 = -20.0 * DEGREE;
const ALPHA_STEP_RAD: f64 = 0.5 * DEGREE;
const POINTS: u32 = 91;
const RADIUS_M: f64 = 0.127;
const HOVER_THRUST_N: f64 = 3.0;
const TEN_INCH: [(f64, f64, f64); 6] = [
    (0.15, 0.109, 21.11),
    (0.30, 0.176, 24.11),
    (0.50, 0.223, 17.06),
    (0.75, 0.197, 10.27),
    (0.90, 0.130, 7.27),
    (1.00, 0.042, 5.04),
];

fn sea_level() -> Air {
    Atmosphere::standard().at(0.0).unwrap_or(Air {
        temperature_k: f64::NAN,
        pressure_pa: f64::NAN,
        density_kg_m3: f64::NAN,
        speed_of_sound_m_s: f64::NAN,
        dynamic_viscosity_pa_s: f64::NAN,
    })
}

/// A cambered thin airfoil: lift `5.7·(α + 3°)`, constant drag, from −20° to 25°.
fn polar() -> Result<Polar, RotorError> {
    let lift: Vec<f64> = (0..POINTS)
        .map(|k| 5.7 * (FIRST_ALPHA_RAD + ALPHA_STEP_RAD * f64::from(k) + 3.0 * DEGREE))
        .collect();
    let drag = vec![0.02; lift.len()];
    let row = PolarRow {
        reynolds: 1e5,
        first_alpha_rad: FIRST_ALPHA_RAD,
        alpha_step_rad: ALPHA_STEP_RAD,
        lift: &lift,
        drag: &drag,
    };
    Polar::new(&[row], 5.0)
}

fn ten_inch(hinge: Option<FlapHinge>) -> Result<Propeller, RotorError> {
    let stations: Vec<Station> = TEN_INCH
        .iter()
        .map(|&(radius_ratio, chord_ratio, twist_deg)| Station {
            radius_ratio,
            chord_ratio,
            twist_rad: twist_deg * DEGREE,
        })
        .collect();
    let losses = Losses {
        tip: true,
        root: true,
    };
    let blade = Blade::new(RADIUS_M, 2, &stations, 24, losses)?;
    let propeller = Propeller::new(blade, polar()?);
    Ok(hinge.map_or(propeller, |hinge| propeller.with_flap_hinge(hinge)))
}

/// The four tiers of one propeller.
struct Tiers {
    calibration: Calibration,
    table: AdvanceTable,
    propeller: Propeller,
}

impl Tiers {
    fn all(&self) -> Result<Vec<RotorModel>, RotorError> {
        Ok(vec![
            RotorModel::Coefficients(self.calibration.coefficients()?),
            RotorModel::Table(self.table),
            RotorModel::Bemt(self.propeller),
            RotorModel::BemtOblique(self.propeller),
        ])
    }
}

/// The 10-inch propeller's tiers, tiers 0 and 1 generated at the hover calibration.
fn tiers() -> Result<Tiers, RotorError> {
    let propeller = ten_inch(Some(FlapHinge::new(5.0, 1.2)?))?;
    let air = sea_level();
    let calibration = calibrate(&propeller, HOVER_THRUST_N, &air)?;
    let table = advance_table(&propeller, calibration.speed_rad_s, &air, 0.8, 17)?;
    Ok(Tiers {
        calibration,
        table,
        propeller,
    })
}

/// The same bits.
fn same(value: f64, reference: f64) -> bool {
    value.to_bits() == reference.to_bits()
}

fn wind(axial_m_s: f64, edgewise_m_s: f64) -> RelativeWind {
    RelativeWind {
        axial_m_s,
        edgewise_m_s,
    }
}

fn loads(
    model: &RotorModel,
    speed: f64,
    axial: f64,
    edgewise: f64,
) -> Result<RotorLoads, RotorError> {
    model.loads(
        speed,
        wind(axial, edgewise),
        Spin::CounterClockwise,
        &sea_level(),
    )
}

fn relative(value: f64, reference: f64) -> f64 {
    (value / reference - 1.0).abs()
}

#[test]
fn every_tier_gives_the_calibration_thrust_and_torque() {
    let tiers = tiers().unwrap();
    let speed = tiers.calibration.speed_rad_s;
    let hover = tiers.calibration.performance;
    let models = tiers.all().unwrap();
    assert!(
        relative(hover.thrust_n, HOVER_THRUST_N) < 1e-12,
        "{hover:?}"
    );
    assert!(speed > 100.0 && speed < 2000.0, "{speed}");
    for (model, tier) in models.iter().zip(RotorTier::ALL) {
        assert_eq!(model.tier(), tier);
        let at_hover = loads(model, speed, 0.0, 0.0).unwrap();
        assert!(
            relative(at_hover.thrust_n, hover.thrust_n) < 1e-12,
            "{tier:?}"
        );
        assert!(
            relative(at_hover.torque_n_m, hover.torque_n_m) < 1e-12,
            "{tier:?}"
        );
        assert!(
            relative(at_hover.power_w, hover.power_w) < 1e-12,
            "{tier:?}"
        );
        assert!(
            at_hover.validity.is_valid(),
            "{tier:?}: {:?}",
            at_hover.validity
        );
    }
}

#[test]
fn the_calibration_speed_is_the_least_that_reaches_the_thrust() {
    let propeller = ten_inch(None).unwrap();
    let air = sea_level();
    let calibration = calibrate(&propeller, HOVER_THRUST_N, &air).unwrap();
    let below = propeller
        .solve(calibration.speed_rad_s * (1.0 - 1e-9), 0.0, &air)
        .unwrap();
    assert!(below.thrust_n < HOVER_THRUST_N);
    assert!(calibration.performance.thrust_n >= HOVER_THRUST_N);
    let coefficients = calibration.coefficients().unwrap();
    let speed_sq = calibration.speed_rad_s * calibration.speed_rad_s;
    assert!(same(
        coefficients.thrust_n_s2(),
        calibration.performance.thrust_n / speed_sq
    ));
    assert!(same(
        coefficients.torque_n_m_s2(),
        calibration.performance.torque_n_m / speed_sq
    ));
}

#[test]
fn a_small_thrust_is_found_below_one_radian_per_second() {
    let propeller = ten_inch(None).unwrap();
    let air = sea_level();
    let at_one = propeller.solve(1.0, 0.0, &air).unwrap().thrust_n;
    let calibration = calibrate(&propeller, 0.25 * at_one, &air).unwrap();
    assert!(
        relative(calibration.speed_rad_s, 0.5) < 1e-6,
        "{calibration:?}"
    );
}

/// A thrust reached exactly at a bisection midpoint keeps that midpoint as the upper end: the
/// calibration is the least speed whose thrust is not below the target.
#[test]
fn an_exact_midpoint_is_the_calibration_speed() {
    let propeller = ten_inch(None).unwrap();
    let air = sea_level();
    let at_half = propeller.solve(0.5, 0.0, &air).unwrap().thrust_n;
    let calibration = calibrate(&propeller, at_half, &air).unwrap();
    assert!(same(calibration.speed_rad_s, 0.5), "{calibration:?}");
}

#[test]
fn an_unreachable_or_bad_thrust_is_an_error() {
    let propeller = ten_inch(None).unwrap();
    let air = sea_level();
    let error = calibrate(&propeller, 1e30, &air).unwrap_err();
    assert!(
        matches!(
            error,
            RotorError::Range {
                name: "the calibration thrust",
                range: "within the propeller's reach",
                ..
            }
        ),
        "{error:?}"
    );
    assert!(error.to_string().contains("within the propeller's reach"));
    for thrust in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let bad = calibrate(&propeller, thrust, &air).unwrap_err();
        assert!(matches!(
            bad,
            RotorError::Parameter {
                name: "the calibration thrust",
                ..
            }
        ));
    }
}

/// The largest thrust the doublings reach is that of the last speed tried, 2⁴⁰ rad/s.
#[test]
fn the_doublings_stop_at_their_bound() {
    let propeller = ten_inch(None).unwrap();
    let air = sea_level();
    let top = f64::from(1_u32 << 20) * f64::from(1_u32 << 20);
    assert_eq!(CALIBRATION_DOUBLINGS, 40);
    let reach = propeller.solve(top, 0.0, &air).unwrap().thrust_n;
    let found = calibrate(&propeller, reach, &air).unwrap();
    assert!(relative(found.speed_rad_s, top) < 1e-9, "{found:?}");
    let error = calibrate(&propeller, 1.5 * reach, &air).unwrap_err();
    assert!(matches!(error, RotorError::Range { .. }), "{error:?}");
}

#[test]
fn tier_zero_scales_with_the_speed_squared_and_ignores_the_wind() {
    let coefficients = QuadraticCoefficients::new(2e-5, 3e-7).unwrap();
    let model = RotorModel::Coefficients(coefficients);
    let still = loads(&model, 500.0, 0.0, 0.0).unwrap();
    assert!(same(still.thrust_n, 2e-5 * 500.0 * 500.0));
    assert!(same(still.torque_n_m, 3e-7 * 500.0 * 500.0));
    assert!(same(still.power_w, still.torque_n_m * 500.0));
    let windy = loads(&model, 500.0, 6.0, 9.0).unwrap();
    assert_eq!(windy, still);
    for zero in [
        windy.h_force_n,
        windy.side_force_n,
        windy.roll_moment_n_m,
        windy.pitch_moment_n_m,
        windy.advance_ratio,
        windy.flapping.coning_rad,
    ] {
        assert!(same(zero, 0.0));
    }
    assert!(windy.validity.is_valid());
}

#[test]
fn tier_one_matches_the_blades_at_the_tables_points() {
    let tiers = tiers().unwrap();
    let speed = tiers.calibration.speed_rad_s;
    let advance = tiers.table;
    let table = RotorModel::Table(advance);
    let bemt = RotorModel::Bemt(tiers.propeller);
    let revolutions_per_s = speed / (2.0 * PI);
    for point in advance.points().skip(1).step_by(4) {
        let axial = point.advance_ratio * revolutions_per_s * 2.0 * RADIUS_M;
        let tabled = loads(&table, speed, axial, 0.0).unwrap();
        let solved = loads(&bemt, speed, axial, 0.0).unwrap();
        assert!(
            (tabled.thrust_n - solved.thrust_n).abs() < 1e-12,
            "{point:?}"
        );
        assert!(
            (tabled.torque_n_m - solved.torque_n_m).abs() < 1e-12,
            "{point:?}"
        );
        assert!(!tabled.validity.outside_table);
    }
    let still = loads(&table, speed, 0.0, 12.0).unwrap();
    assert_eq!(still, loads(&table, speed, 0.0, 0.0).unwrap());
}

#[test]
fn tier_one_holds_and_flags_the_tables_ends() {
    let tiers = tiers().unwrap();
    let advance = tiers.table;
    let table = RotorModel::Table(advance);
    let speed = tiers.calibration.speed_rad_s;
    let revolutions_per_s = speed / (2.0 * PI);
    let past = loads(&table, speed, 0.9 * revolutions_per_s * 2.0 * RADIUS_M, 0.0).unwrap();
    assert!(past.validity.outside_table);
    assert!(!past.validity.is_valid());
    let (last, outside) = advance.at(0.8);
    assert!(!outside);
    let density = sea_level().density_kg_m3;
    let diameter_4 = (2.0 * RADIUS_M) * (2.0 * RADIUS_M) * (2.0 * RADIUS_M) * (2.0 * RADIUS_M);
    let held =
        last.thrust_coefficient * density * revolutions_per_s * revolutions_per_s * diameter_4;
    assert!((past.thrust_n - held).abs() < 1e-12, "{past:?}");
    let descending = loads(&table, speed, -1.0, 0.0).unwrap();
    assert!(descending.validity.outside_table);
    let (first, _) = advance.at(0.0);
    let hover =
        first.thrust_coefficient * density * revolutions_per_s * revolutions_per_s * diameter_4;
    assert!((descending.thrust_n - hover).abs() < 1e-12);
}

fn three_points() -> [AdvancePoint; 3] {
    let point = |advance_ratio, thrust_coefficient, power_coefficient| AdvancePoint {
        advance_ratio,
        thrust_coefficient,
        power_coefficient,
    };
    [
        point(0.0, 0.1, 0.05),
        point(0.5, 0.06, 0.04),
        point(1.0, 0.0, 0.02),
    ]
}

#[test]
fn a_table_is_linear_between_points() {
    let table = AdvanceTable::new(&three_points(), 0.254).unwrap();
    assert!(same(table.diameter_m(), 0.254));
    assert_eq!(table.points().count(), 3);
    let (quarter, outside) = table.at(0.25);
    assert!(!outside);
    assert!(same(quarter.advance_ratio, 0.25));
    assert!((quarter.thrust_coefficient - 0.08).abs() < 1e-15);
    assert!((quarter.power_coefficient - 0.045).abs() < 1e-15);
    let (later, _) = table.at(0.875);
    assert!((later.thrust_coefficient - 0.015).abs() < 1e-15);
    assert!((later.power_coefficient - 0.025).abs() < 1e-15);
    for (index, point) in three_points().iter().enumerate() {
        let (at, beyond) = table.at(point.advance_ratio);
        assert_eq!(at, *point, "{index}");
        assert!(!beyond);
    }
    assert_eq!(table.at(-0.1), (three_points()[0], true));
    assert_eq!(table.at(1.5), (three_points()[2], true));
}

/// At an interior point the table gives that point's own values, not the segment below's
/// interpolated to its end, which can differ by rounding: 0.1 + (0.0123 − 0.1) ≠ 0.0123.
#[test]
fn an_interior_point_is_returned_exactly() {
    let points = [
        AdvancePoint {
            advance_ratio: 0.0,
            thrust_coefficient: 0.1,
            power_coefficient: 0.05,
        },
        AdvancePoint {
            advance_ratio: 0.5,
            thrust_coefficient: 0.0123,
            power_coefficient: 0.011,
        },
        AdvancePoint {
            advance_ratio: 1.0,
            thrust_coefficient: 0.0,
            power_coefficient: 0.0,
        },
    ];
    assert!(!same(0.1 + (0.0123 - 0.1), 0.0123));
    let table = AdvanceTable::new(&points, 0.254).unwrap();
    let (middle, outside) = table.at(0.5);
    assert!(!outside);
    assert!(same(middle.thrust_coefficient, 0.0123));
    assert!(same(middle.power_coefficient, 0.011));
}

#[test]
fn bad_tables_are_errors() {
    let points = three_points();
    for diameter in [0.0, -0.2, f64::NAN, f64::INFINITY] {
        let error = AdvanceTable::new(&points, diameter).unwrap_err();
        assert!(matches!(
            error,
            RotorError::Parameter {
                name: "the diameter",
                ..
            }
        ));
    }
    let one = AdvanceTable::new(&points[..1], 0.254).unwrap_err();
    assert_eq!(one, RotorError::TableLength { points: 1 });
    assert_eq!(
        one.to_string(),
        format!("an advance-ratio table needs 2 to {MAX_TABLE_POINTS} points; found 1")
    );
    let many: Vec<AdvancePoint> = (0..=MAX_TABLE_POINTS)
        .map(|k| AdvancePoint {
            advance_ratio: f64::from(u32::try_from(k).unwrap()),
            ..AdvancePoint::default()
        })
        .collect();
    assert!(AdvanceTable::new(&many[..MAX_TABLE_POINTS], 0.254).is_ok());
    let error = AdvanceTable::new(&many, 0.254).unwrap_err();
    assert_eq!(
        error,
        RotorError::TableLength {
            points: MAX_TABLE_POINTS + 1
        }
    );
}

#[test]
fn table_points_must_be_finite_and_rise() {
    let points = three_points();
    let mut level = points;
    level[2].advance_ratio = 0.5;
    assert_eq!(
        AdvanceTable::new(&level, 0.254).unwrap_err(),
        RotorError::TablePoint { index: 2 }
    );
    assert_eq!(
        RotorError::TablePoint { index: 2 }.to_string(),
        "advance-ratio table point 2 needs finite coefficients and an advance ratio above the \
         point before"
    );
    for index in 0..3 {
        for field in 0..3 {
            for bad in [f64::NAN, f64::INFINITY] {
                let mut broken = points;
                let slot = &mut broken[index];
                match field {
                    0 => slot.advance_ratio = bad,
                    1 => slot.thrust_coefficient = bad,
                    _ => slot.power_coefficient = bad,
                }
                let refused = AdvanceTable::new(&broken, 0.254).unwrap_err();
                assert_eq!(refused, RotorError::TablePoint { index }, "{field} {bad}");
            }
        }
    }
}

#[test]
fn tier_two_ignores_the_edgewise_wind_and_tier_three_does_not() {
    let tiers = tiers().unwrap();
    let bemt = RotorModel::Bemt(tiers.propeller);
    let oblique = RotorModel::BemtOblique(tiers.propeller);
    let speed = tiers.calibration.speed_rad_s;
    let axial = loads(&bemt, speed, 1.0, 0.0).unwrap();
    let edgewise = loads(&bemt, speed, 1.0, 8.0).unwrap();
    assert_eq!(edgewise, axial);
    let tilted = loads(&oblique, speed, 1.0, 8.0).unwrap();
    assert!(tilted.h_force_n > 0.01, "{tilted:?}");
    assert!(tilted.advance_ratio > 0.0);
    assert!((tilted.thrust_n - axial.thrust_n).abs() > 1e-3);
    let level = loads(&oblique, speed, 1.0, 0.0).unwrap();
    assert_eq!(level, axial);
}

#[test]
fn every_tier_refuses_the_same_inputs() {
    let tiers = tiers().unwrap();
    let speed = tiers.calibration.speed_rad_s;
    for model in &tiers.all().unwrap() {
        for bad in [0.0, -10.0, f64::NAN, f64::INFINITY] {
            let error = loads(model, bad, 0.0, 0.0).unwrap_err();
            assert!(matches!(
                error,
                RotorError::Parameter {
                    name: "the rotor speed",
                    ..
                }
            ));
        }
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let error = loads(model, speed, bad, 0.0).unwrap_err();
            assert!(matches!(
                error,
                RotorError::Parameter {
                    name: "the axial velocity",
                    ..
                }
            ));
        }
        for bad in [-1.0, f64::NAN, f64::INFINITY] {
            let error = loads(model, speed, 0.0, bad).unwrap_err();
            assert!(matches!(
                error,
                RotorError::Range {
                    name: "the edgewise speed",
                    ..
                }
            ));
        }
        assert!(loads(model, speed, -3.0, 0.0).is_ok());
    }
}

#[test]
fn coefficients_must_be_positive_and_finite() {
    for bad in [0.0, -1e-5, f64::NAN, f64::INFINITY] {
        let thrust = QuadraticCoefficients::new(bad, 1e-7).unwrap_err();
        assert!(matches!(
            thrust,
            RotorError::Parameter {
                name: "the thrust coefficient k_T",
                ..
            }
        ));
        let torque = QuadraticCoefficients::new(1e-5, bad).unwrap_err();
        assert!(matches!(
            torque,
            RotorError::Parameter {
                name: "the torque coefficient k_Q",
                ..
            }
        ));
    }
    let made = QuadraticCoefficients::new(1e-5, 2e-7).unwrap();
    assert!(same(made.thrust_n_s2(), 1e-5));
    assert!(same(made.torque_n_m_s2(), 2e-7));
}

#[test]
fn a_calibration_with_no_thrust_has_no_coefficients() {
    let propeller = ten_inch(None).unwrap();
    let air = sea_level();
    let windmilling = propeller.solve(500.0, 40.0, &air).unwrap();
    assert!(windmilling.thrust_n < 0.0);
    let calibration = Calibration {
        speed_rad_s: 500.0,
        performance: windmilling,
    };
    assert!(calibration.coefficients().is_err());
}

#[test]
fn generated_tables_need_a_range_a_count_and_a_speed() {
    let propeller = ten_inch(None).unwrap();
    let air = sea_level();
    for bad in [0.0, -0.5, f64::NAN, f64::INFINITY] {
        let error = advance_table(&propeller, 600.0, &air, bad, 9).unwrap_err();
        assert!(matches!(
            error,
            RotorError::Parameter {
                name: "the largest advance ratio",
                ..
            }
        ));
    }
    for points in [0, 1, MAX_TABLE_POINTS + 1] {
        let error = advance_table(&propeller, 600.0, &air, 0.8, points).unwrap_err();
        assert_eq!(error, RotorError::TableLength { points });
    }
    let error = advance_table(&propeller, 0.0, &air, 0.8, 9).unwrap_err();
    assert!(matches!(
        error,
        RotorError::Parameter {
            name: "the rotor speed",
            ..
        }
    ));
    let table = advance_table(&propeller, 600.0, &air, 0.8, 2).unwrap();
    let ratios: Vec<f64> = table.points().map(|point| point.advance_ratio).collect();
    assert_eq!(ratios, [0.0, 0.8]);
    assert!(same(table.diameter_m(), 2.0 * RADIUS_M));
    let full = advance_table(&propeller, 600.0, &air, 0.8, MAX_TABLE_POINTS).unwrap();
    assert_eq!(full.points().count(), MAX_TABLE_POINTS);
}

#[test]
fn tiers_have_numbers_and_names() {
    let names: Vec<&str> = RotorTier::ALL.iter().map(|tier| tier.name()).collect();
    assert_eq!(names, ["coefficients", "table", "bemt", "bemt-oblique"]);
    let numbers: Vec<u32> = RotorTier::ALL.iter().map(|tier| tier.number()).collect();
    assert_eq!(numbers, [0, 1, 2, 3]);
    for tier in RotorTier::ALL {
        assert_eq!(RotorTier::named(tier.name()), Some(tier));
    }
    assert_eq!(RotorTier::named("blade-element"), None);
}
