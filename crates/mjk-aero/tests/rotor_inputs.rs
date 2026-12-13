//! The propeller's inputs (#21): the edges of what a polar row and a blade accept, the table
//! lookup across every segment of a full row, Viterna's extension against its formulas,
//! interpolation of drag in Reynolds number, the blade's annuli, and the error messages.

use core::f64::consts::{FRAC_PI_2, PI};

use mjk_aero::rotor::{Blade, Losses, MAX_POLAR_POINTS, Polar, PolarRow, RotorError, Station};

const DEGREE: f64 = PI / 180.0;
const NO_LOSSES: Losses = Losses {
    tip: false,
    root: false,
};
const LIFT: [f64; 3] = [0.0, 0.1, 0.2];
const DRAG: [f64; 3] = [0.01, 0.01, 0.01];

/// A three-point row from −0.1 rad in steps of 0.1 rad.
fn row() -> PolarRow<'static> {
    PolarRow {
        reynolds: 1e5,
        first_alpha_rad: -0.1,
        alpha_step_rad: 0.1,
        lift: &LIFT,
        drag: &DRAG,
    }
}

fn refusal(row: PolarRow<'_>) -> Option<RotorError> {
    Polar::new(&[row], 5.0).err()
}

#[test]
fn a_row_must_have_a_positive_reynolds_number_and_step() {
    let malformed = Some(RotorError::PolarRow { index: 0 });
    assert_eq!(
        refusal(PolarRow {
            reynolds: 0.0,
            ..row()
        }),
        malformed
    );
    assert_eq!(
        refusal(PolarRow {
            alpha_step_rad: 0.0,
            ..row()
        }),
        malformed
    );
    assert_eq!(refusal(row()), None);
}

#[test]
fn a_row_must_run_from_below_zero_to_above_zero_within_ninety_degrees() {
    let range = Some(RotorError::PolarRange { index: 0 });
    let two = &LIFT[..2];
    let two_drag = &DRAG[..2];
    let pair = |first_alpha_rad: f64, alpha_step_rad: f64| PolarRow {
        first_alpha_rad,
        alpha_step_rad,
        lift: two,
        drag: two_drag,
        ..row()
    };
    // Starting at 0, or ending at 0.
    assert_eq!(
        refusal(PolarRow {
            first_alpha_rad: 0.0,
            ..row()
        }),
        range
    );
    assert_eq!(refusal(pair(-0.1, 0.1)), range);
    assert_eq!(refusal(pair(-0.2, 0.1)), range);
    // Ending at 90°, exactly: −0.5 + (0.5 + π/2) is π/2 to the bit.
    assert!((-0.5 + (0.5 + FRAC_PI_2) - FRAC_PI_2).abs() <= 0.0);
    assert_eq!(refusal(pair(-0.5, 0.5 + FRAC_PI_2)), range);
    // Starting at −90°, exactly, or below it.
    assert_eq!(refusal(pair(-FRAC_PI_2, FRAC_PI_2 + 0.1)), range);
    assert_eq!(refusal(pair(-2.0, 2.1)), range);
    // The last angle counts every step: −0.1 + 2 × 0.6 = 1.1 rad is accepted, and 3 steps
    // would not be.
    assert_eq!(
        refusal(PolarRow {
            alpha_step_rad: 0.6,
            ..row()
        }),
        None
    );
    assert_eq!(
        refusal(PolarRow {
            alpha_step_rad: 0.9,
            ..row()
        }),
        range
    );
    assert_eq!(refusal(pair(-1.5, 1.6)), None);
}

/// A full row with lift `k²/100` and drag `0.01 + k/1000` at sample `k`: the lookup is linear
/// within each of its 95 segments, at the samples and between them.
#[test]
fn every_segment_of_a_full_row_is_linear() {
    let step = 0.5 * DEGREE;
    let first = -20.0 * DEGREE;
    let points: Vec<f64> = (0..96).map(f64::from).collect();
    assert_eq!(points.len(), MAX_POLAR_POINTS);
    let lift: Vec<f64> = points.iter().map(|k| k * k / 100.0).collect();
    let drag: Vec<f64> = points.iter().map(|k| 0.01 + k / 1000.0).collect();
    let full = PolarRow {
        first_alpha_rad: first,
        alpha_step_rad: step,
        lift: &lift,
        drag: &drag,
        ..row()
    };
    let polar = Polar::new(&[full], 5.0).unwrap();
    for k in 0..95 {
        let at = f64::from(k);
        for fraction in [0.0, 0.25, 0.5, 0.75] {
            let alpha = first + step * (at + fraction);
            let lift_expected = (at * at + (2.0 * at + 1.0) * fraction) / 100.0;
            let drag_expected = 0.01 + (at + fraction) / 1000.0;
            let section = polar.coefficients(alpha, 1e5);
            assert!(
                (section.lift - lift_expected).abs() < 1e-9,
                "lift at {k} + {fraction}"
            );
            assert!(
                (section.drag - drag_expected).abs() < 1e-12,
                "drag at {k} + {fraction}"
            );
        }
    }
}

/// Viterna's lift and drag from its anchor `(α_s, C_l,s, C_d,s)`, Eqs. (BEMT-9) to (BEMT-11).
fn viterna(alpha: f64, anchor: (f64, f64, f64), max_drag: f64) -> (f64, f64) {
    let (alpha_s, lift_s, drag_s) = anchor;
    let (sin_s, cos_s) = (libm::sin(alpha_s), libm::cos(alpha_s));
    let a2 = (lift_s - max_drag * sin_s * cos_s) * sin_s / (cos_s * cos_s);
    let b2 = (drag_s - max_drag * sin_s * sin_s) / cos_s;
    let (sin, cos) = (libm::sin(alpha), libm::cos(alpha));
    (
        max_drag * sin * cos + a2 * cos * cos / sin,
        max_drag * sin * sin + b2 * cos,
    )
}

#[test]
fn viterna_follows_its_formulas_on_both_sides() {
    // Lift 2πα and drag 0.02 from −20° to 25°.
    let alphas: Vec<f64> = (0..91)
        .map(|k| (-20.0 + 0.5 * f64::from(k)) * DEGREE)
        .collect();
    let lift: Vec<f64> = alphas.iter().map(|alpha| 2.0 * PI * alpha).collect();
    let drag = vec![0.02; alphas.len()];
    let table = PolarRow {
        first_alpha_rad: -20.0 * DEGREE,
        alpha_step_rad: 0.5 * DEGREE,
        lift: &lift,
        drag: &drag,
        ..row()
    };
    let polar = Polar::new(&[table], 5.0).unwrap();
    let max_drag = polar.max_drag();
    let above = (25.0 * DEGREE, 2.0 * PI * 25.0 * DEGREE, 0.02);
    let below = (20.0 * DEGREE, 2.0 * PI * 20.0 * DEGREE, 0.02);
    let close = |alpha: f64, expected: (f64, f64)| {
        let section = polar.coefficients(alpha, 1e5);
        assert!((section.lift - expected.0).abs() < 1e-12, "lift at {alpha}");
        assert!((section.drag - expected.1).abs() < 1e-12, "drag at {alpha}");
    };
    close(40.0 * DEGREE, viterna(40.0 * DEGREE, above, max_drag));
    let (lift_60, drag_60) = viterna(60.0 * DEGREE, above, max_drag);
    close(120.0 * DEGREE, (-0.7 * lift_60, drag_60));
    close(170.0 * DEGREE, (-0.7 * above.1 * 10.0 / 25.0, 0.02));
    let (lift_40, drag_40) = viterna(40.0 * DEGREE, below, max_drag);
    close(-40.0 * DEGREE, (-lift_40, drag_40));
    let (lift_60_below, drag_60_below) = viterna(60.0 * DEGREE, below, max_drag);
    close(-120.0 * DEGREE, (0.7 * lift_60_below, drag_60_below));
}

#[test]
fn drag_is_interpolated_in_reynolds_number() {
    let low = [0.4, 0.4, 0.4];
    let high = [0.8, 0.8, 0.8];
    let low_drag = [0.02, 0.02, 0.02];
    let high_drag = [0.01, 0.01, 0.01];
    let rows = [
        PolarRow {
            reynolds: 5e4,
            lift: &low,
            drag: &low_drag,
            ..row()
        },
        PolarRow {
            reynolds: 1e5,
            lift: &high,
            drag: &high_drag,
            ..row()
        },
    ];
    let polar = Polar::new(&rows, 5.0).unwrap();
    let quarter = polar.coefficients(0.05, 6.25e4);
    assert!((quarter.lift - 0.5).abs() < 1e-14);
    assert!((quarter.drag - 0.0175).abs() < 1e-15);
    assert!(!quarter.reynolds_out_of_range);
}

fn station(radius_ratio: f64, chord_ratio: f64, twist_rad: f64) -> Station {
    Station {
        radius_ratio,
        chord_ratio,
        twist_rad,
    }
}

#[test]
fn the_annuli_take_chord_and_twist_from_their_stations() {
    let stations = [
        station(0.2, 0.10, 0.40),
        station(0.3, 0.25, 0.30),
        station(0.55, 0.15, 0.32),
        station(0.9, 0.30, 0.10),
        station(1.0, 0.05, 0.02),
    ];
    let blade = Blade::new(0.5, 3, &stations, 16, NO_LOSSES).unwrap();
    assert!((blade.root_ratio() - 0.2).abs() < 1e-15);
    let mut count = 0;
    for (index, annulus) in (0..16).zip(blade.annuli()) {
        let ratio = 0.2 + (f64::from(index) + 0.5) * 0.05;
        let pair = stations
            .windows(2)
            .find(|pair| ratio <= pair[1].radius_ratio)
            .unwrap();
        let (inner, outer) = (pair[0], pair[1]);
        let fraction = (ratio - inner.radius_ratio) / (outer.radius_ratio - inner.radius_ratio);
        let chord = 0.5 * (inner.chord_ratio + (outer.chord_ratio - inner.chord_ratio) * fraction);
        let twist = inner.twist_rad + (outer.twist_rad - inner.twist_rad) * fraction;
        assert!(
            (annulus.radius_m - 0.5 * ratio).abs() < 1e-15,
            "radius {index}"
        );
        assert!((annulus.width_m - 0.025).abs() < 1e-15, "width {index}");
        assert!((annulus.chord_m - chord).abs() < 1e-15, "chord {index}");
        assert!((annulus.twist_rad - twist).abs() < 1e-15, "twist {index}");
        count += 1;
    }
    assert_eq!(count, 16);
}

#[test]
fn a_blade_refuses_a_repeated_station() {
    let repeated = [
        station(0.2, 0.1, 0.1),
        station(0.2, 0.1, 0.1),
        station(1.0, 0.1, 0.1),
    ];
    assert_eq!(
        Blade::new(0.1, 2, &repeated, 10, NO_LOSSES).err(),
        Some(RotorError::Station { index: 1 })
    );
    let from_the_axis = [station(0.0, 0.1, 0.1), station(1.0, 0.1, 0.1)];
    assert_eq!(
        Blade::new(0.1, 2, &from_the_axis, 10, NO_LOSSES).err(),
        Some(RotorError::Station { index: 0 })
    );
}

#[test]
fn every_error_explains_itself() {
    let errors = [
        (
            RotorError::Parameter {
                name: "the radius",
                value: -1.0,
            },
            "the radius must be positive and finite; found -1",
        ),
        (
            RotorError::PolarRows { rows: 9 },
            "a polar needs 1 to 8 Reynolds numbers; found 9",
        ),
        (RotorError::PolarRow { index: 2 }, "polar row 2 needs"),
        (
            RotorError::PolarRange { index: 3 },
            "the angles of polar row 3 must run",
        ),
        (
            RotorError::BladeLength {
                stations: 1,
                annuli: 0,
            },
            "found 1 stations and 0 annuli",
        ),
        (RotorError::Station { index: 4 }, "blade station 4 needs"),
    ];
    for (error, expected) in errors {
        let message = error.to_string();
        assert!(message.contains(expected), "{message}");
    }
}
