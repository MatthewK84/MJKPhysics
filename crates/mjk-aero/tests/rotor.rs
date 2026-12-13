//! The propeller (#21): the polar and its Viterna extension, the blade's annuli, an exact closed
//! form for the solver (a rotor built for uniform inflow), the momentum-theory trend in climb, and
//! the validity flags.

use core::f64::consts::PI;

use mjk_aero::rotor::{
    Blade, Losses, MAX_POLAR_POINTS, Performance, Polar, PolarRow, Propeller, RotorError, Station,
};
use mjk_env::{Air, Atmosphere};
use proptest::prelude::*;

const DEGREE: f64 = PI / 180.0;
const LIFT_SLOPE: f64 = 2.0 * PI;
const NO_LOSSES: Losses = Losses {
    tip: false,
    root: false,
};
/// Annuli of the uniform-inflow rotor.
const ANNULI: u32 = 40;
const BOTH_LOSSES: Losses = Losses {
    tip: true,
    root: true,
};

fn sea_level() -> Air {
    Atmosphere::standard().at(0.0).unwrap_or(Air {
        temperature_k: f64::NAN,
        pressure_pa: f64::NAN,
        density_kg_m3: f64::NAN,
        speed_of_sound_m_s: f64::NAN,
        dynamic_viscosity_pa_s: f64::NAN,
    })
}

/// Angles from −20° to 25° in 0.5° steps.
fn angles() -> Vec<f64> {
    (0..91)
        .map(|k| (-20.0 + 0.5 * f64::from(k)) * DEGREE)
        .collect()
}

/// A thin airfoil's lift, `2πα`, and a constant drag, at one Reynolds number.
fn thin_airfoil(drag: f64) -> Result<Polar, RotorError> {
    let alphas = angles();
    let lift: Vec<f64> = alphas.iter().map(|alpha| LIFT_SLOPE * alpha).collect();
    let drag = vec![drag; alphas.len()];
    let row = PolarRow {
        reynolds: 1e5,
        first_alpha_rad: -20.0 * DEGREE,
        alpha_step_rad: 0.5 * DEGREE,
        lift: &lift,
        drag: &drag,
    };
    Polar::new(&[row], 5.0)
}

/// A 10-inch, two-bladed propeller shaped like the APC Slow Flyer 10×4.7 (UIUC geometry).
fn ten_inch(drag: f64, losses: Losses) -> Result<Propeller, RotorError> {
    let published = [
        (0.15, 0.109, 21.11),
        (0.30, 0.176, 24.11),
        (0.50, 0.223, 17.06),
        (0.75, 0.197, 10.27),
        (0.90, 0.130, 7.27),
        (1.00, 0.042, 5.04),
    ];
    let stations: Vec<Station> = published
        .iter()
        .map(|&(r, c, beta)| Station {
            radius_ratio: r,
            chord_ratio: c,
            twist_rad: beta * DEGREE,
        })
        .collect();
    let blade = Blade::new(0.127, 2, &stations, 40, losses)?;
    Ok(Propeller::new(blade, thin_airfoil(drag)?))
}

fn solve(propeller: &Propeller, rpm: f64, axial_m_s: f64) -> Result<Performance, RotorError> {
    propeller.solve(rpm * PI / 30.0, axial_m_s, &sea_level())
}

#[test]
fn the_table_is_linear_between_samples() {
    let polar = thin_airfoil(0.01).expect("usable");
    let alpha = 3.3 * DEGREE;
    let at = polar.coefficients(alpha, 1e5);
    assert!((at.lift - LIFT_SLOPE * alpha).abs() < 1e-14);
    assert!((at.drag - 0.01).abs() < 1e-16);
    assert!(!at.reynolds_out_of_range);
}

#[test]
fn viterna_meets_the_table_at_both_ends() {
    let polar = thin_airfoil(0.02).expect("usable");
    for end in [25.0 * DEGREE, -20.0 * DEGREE] {
        let inside = polar.coefficients(end, 1e5);
        let beyond = polar.coefficients(end + end.signum() * 1e-9, 1e5);
        assert!(
            (inside.lift - beyond.lift).abs() < 1e-7,
            "lift jumps at {end}"
        );
        assert!(
            (inside.drag - beyond.drag).abs() < 1e-7,
            "drag jumps at {end}"
        );
    }
}

#[test]
fn viterna_reaches_its_flat_plate_drag_at_ninety_degrees() {
    let polar = thin_airfoil(0.02).expect("usable");
    let up = polar.coefficients(PI / 2.0, 1e5);
    let down = polar.coefficients(-PI / 2.0, 1e5);
    assert!((up.drag - polar.max_drag()).abs() < 1e-12);
    assert!((down.drag - polar.max_drag()).abs() < 1e-12);
    assert!(up.lift.abs() < 1e-12 && down.lift.abs() < 1e-12);
    assert!((polar.max_drag() - (1.11 + 0.018 * 5.0)).abs() < 1e-15);
}

#[test]
fn reversed_flow_is_continuous_and_lift_vanishes_at_180_degrees() {
    let polar = thin_airfoil(0.02).expect("usable");
    let mirror = PI - 25.0 * DEGREE;
    let a = polar.coefficients(mirror - 1e-9, 1e5);
    let b = polar.coefficients(mirror + 1e-9, 1e5);
    assert!((a.lift - b.lift).abs() < 1e-6 && (a.drag - b.drag).abs() < 1e-6);
    let tail = polar.coefficients(PI, 1e5);
    assert!(tail.lift.abs() < 1e-12);
    let wrapped = polar.coefficients(PI + 0.1, 1e5);
    let same = polar.coefficients(-PI + 0.1, 1e5);
    assert!((wrapped.lift - same.lift).abs() < 1e-12);
}

#[test]
fn reynolds_number_is_interpolated_and_flagged_outside_the_rows() {
    let alphas = angles();
    let low: Vec<f64> = alphas.iter().map(|_| 0.4).collect();
    let high: Vec<f64> = alphas.iter().map(|_| 0.8).collect();
    let drag = vec![0.02; alphas.len()];
    let row = |reynolds, lift: &[f64]| PolarRow {
        reynolds,
        first_alpha_rad: -20.0 * DEGREE,
        alpha_step_rad: 0.5 * DEGREE,
        lift: lift.to_vec().leak(),
        drag: drag.clone().leak(),
    };
    let polar = Polar::new(&[row(5e4, &low), row(1e5, &high)], 5.0).unwrap();
    let middle = polar.coefficients(0.0, 7.5e4);
    assert!((middle.lift - 0.6).abs() < 1e-14 && !middle.reynolds_out_of_range);
    let below = polar.coefficients(0.0, 1e4);
    assert!((below.lift - 0.4).abs() < 1e-14 && below.reynolds_out_of_range);
    let above = polar.coefficients(0.0, 1e6);
    assert!((above.lift - 0.8).abs() < 1e-14 && above.reynolds_out_of_range);
}

#[test]
fn malformed_polars_are_refused() {
    let lift = [0.0, 0.1, 0.2];
    let drag = [0.01, 0.01, 0.01];
    let row = PolarRow {
        reynolds: 1e5,
        first_alpha_rad: -0.1,
        alpha_step_rad: 0.1,
        lift: &lift,
        drag: &drag,
    };
    assert_eq!(
        Polar::new(&[], 5.0).err(),
        Some(RotorError::PolarRows { rows: 0 })
    );
    let positive = PolarRow {
        first_alpha_rad: 0.1,
        ..row
    };
    assert_eq!(
        Polar::new(&[positive], 5.0).err(),
        Some(RotorError::PolarRange { index: 0 })
    );
    let negative_drag = [0.01, -0.01, 0.01];
    let bad = PolarRow {
        drag: &negative_drag,
        ..row
    };
    assert_eq!(
        Polar::new(&[bad], 5.0).err(),
        Some(RotorError::PolarRow { index: 0 })
    );
    assert_eq!(
        Polar::new(&[row, row], 5.0).err(),
        Some(RotorError::PolarRow { index: 1 })
    );
    let long = vec![0.0; MAX_POLAR_POINTS + 1];
    let too_long = PolarRow {
        lift: &long,
        drag: &long,
        ..row
    };
    assert_eq!(
        Polar::new(&[too_long], 5.0).err(),
        Some(RotorError::PolarRow { index: 0 })
    );
}

#[test]
fn malformed_blades_and_inputs_are_refused() {
    let station = |r| Station {
        radius_ratio: r,
        chord_ratio: 0.1,
        twist_rad: 0.1,
    };
    let backward = [station(0.5), station(0.3)];
    assert_eq!(
        Blade::new(0.1, 2, &backward, 10, NO_LOSSES).err(),
        Some(RotorError::Station { index: 1 })
    );
    let usable = [station(0.2), station(1.0)];
    assert_eq!(
        Blade::new(0.1, 2, &usable, 0, NO_LOSSES).err(),
        Some(RotorError::BladeLength {
            stations: 2,
            annuli: 0
        })
    );
    assert!(Blade::new(0.1, 0, &usable, 10, NO_LOSSES).is_err());
    assert!(Blade::new(-0.1, 2, &usable, 10, NO_LOSSES).is_err());
    let propeller = Propeller::new(
        Blade::new(0.1, 2, &usable, 10, NO_LOSSES).expect("usable"),
        thin_airfoil(0.01).expect("usable"),
    );
    assert!(propeller.solve(0.0, 0.0, &sea_level()).is_err());
    assert!(propeller.solve(100.0, f64::NAN, &sea_level()).is_err());
}

/// A rotor built for a uniform induced velocity `v` in hover, with no losses, a thin airfoil and
/// no drag: on each annulus, the twist that makes the blade elements' thrust equal the momentum
/// thrust at `v`. Its exact totals follow from momentum theory, Eq. (BEMT-4), alone.
fn uniform_inflow_rotor(v: f64, speed: f64) -> Result<(Propeller, f64, f64), RotorError> {
    let (radius, chord_ratio, root, blades) = (0.127, 0.2, 0.2, 2.0);
    let chord = chord_ratio * radius;
    let width_ratio = (1.0 - root) / f64::from(ANNULI);
    let twist_at = |ratio: f64| {
        let (r, tangential) = (ratio * radius, speed * ratio * radius);
        let speed_sq = v * v + tangential * tangential;
        let cos = tangential / speed_sq.sqrt();
        let lift = 8.0 * PI * r * v * v / (blades * chord * speed_sq * cos);
        libm::atan2(v, tangential) + lift / LIFT_SLOPE
    };
    let station = |ratio: f64| Station {
        radius_ratio: ratio,
        chord_ratio,
        twist_rad: twist_at(ratio),
    };
    // Stations at the root, at every annulus's midpoint, as (BEMT-1) computes it, and at the tip.
    let midpoints = (0..ANNULI).map(|index| station(root + (f64::from(index) + 0.5) * width_ratio));
    let stations: Vec<Station> = std::iter::once(station(root))
        .chain(midpoints)
        .chain(std::iter::once(station(1.0)))
        .collect();
    let annuli = usize::try_from(ANNULI).unwrap_or(0);
    let blade = Blade::new(radius, 2, &stations, annuli, NO_LOSSES)?;
    Ok((Propeller::new(blade, thin_airfoil(0.0)?), radius, root))
}

#[test]
fn a_rotor_built_for_uniform_inflow_gives_momentum_theory_exactly() {
    let (v, speed) = (5.0, 600.0);
    let (propeller, radius, root) = uniform_inflow_rotor(v, speed).expect("usable");
    let air = sea_level();
    let result = propeller.solve(speed, 0.0, &air).unwrap();
    let rho = air.density_kg_m3;
    // Midpoint sums of r·dr are exact: T = 2πρv²R²(1 − r_h²), P = T·v.
    let thrust = 2.0 * PI * rho * v * v * radius * radius * (1.0 - root * root);
    assert!(
        (result.thrust_n / thrust - 1.0).abs() < 1e-12,
        "{} vs {thrust}",
        result.thrust_n
    );
    assert!((result.power_w / (thrust * v) - 1.0).abs() < 1e-12);
    // FM = T·v_h/P, with v_h from the full disk: √(1 − r_h²).
    let merit = result.figure_of_merit.unwrap();
    assert!(
        (merit - (1.0 - root * root).sqrt()).abs() < 1e-12,
        "{merit}"
    );
    assert!(result.validity.is_valid());
}

#[test]
fn coefficients_follow_their_definitions() {
    let propeller = ten_inch(0.012, BOTH_LOSSES).expect("usable");
    let air = sea_level();
    let (speed, axial) = (5000.0 * PI / 30.0, 6.0);
    let result = propeller.solve(speed, axial, &air).unwrap();
    let (n, d, rho): (f64, f64, f64) = (speed / (2.0 * PI), 0.254, air.density_kg_m3);
    assert!(
        (result.thrust_coefficient - result.thrust_n / (rho * n * n * (d * d * d * d))).abs()
            < 1e-15
    );
    assert!(
        (result.power_coefficient - result.power_w / (rho * n * n * n * d * d * d * d * d)).abs()
            < 1e-15
    );
    assert!((result.advance_ratio - axial / (n * d)).abs() < 1e-15);
    assert!((result.power_w - result.torque_n_m * speed).abs() < 1e-12);
    assert!(result.figure_of_merit.is_none());
}

#[test]
fn hover_is_plausible_for_a_ten_inch_propeller() {
    let propeller = ten_inch(0.015, BOTH_LOSSES).expect("usable");
    let result = solve(&propeller, 5000.0, 0.0).expect("solves");
    assert!(
        (0.05..0.2).contains(&result.thrust_coefficient),
        "{}",
        result.thrust_coefficient
    );
    let merit = result.figure_of_merit.unwrap();
    assert!((0.3..0.85).contains(&merit), "{merit}");
}

#[test]
fn losses_reduce_thrust() {
    let with = solve(&ten_inch(0.015, BOTH_LOSSES).expect("usable"), 5000.0, 0.0).expect("solves");
    let without = solve(&ten_inch(0.015, NO_LOSSES).expect("usable"), 5000.0, 0.0).expect("solves");
    assert!(with.thrust_n < without.thrust_n);
}

#[test]
fn descent_within_the_vortex_ring_band_is_flagged() {
    let propeller = ten_inch(0.015, BOTH_LOSSES).expect("usable");
    let hover = solve(&propeller, 5000.0, 0.0).expect("solves");
    let v_h = (hover.thrust_n / (2.0 * 1.225 * PI * 0.127 * 0.127)).sqrt();
    assert!(!hover.validity.vortex_ring_state);
    let slow = solve(&propeller, 5000.0, -0.5 * v_h).expect("solves");
    assert!(slow.validity.vortex_ring_state && !slow.validity.is_valid());
    let fast = solve(&propeller, 5000.0, -6.0 * v_h).expect("solves");
    assert!(!fast.validity.vortex_ring_state);
}

#[test]
fn a_fast_tip_is_flagged() {
    let propeller = ten_inch(0.015, BOTH_LOSSES).expect("usable");
    let slow = solve(&propeller, 7000.0, 0.0).expect("solves");
    assert!(!slow.validity.tip_mach_above_limit);
    let fast = solve(&propeller, 9000.0, 0.0).expect("solves");
    assert!(fast.validity.tip_mach_above_limit);
}

#[test]
fn a_solve_is_repeatable_to_the_bit() {
    let propeller = ten_inch(0.015, BOTH_LOSSES).expect("usable");
    let a = solve(&propeller, 6020.0, 7.3).expect("solves");
    let b = solve(&propeller, 6020.0, 7.3).expect("solves");
    assert_eq!(a.thrust_n.to_bits(), b.thrust_n.to_bits());
    assert_eq!(a.torque_n_m.to_bits(), b.torque_n_m.to_bits());
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    /// At fixed speed, thrust falls as the climb speed rises, as momentum theory says.
    #[test]
    fn thrust_falls_with_climb_speed(
        rpm in 3000.0..7000.0_f64,
        slower in 0.0..15.0_f64,
        faster_by in 0.05..5.0_f64,
    ) {
        let propeller = ten_inch(0.015, BOTH_LOSSES).expect("usable");
        let a = solve(&propeller, rpm, slower).expect("solves");
        let b = solve(&propeller, rpm, slower + faster_by).expect("solves");
        prop_assert!(b.thrust_n < a.thrust_n, "{} then {}", a.thrust_n, b.thrust_n);
    }
}
