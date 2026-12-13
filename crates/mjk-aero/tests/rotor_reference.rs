//! The propeller solver (#21) against an independent reference: the balance of Eqs. (BEMT-2) to
//! (BEMT-6) written out again here, from the book, and solved by a fine scan and a long
//! bisection. The polar is linear in angle of attack with a lift slope and drag that change with
//! Reynolds number, so the reference can evaluate it in closed form; the rotor has both of
//! Prandtl's losses, profile drag, and climbs. Also: the bracket's ends, and exact flag counts.

use core::f64::consts::PI;

use mjk_aero::rotor::{
    Annulus, Blade, Losses, Performance, Polar, PolarRow, Propeller, RotorError, Station,
};
use mjk_env::{Air, Atmosphere};

const DEGREE: f64 = PI / 180.0;
const FIRST_ALPHA_RAD: f64 = -20.0 * DEGREE;
const ALPHA_STEP_RAD: f64 = 0.5 * DEGREE;
const POINTS: u32 = 91;
const LAST_ALPHA_RAD: f64 = 25.0 * DEGREE;
/// Two polar rows: Reynolds number, lift slope per radian, drag.
const ROWS: [(f64, f64, f64); 2] = [(5e3, 5.4, 0.035), (2e5, 6.1, 0.011)];
const BLADES: u32 = 2;
const RADIUS_M: f64 = 0.127;
const ANNULI: usize = 40;
/// The APC Slow Flyer 10×4.7's published stations: r/R, c/R, twist in degrees.
const TEN_INCH: [(f64, f64, f64); 6] = [
    (0.15, 0.109, 21.11),
    (0.30, 0.176, 24.11),
    (0.50, 0.223, 17.06),
    (0.75, 0.197, 10.27),
    (0.90, 0.130, 7.27),
    (1.00, 0.042, 5.04),
];
const BOTH_LOSSES: Losses = Losses {
    tip: true,
    root: true,
};
const NO_LOSSES: Losses = Losses {
    tip: false,
    root: false,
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

/// A polar of rows `(Reynolds number, lift slope, drag)`, tabulated from −20° to 25°.
fn linear_polar(rows: &[(f64, f64, f64)]) -> Result<Polar, RotorError> {
    let alphas: Vec<f64> = (0..POINTS)
        .map(|k| FIRST_ALPHA_RAD + ALPHA_STEP_RAD * f64::from(k))
        .collect();
    let tables: Vec<(Vec<f64>, Vec<f64>)> = rows
        .iter()
        .map(|&(_, slope, drag)| {
            let lift = alphas.iter().map(|alpha| slope * alpha).collect();
            (lift, vec![drag; alphas.len()])
        })
        .collect();
    let polar_rows: Vec<PolarRow<'_>> = rows
        .iter()
        .zip(&tables)
        .map(|(&(reynolds, _, _), (lift, drag))| PolarRow {
            reynolds,
            first_alpha_rad: FIRST_ALPHA_RAD,
            alpha_step_rad: ALPHA_STEP_RAD,
            lift,
            drag,
        })
        .collect();
    Polar::new(&polar_rows, 5.0)
}

/// A blade of `stations` (r/R, c/R, twist in degrees) with `losses`.
fn blade(stations: &[(f64, f64, f64)], losses: Losses) -> Result<Blade, RotorError> {
    let stations: Vec<Station> = stations
        .iter()
        .map(|&(radius_ratio, chord_ratio, twist_deg)| Station {
            radius_ratio,
            chord_ratio,
            twist_rad: twist_deg * DEGREE,
        })
        .collect();
    Blade::new(RADIUS_M, BLADES, &stations, ANNULI, losses)
}

/// The operating point the reference solves, and the polar it reads past the tables.
#[derive(Clone, Copy)]
struct Case<'a> {
    speed_rad_s: f64,
    axial_m_s: f64,
    root_m: f64,
    losses: Losses,
    polar: &'a Polar,
}

/// Prandtl's factor for `exponent`, Eq. (BEMT-5).
fn prandtl(exponent: f64) -> f64 {
    2.0 / PI * libm::acos(libm::exp(-exponent))
}

/// The reference's blade-element thrust and torque, and its momentum thrust, at `v`.
fn reference_balance(annulus: &Annulus, case: &Case<'_>, v: f64) -> [f64; 3] {
    let polar = case.polar;
    let air = sea_level();
    let [(re_0, slope_0, drag_0), (re_1, slope_1, drag_1)] = ROWS;
    let (normal, tangential, r) = (
        case.axial_m_s + v,
        case.speed_rad_s * annulus.radius_m,
        annulus.radius_m,
    );
    let inflow = libm::atan2(normal, tangential);
    let speed_sq = normal * normal + tangential * tangential;
    let reynolds =
        air.density_kg_m3 * speed_sq.sqrt() * annulus.chord_m / air.dynamic_viscosity_pa_s;
    let between = ((reynolds - re_0) / (re_1 - re_0)).clamp(0.0, 1.0);
    let alpha = annulus.twist_rad - inflow;
    let (lift, drag) = if (FIRST_ALPHA_RAD..=LAST_ALPHA_RAD).contains(&alpha) {
        (
            (slope_0 + (slope_1 - slope_0) * between) * alpha,
            drag_0 + (drag_1 - drag_0) * between,
        )
    } else {
        // Past the table, the Viterna extension, which tests of its own cover.
        let section = polar.coefficients(alpha, reynolds);
        (section.lift, section.drag)
    };
    let q = 0.5 * air.density_kg_m3 * speed_sq * f64::from(BLADES) * annulus.chord_m;
    let (sin, cos) = (libm::sin(inflow), libm::cos(inflow));
    let half_blades = 0.5 * f64::from(BLADES);
    let tip = prandtl(half_blades * (RADIUS_M - r) / (r * sin.abs()));
    let root = prandtl(half_blades * (r - case.root_m) / (case.root_m * sin.abs()));
    let loss = if case.losses.tip { tip } else { 1.0 } * if case.losses.root { root } else { 1.0 };
    [
        q * annulus.width_m * (lift * cos - drag * sin),
        q * annulus.width_m * (lift * sin + drag * cos) * r,
        4.0 * PI * air.density_kg_m3 * r * annulus.width_m * loss * normal.abs() * v,
    ]
}

fn residual(annulus: &Annulus, case: &Case<'_>, v: f64) -> f64 {
    let [thrust, _, momentum] = reference_balance(annulus, case, v);
    thrust - momentum
}

/// The root of the residual in [`low`, `high`], where it falls through zero, after 200 halvings.
fn refine(annulus: &Annulus, case: &Case<'_>, low: f64, high: f64) -> f64 {
    let (mut low, mut high) = (low, high);
    for _ in 0..200 {
        let middle = 0.5 * (low + high);
        if residual(annulus, case, middle) > 0.0 {
            low = middle;
        } else {
            high = middle;
        }
    }
    0.5 * (low + high)
}

/// The smallest root of the residual in [`from`, `to`], found by a scan in steps of 1 mm/s and
/// then refined; `None` if the residual does not fall through zero there.
fn first_root(annulus: &Annulus, case: &Case<'_>, from: f64, to: f64) -> Option<f64> {
    let mut low = from;
    // bound: the span in 1 mm/s steps.
    while low < to {
        let high = (low + 1e-3).min(to);
        if residual(annulus, case, low) > 0.0 && residual(annulus, case, high) <= 0.0 {
            return Some(refine(annulus, case, low, high));
        }
        low = high;
    }
    None
}

/// The root the book's Eq. (BEMT-14) asks for. In climb and hover, the smallest above
/// `v = −V/2`, where the far wake would stop. In descent, the smallest with the flow coming up
/// through the disk, `0 < v ≤ |V|/2` (the windmill-brake state); failing that, the smallest with
/// the flow going down, `v ≥ |V|`.
fn reference_root(annulus: &Annulus, case: &Case<'_>) -> f64 {
    let axial = case.axial_m_s;
    let found = if axial < 0.0 {
        first_root(annulus, case, 0.0, -0.5 * axial)
            .or_else(|| first_root(annulus, case, -axial, 300.0))
    } else {
        first_root(annulus, case, -0.5 * axial, 300.0)
    };
    found.unwrap_or(f64::NAN)
}

/// The reference's thrust and torque.
fn reference(blade: &Blade, case: &Case<'_>) -> (f64, f64) {
    let (mut thrust, mut torque) = (0.0, 0.0);
    for annulus in blade.annuli() {
        let v = reference_root(annulus, case);
        let [t, q, _] = reference_balance(annulus, case, v);
        thrust += t;
        torque += q;
    }
    (thrust, torque)
}

fn solve(propeller: &Propeller, rpm: f64, axial_m_s: f64) -> Result<Performance, RotorError> {
    propeller.solve(rpm * PI / 30.0, axial_m_s, &sea_level())
}

/// The solver and the reference at `rpm` and `axial_m_s`, with `losses`.
fn compare(rpm: f64, axial_m_s: f64, losses: Losses) -> Result<(), RotorError> {
    let label = format!("{rpm} rpm, {axial_m_s} m/s, {losses:?}");
    let blade = blade(&TEN_INCH, losses)?;
    let polar = linear_polar(&ROWS)?;
    let result = solve(&Propeller::new(blade, polar), rpm, axial_m_s)?;
    let case = Case {
        speed_rad_s: rpm * PI / 30.0,
        axial_m_s,
        root_m: 0.15 * RADIUS_M,
        losses,
        polar: &polar,
    };
    let (thrust, torque) = reference(&blade, &case);
    let (relative_thrust, relative_torque) = (
        result.thrust_n / thrust - 1.0,
        result.torque_n_m / torque - 1.0,
    );
    assert!(
        relative_thrust.abs() < 1e-9,
        "{label}: {} vs {thrust}",
        result.thrust_n
    );
    assert!(
        relative_torque.abs() < 1e-9,
        "{label}: {} vs {torque}",
        result.torque_n_m
    );
    assert_eq!(result.validity.unbracketed, 0, "{label}");
    assert_eq!(result.validity.reynolds_out_of_range, 0, "{label}");
    Ok(())
}

#[test]
fn the_solver_matches_an_independent_reference() {
    compare(6000.0, 0.0, BOTH_LOSSES).unwrap();
    compare(5000.0, 4.0, BOTH_LOSSES).unwrap();
    compare(
        6500.0,
        2.0,
        Losses {
            tip: true,
            root: false,
        },
    )
    .unwrap();
    compare(
        4000.0,
        1.0,
        Losses {
            tip: false,
            root: true,
        },
    )
    .unwrap();
    compare(5500.0, 3.0, NO_LOSSES).unwrap();
}

/// Past zero thrust the induced velocity is negative, down to −V/2, and the bracket still holds;
/// in fast descent the flow comes up through the disk.
#[test]
fn the_solver_matches_the_reference_past_zero_thrust_and_in_fast_descent() {
    for axial_m_s in [14.0, 25.0, 40.0, -20.0, -35.0] {
        compare(5000.0, axial_m_s, BOTH_LOSSES).unwrap();
    }
    let blade = blade(&TEN_INCH, BOTH_LOSSES).unwrap();
    let windmill = solve(
        &Propeller::new(blade, linear_polar(&ROWS).unwrap()),
        5000.0,
        14.0,
    )
    .unwrap();
    assert!(windmill.thrust_n < 0.0);
}

/// A blade twisted below zero lift pulls backward at every induced velocity: no annulus is
/// bracketed, and each takes the end of its bracket nearer a root, no induced velocity.
#[test]
fn a_blade_that_never_lifts_is_flagged_at_every_annulus() {
    let lift: Vec<f64> = (0..POINTS)
        .map(|k| 2.0 * PI * (FIRST_ALPHA_RAD + ALPHA_STEP_RAD * f64::from(k)))
        .collect();
    let drag = vec![0.0; lift.len()];
    let row = PolarRow {
        reynolds: 1e5,
        first_alpha_rad: FIRST_ALPHA_RAD,
        alpha_step_rad: ALPHA_STEP_RAD,
        lift: &lift,
        drag: &drag,
    };
    let blade = blade(&[(0.2, 0.15, -8.0), (1.0, 0.15, -8.0)], BOTH_LOSSES).unwrap();
    let propeller = Propeller::new(blade, Polar::new(&[row], 5.0).unwrap());
    let speed = 5000.0 * PI / 30.0;
    let result = propeller.solve(speed, 0.0, &sea_level()).unwrap();
    assert_eq!(result.validity.unbracketed, 40);
    let rho = sea_level().density_kg_m3;
    let expected: f64 = blade
        .annuli()
        .map(|annulus| {
            let tangential = speed * annulus.radius_m;
            0.5 * rho
                * tangential
                * tangential
                * 2.0
                * annulus.chord_m
                * annulus.width_m
                * 2.0
                * PI
                * annulus.twist_rad
        })
        .sum();
    assert!(
        (result.thrust_n / expected - 1.0).abs() < 1e-12,
        "{} vs {expected}",
        result.thrust_n
    );
}

#[test]
fn every_annulus_outside_the_rows_is_counted() {
    let polar = linear_polar(&[(1e6, 5.4, 0.035), (2e6, 6.1, 0.011)]).unwrap();
    let propeller = Propeller::new(blade(&TEN_INCH, BOTH_LOSSES).unwrap(), polar);
    let result = solve(&propeller, 5000.0, 0.0).unwrap();
    assert_eq!(result.validity.reynolds_out_of_range, 40);
    assert!(!result.validity.is_valid());
}

/// The tip Mach number counts the axial velocity too: a 100 m/s tip, Mach 0.294 alone, is
/// above 0.3 with 30 m/s of climb.
#[test]
fn the_tip_mach_number_includes_the_axial_velocity() {
    let propeller = Propeller::new(
        blade(&TEN_INCH, BOTH_LOSSES).unwrap(),
        linear_polar(&ROWS).unwrap(),
    );
    let speed = 100.0 / RADIUS_M;
    let air = sea_level();
    let still = propeller.solve(speed, 0.0, &air).unwrap();
    assert!(!still.validity.tip_mach_above_limit);
    let climbing = propeller.solve(speed, 30.0, &air).unwrap();
    assert!(climbing.validity.tip_mach_above_limit);
}
