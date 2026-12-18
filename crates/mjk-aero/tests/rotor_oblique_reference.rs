//! The oblique-flow solver (#22) against an independent reference: Eqs. (ROTF-1) to (ROTF-5)
//! written out again here, from the book, each annulus's inflow found by a scan and a long
//! bisection. The polar is linear in angle of attack, as in the axial reference, so the
//! reference evaluates it in closed form. For flapping blades the reference takes the solver's
//! flap angles, checks the loads at them, and checks that they satisfy the flap equation,
//! Eq. (ROTF-10), with its own aerodynamic moments.

use core::f64::consts::PI;

use mjk_aero::rotor::{
    AZIMUTHS, Annulus, Blade, FlapHinge, Flapping, LOCK_DENSITY_KG_M3, LOCK_LIFT_SLOPE, Losses,
    Polar, PolarRow, Propeller, RelativeWind, RotorError, RotorLoads, Spin, Station,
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

fn ten_inch() -> Result<Blade, RotorError> {
    let stations: Vec<Station> = TEN_INCH
        .iter()
        .map(|&(radius_ratio, chord_ratio, twist_deg)| Station {
            radius_ratio,
            chord_ratio,
            twist_rad: twist_deg * DEGREE,
        })
        .collect();
    Blade::new(RADIUS_M, BLADES, &stations, ANNULI, BOTH_LOSSES)
}

/// The operating point the reference solves, and the flap angles it holds.
#[derive(Clone, Copy)]
struct Case<'a> {
    speed_rad_s: f64,
    axial_m_s: f64,
    edgewise_m_s: f64,
    flap: Flapping,
    polar: &'a Polar,
}

/// One annulus's loads per blade, averaged over azimuth: thrust, in-plane drag, H-force, side
/// force, and the thrust's steady, `2 cos ψ` and `2 sin ψ` harmonics.
type Ring = [f64; 7];

fn prandtl(exponent: f64) -> f64 {
    2.0 / PI * libm::acos(libm::exp(-exponent))
}

/// The section's lift and drag coefficients, linear in angle of attack inside the table.
fn section(case: &Case<'_>, alpha: f64, reynolds: f64) -> (f64, f64) {
    let [(re_0, slope_0, drag_0), (re_1, slope_1, drag_1)] = ROWS;
    let between = ((reynolds - re_0) / (re_1 - re_0)).clamp(0.0, 1.0);
    if (FIRST_ALPHA_RAD..=LAST_ALPHA_RAD).contains(&alpha) {
        (
            (slope_0 + (slope_1 - slope_0) * between) * alpha,
            drag_0 + (drag_1 - drag_0) * between,
        )
    } else {
        let coefficients = case.polar.coefficients(alpha, reynolds);
        (coefficients.lift, coefficients.drag)
    }
}

/// One blade element's thrust and in-plane drag at azimuth `psi` with induced velocity `v`.
fn element(annulus: &Annulus, case: &Case<'_>, v: f64, psi: f64) -> (f64, f64) {
    let air = sea_level();
    let (r, omega, vx) = (annulus.radius_m, case.speed_rad_s, case.edgewise_m_s);
    let flap = case.flap;
    let beta = flap.coning_rad
        + flap.longitudinal_rad * libm::cos(psi)
        + flap.lateral_rad * libm::sin(psi);
    let beta_rate = flap.lateral_rad * libm::cos(psi) - flap.longitudinal_rad * libm::sin(psi);
    let tangential = omega * r + vx * libm::sin(psi);
    let normal = case.axial_m_s + v + r * omega * beta_rate + vx * beta * libm::cos(psi);
    let inflow = libm::atan2(normal, tangential);
    let speed_sq = normal * normal + tangential * tangential;
    let reynolds =
        air.density_kg_m3 * speed_sq.sqrt() * annulus.chord_m / air.dynamic_viscosity_pa_s;
    let (lift, drag) = section(case, annulus.twist_rad - inflow, reynolds);
    let q = 0.5 * air.density_kg_m3 * speed_sq * annulus.chord_m * annulus.width_m;
    (
        q * (lift * libm::cos(inflow) - drag * libm::sin(inflow)),
        q * (lift * libm::sin(inflow) + drag * libm::cos(inflow)),
    )
}

fn ring(annulus: &Annulus, case: &Case<'_>, v: f64) -> Ring {
    let mut sums = [0.0; 7];
    for k in 0..AZIMUTHS {
        let psi = 2.0 * PI * f64::from(u32::try_from(k).unwrap_or(0)) / 24.0;
        let (thrust, drag) = element(annulus, case, v, psi);
        let flap = case.flap;
        let beta = flap.coning_rad
            + flap.longitudinal_rad * libm::cos(psi)
            + flap.lateral_rad * libm::sin(psi);
        let terms = [
            thrust,
            drag,
            drag * libm::sin(psi) - thrust * beta * libm::cos(psi),
            drag * libm::cos(psi) + thrust * beta * libm::sin(psi),
            thrust,
            2.0 * thrust * libm::cos(psi),
            2.0 * thrust * libm::sin(psi),
        ];
        for (sum, term) in sums.iter_mut().zip(terms) {
            *sum += term / 24.0;
        }
    }
    sums
}

/// Glauert's momentum thrust of one annulus at `v`, with Prandtl's losses at the mean inflow.
fn glauert(annulus: &Annulus, case: &Case<'_>, v: f64) -> f64 {
    let r = annulus.radius_m;
    let normal = case.axial_m_s + v;
    let sin = libm::sin(libm::atan2(normal, case.speed_rad_s * r)).abs();
    let half_blades = 0.5 * f64::from(BLADES);
    let root_m = 0.15 * RADIUS_M;
    let loss = prandtl(half_blades * (RADIUS_M - r) / (r * sin))
        * prandtl(half_blades * (r - root_m) / (root_m * sin));
    let resultant = (case.edgewise_m_s * case.edgewise_m_s + normal * normal).sqrt();
    4.0 * PI * sea_level().density_kg_m3 * r * annulus.width_m * loss * resultant * v
}

fn residual(annulus: &Annulus, case: &Case<'_>, v: f64) -> f64 {
    let [thrust, ..] = ring(annulus, case, v);
    f64::from(BLADES) * thrust - glauert(annulus, case, v)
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

/// The smallest root above `v = −V/2`: a scan in 1 cm/s steps, then 200 halvings.
fn reference_root(annulus: &Annulus, case: &Case<'_>) -> f64 {
    let mut low = -0.5 * case.axial_m_s;
    // bound: 30 m/s in 1 cm/s steps.
    while low < 30.0 {
        let high = low + 1e-2;
        if residual(annulus, case, low) > 0.0 && residual(annulus, case, high) <= 0.0 {
            return refine(annulus, case, low, high);
        }
        low = high;
    }
    f64::NAN
}

/// The disk's thrust, in-plane drag torque, H-force, side force, and one blade's flap moment
/// harmonics about the hub.
fn reference(blade: &Blade, case: &Case<'_>) -> [f64; 7] {
    let blades = f64::from(BLADES);
    let mut totals = [0.0; 7];
    for annulus in blade.annuli() {
        let [thrust, drag, h_force, side_force, steady, cosine, sine] =
            ring(annulus, case, reference_root(annulus, case));
        let r = annulus.radius_m;
        let terms = [
            blades * thrust,
            blades * drag * r,
            blades * h_force,
            blades * side_force,
            steady * r,
            cosine * r,
            sine * r,
        ];
        for (total, term) in totals.iter_mut().zip(terms) {
            *total += term;
        }
    }
    totals
}

fn close(label: &str, model: f64, reference: f64, scale: f64) {
    assert!(
        (model - reference).abs() <= 1e-9 * scale,
        "{label}: {model} vs {reference}"
    );
}

/// The solver's loads at `edgewise_m_s` and its reference at the solver's flap angles.
fn solve_both(
    hinge: Option<FlapHinge>,
    axial_m_s: f64,
    edgewise_m_s: f64,
) -> Result<(RotorLoads, [f64; 7]), RotorError> {
    let blade = ten_inch()?;
    let polar = linear_polar(&ROWS)?;
    let propeller = hinge.map_or(Propeller::new(blade, polar), |hinge| {
        Propeller::new(blade, polar).with_flap_hinge(hinge)
    });
    let speed_rad_s = 5000.0 * PI / 30.0;
    let wind = RelativeWind {
        axial_m_s,
        edgewise_m_s,
    };
    let loads = propeller.solve_oblique(speed_rad_s, wind, Spin::CounterClockwise, &sea_level())?;
    let case = Case {
        speed_rad_s,
        axial_m_s,
        edgewise_m_s,
        flap: loads.flapping,
        polar: &polar,
    };
    Ok((loads, reference(&blade, &case)))
}

fn compare(label: &str, loads: &RotorLoads, reference: &[f64; 7]) {
    let [thrust, torque, h_force, side_force, ..] = *reference;
    close(label, loads.thrust_n, thrust, thrust);
    close(label, loads.torque_n_m, torque, torque);
    close(label, loads.h_force_n, h_force, thrust);
    close(label, loads.side_force_n, side_force, thrust);
    assert_eq!(loads.validity.axial.unbracketed, 0, "{label}");
}

#[test]
fn rigid_blades_match_an_independent_reference() {
    for (axial_m_s, edgewise_m_s) in [(0.0, 3.0), (2.0, 4.0), (0.0, 12.0), (-1.0, 8.0)] {
        let label = format!("{axial_m_s} m/s axial, {edgewise_m_s} m/s edgewise");
        let (loads, reference) = solve_both(None, axial_m_s, edgewise_m_s).unwrap();
        compare(&label, &loads, &reference);
        assert_eq!(loads.flapping, Flapping::default(), "{label}");
        assert!(
            loads.h_force_n > 0.0,
            "{label}: the H-force opposes the motion"
        );
    }
}

/// The flap equation's residual, Eq. (ROTF-10), with the reference's moments, over the
/// inertial moment `I_b Ω²`.
fn flap_residual(
    hinge: &FlapHinge,
    flap: &Flapping,
    chord_m: f64,
    [steady, cosine, sine]: [f64; 3],
) -> [f64; 3] {
    let radius_sq = RADIUS_M * RADIUS_M;
    let inertia = LOCK_DENSITY_KG_M3 * LOCK_LIFT_SLOPE * chord_m * radius_sq * radius_sq
        / hinge.lock_number();
    let inertial = inertia * (5000.0 * PI / 30.0) * (5000.0 * PI / 30.0);
    let stiffness = hinge.frequency_ratio() * hinge.frequency_ratio();
    [
        stiffness * flap.coning_rad - steady / inertial,
        (stiffness - 1.0) * flap.longitudinal_rad - cosine / inertial,
        (stiffness - 1.0) * flap.lateral_rad - sine / inertial,
    ]
}

#[test]
fn flapping_blades_match_the_reference_and_satisfy_the_flap_equation() {
    for (lock, ratio) in [(3.0, 1.5), (6.0, 1.15)] {
        let hinge = FlapHinge::new(lock, ratio).unwrap();
        let label = format!("Lock number {lock}, frequency ratio {ratio}");
        let (loads, reference) = solve_both(Some(hinge), 1.0, 6.0).unwrap();
        compare(&label, &loads, &reference);
        let flap = loads.flapping;
        assert!(flap.coning_rad > 0.0, "{label}: {flap:?}");
        assert!(
            flap.longitudinal_rad < 0.0,
            "{label}: the disk tilts back, {flap:?}"
        );
        let residual = flap_residual(
            &hinge,
            &flap,
            ten_inch().unwrap().chord_three_quarters_m(),
            [reference[4], reference[5], reference[6]],
        );
        for value in residual {
            assert!(
                value.abs() < 1e-7 * flap.coning_rad,
                "{label}: {residual:?}"
            );
        }
    }
}
