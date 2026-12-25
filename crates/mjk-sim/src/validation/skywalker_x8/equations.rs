//! The coefficients of both papers written out from their equations and tables, apart from the
//! airframe files, and compared with the engine's on a grid of flight points.

use libm::{cos, sin};
use mjk_aero::fixed_wing::{Deflections, FixedWingAero, FlightPoint};
use mjk_math::{Body, Vec3};

use super::{COEFFICIENT_LIMIT, SkywalkerError};
use crate::config::Airframe;

/// The names of the coefficients compared.
pub const COEFFICIENTS: [&str; 6] = ["C_L", "C_D", "C_Y", "C_l", "C_m", "C_n"];

/// The airspeed of every point, m/s.
const AIRSPEED_M_S: f64 = 18.0;

/// The angles of attack, degrees, in order.
pub const ALPHAS_DEG: [f64; 5] = [-4.0, 0.0, 4.0, 8.0, 12.0];

/// The sideslips, degrees, in order.
pub const BETAS_DEG: [f64; 5] = [-10.0, -3.0, 0.0, 4.0, 10.0];

/// Rates, rad/s, with elevator, aileron, degrees, and the propeller's thrust coefficient. Each rate and
/// deflection takes both signs.
pub const REST: [[f64; 6]; 5] = [
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [1.2, 0.0, 0.0, -10.0, 4.0, 0.03],
    [0.0, 0.8, 0.0, 6.0, -12.0, 0.06],
    [0.0, 0.0, -0.9, 15.0, 0.0, 0.09],
    [-0.7, -0.5, 0.6, 3.0, 9.0, 0.12],
];

/// A flight point as the papers' equations read it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Inputs {
    alpha: f64,
    beta: f64,
    /// The rates over `2V`, 1/m: a paper multiplies them by its span or chord.
    p: f64,
    q: f64,
    r: f64,
    elevator: f64,
    aileron: f64,
    thrust: f64,
}

/// The coefficients of 2025: equations 17 and 18 with Table 8, `b` = 2.10 m and `c` = 0.36 m.
pub(super) fn flown(x: &Inputs) -> [f64; 6] {
    let (p, q, r) = (2.10 * x.p, 0.36 * x.q, 2.10 * x.r);
    let lift = -0.077 + 2.573 * x.alpha + 17.119 * q + 1.369 * x.elevator;
    [
        lift,
        0.058 + 0.480 * q - 0.217 * x.thrust - 0.034 * lift + 0.225 * lift * lift,
        0.011 - 0.285 * x.beta - 0.270 * p + 0.108 * r + 0.097 * x.aileron,
        0.007 - 0.108 * x.beta - 0.313 * p + 0.037 * r + 0.102 * x.aileron,
        0.027 - 0.274 * x.alpha - 1.608 * q - 0.276 * x.elevator,
        -6.3e-4 + 0.022 * x.beta - 0.009 * p - 0.050 * r - 0.007 * x.aileron,
    ]
}

/// The coefficients of 2018: equations 4 to 6 with Table V, `b` = 2.1 m and `c` = 0.357 m.
pub(super) fn measured(x: &Inputs) -> [f64; 6] {
    let (p, q, r) = (2.1 * x.p, 0.357 * x.q, 2.1 * x.r);
    let (alpha, beta) = (x.alpha, x.beta);
    [
        0.0867 + 4.02 * alpha + 3.87 * q + 0.278 * x.elevator,
        0.0197 + 0.0791 * alpha + 1.06 * alpha * alpha - 0.00584 * beta
            + 0.148 * beta * beta
            + 0.0633 * x.elevator * x.elevator,
        0.00316 - 0.224 * beta - 0.137 * p + 0.0839 * r + 0.0433 * x.aileron,
        0.00413 - 0.0849 * beta - 0.404 * p + 0.0555 * r + 0.12 * x.aileron,
        0.0302 - 0.126 * alpha - 1.3 * q - 0.206 * x.elevator,
        -0.000_471 + 0.0283 * beta + 0.00437 * p - 0.012 * r - 0.00339 * x.aileron,
    ]
}

/// The engine's coefficients of one file against its paper's equations.
#[derive(Clone, Debug, PartialEq)]
pub struct CoefficientCheck {
    /// The paper.
    pub paper: &'static str,
    /// How many flight points were compared.
    pub points: usize,
    /// The largest difference of each coefficient, in the order of [`COEFFICIENTS`].
    pub largest: [f64; 6],
}

impl CoefficientCheck {
    /// True if every difference is rounding.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.largest.iter().all(|gap| *gap <= COEFFICIENT_LIMIT)
    }
}

/// Every point of the grid, as the papers and as the engine read it.
fn grid() -> impl Iterator<Item = (Inputs, FlightPoint)> {
    let angles = ALPHAS_DEG
        .into_iter()
        .flat_map(|alpha| BETAS_DEG.into_iter().map(move |beta| (alpha, beta)));
    angles.flat_map(|angles_deg| REST.into_iter().map(move |rest| point(angles_deg, rest)))
}

/// The point at these angles, with these rates, deflections and thrust.
fn point((alpha_deg, beta_deg): (f64, f64), rest: [f64; 6]) -> (Inputs, FlightPoint) {
    let (alpha, beta) = (alpha_deg.to_radians(), beta_deg.to_radians());
    let [p, q, r, elevator_deg, aileron_deg, thrust] = rest;
    let (elevator, aileron) = (elevator_deg.to_radians(), aileron_deg.to_radians());
    let inputs = Inputs {
        alpha,
        beta,
        p: p / (2.0 * AIRSPEED_M_S),
        q: q / (2.0 * AIRSPEED_M_S),
        r: r / (2.0 * AIRSPEED_M_S),
        elevator,
        aileron,
        thrust,
    };
    let direction: Vec3<Body> =
        Vec3::new(cos(alpha) * cos(beta), sin(beta), sin(alpha) * cos(beta));
    let engine = FlightPoint {
        air_velocity_b: direction * AIRSPEED_M_S,
        rates_b: Vec3::new(p, q, r),
        deflections: Deflections {
            elevator_rad: elevator,
            aileron_rad: aileron,
            rudder_rad: 0.0,
        },
        thrust_coefficient: thrust,
        density_kg_m3: 1.2,
    };
    (inputs, engine)
}

/// The coefficients of `airframe` against `paper`'s equations at every point.
pub(super) fn check(
    paper: &'static str,
    airframe: &Airframe,
    equations: impl Fn(&Inputs) -> [f64; 6],
) -> Result<CoefficientCheck, SkywalkerError> {
    let wing = airframe.fixed_wing.as_ref();
    let aero = wing.and_then(|wing| FixedWingAero::new(wing.reference, wing.coefficients).ok());
    let aero = aero.ok_or(SkywalkerError::Missing("aerodynamic model in the file"))?;
    let mut found = CoefficientCheck {
        paper,
        points: 0,
        largest: [0.0; 6],
    };
    for (inputs, engine) in grid() {
        let totals = aero.loads(&engine).totals;
        let ours = [
            totals.lift,
            totals.drag,
            totals.side_force,
            totals.roll,
            totals.pitch,
            totals.yaw,
        ];
        let theirs = equations(&inputs);
        for (most, (one, other)) in found.largest.iter_mut().zip(ours.iter().zip(theirs)) {
            *most = most.max((one - other).abs());
        }
        found.points += 1;
    }
    Ok(found)
}
