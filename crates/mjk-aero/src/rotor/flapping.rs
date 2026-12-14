//! First-harmonic blade flapping ([#22](https://github.com/MatthewK84/MJKPhysics/issues/22)),
//! Eqs. (ROTF-8) to (ROTF-11).
//!
//! A propeller's blades have no hinge, but they bend. Each is modeled as a rigid blade on an
//! equivalent spring hinge at the hub, set by two numbers: its Lock number, the ratio of
//! aerodynamic to inertial flap moments, and its rotating flap frequency over the rotor speed.
//! The quasi-steady motion is the first harmonic, `β = β₀ + β₁c cos ψ + β₁s sin ψ`, which
//! harmonic balance of the flap equation fixes.

use core::f64::consts::PI;

use super::RotorError;
use super::blade::Blade;

/// The air density at which Lock numbers are quoted: sea level in the standard atmosphere,
/// kg/m³, Eq. (ROTF-9).
pub const LOCK_DENSITY_KG_M3: f64 = 1.225;

/// The lift slope at which Lock numbers are quoted, per radian, Eq. (ROTF-9).
pub const LOCK_LIFT_SLOPE: f64 = 2.0 * PI;

/// Newton steps on the three flap angles, each with the inflow held, Eq. (ROTF-10).
pub(super) const NEWTON_STEPS: u32 = 6;

/// The flap-angle change of each finite-difference step of the Jacobian, rad.
const DIFFERENCE_RAD: f64 = 1e-6;

/// An equivalent spring hinge at the hub, Eqs. (ROTF-8) and (ROTF-9).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlapHinge {
    lock_number: f64,
    frequency_ratio: f64,
}

/// The three first-harmonic flap angles, Eq. (ROTF-8), positive with the blade up.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Flapping {
    /// The coning angle `β₀`, rad.
    pub coning_rad: f64,
    /// The longitudinal flap `β₁c`, rad: the blade up at the trailing azimuth when positive.
    pub longitudinal_rad: f64,
    /// The lateral flap `β₁s`, rad: the blade up on the advancing side when positive.
    pub lateral_rad: f64,
}

impl FlapHinge {
    /// A hinge with Lock number `lock_number` and rotating flap frequency `frequency_ratio`
    /// times the rotor speed.
    ///
    /// # Errors
    ///
    /// A [`RotorError`] if the Lock number is not positive and finite, or the frequency ratio
    /// is below 1 (a hinge spring cannot be negative) or not finite.
    pub fn new(lock_number: f64, frequency_ratio: f64) -> Result<Self, RotorError> {
        if !(lock_number.is_finite() && lock_number > 0.0) {
            return Err(RotorError::Parameter {
                name: "the Lock number",
                value: lock_number,
            });
        }
        if !(frequency_ratio.is_finite() && frequency_ratio >= 1.0) {
            return Err(RotorError::Range {
                name: "the flap frequency ratio",
                range: "finite and at least 1",
                value: frequency_ratio,
            });
        }
        Ok(Self {
            lock_number,
            frequency_ratio,
        })
    }

    /// The Lock number.
    #[must_use]
    pub const fn lock_number(&self) -> f64 {
        self.lock_number
    }

    /// The rotating flap frequency over the rotor speed.
    #[must_use]
    pub const fn frequency_ratio(&self) -> f64 {
        self.frequency_ratio
    }

    /// One blade's flap inertia about the hub, kg·m², from the Lock number, Eq. (ROTF-9).
    #[must_use]
    pub fn inertia_kg_m2(&self, blade: &Blade) -> f64 {
        let radius_m = blade.radius_m();
        let radius_sq = radius_m * radius_m;
        LOCK_DENSITY_KG_M3
            * LOCK_LIFT_SLOPE
            * blade.chord_three_quarters_m()
            * radius_sq
            * radius_sq
            / self.lock_number
    }

    /// The flap equation's residual for one blade, Eq. (ROTF-10): `moments` are the first
    /// three harmonics of its aerodynamic flap moment, N·m, and `inertial_n_m` its flap inertia
    /// times the rotor speed squared.
    pub(super) fn residual(
        &self,
        flap: &Flapping,
        moments: [f64; 3],
        inertial_n_m: f64,
    ) -> [f64; 3] {
        let stiffness = self.frequency_ratio * self.frequency_ratio;
        let [steady, cosine, sine] = moments;
        [
            stiffness * flap.coning_rad - steady / inertial_n_m,
            (stiffness - 1.0) * flap.longitudinal_rad - cosine / inertial_n_m,
            (stiffness - 1.0) * flap.lateral_rad - sine / inertial_n_m,
        ]
    }
}

impl Flapping {
    /// The flap angle at the azimuth whose sine and cosine are given, rad.
    pub(super) fn angle(&self, sin: f64, cos: f64) -> f64 {
        self.coning_rad + self.longitudinal_rad * cos + self.lateral_rad * sin
    }

    /// The flap angle's rate per radian of azimuth, `dβ/dψ`.
    pub(super) fn slope(&self, sin: f64, cos: f64) -> f64 {
        self.lateral_rad * cos - self.longitudinal_rad * sin
    }

    fn as_array(self) -> [f64; 3] {
        [self.coning_rad, self.longitudinal_rad, self.lateral_rad]
    }

    fn from_array([coning_rad, longitudinal_rad, lateral_rad]: [f64; 3]) -> Self {
        Self {
            coning_rad,
            longitudinal_rad,
            lateral_rad,
        }
    }
}

/// The flap angles that zero `residual`, by [`NEWTON_STEPS`] Newton steps from `start`, with a
/// forward-difference Jacobian. A singular Jacobian stops the steps where they are.
pub(super) fn newton(start: Flapping, residual: &impl Fn(&Flapping) -> [f64; 3]) -> Flapping {
    let mut flap = start;
    // bound: NEWTON_STEPS passes.
    for _ in 0..NEWTON_STEPS {
        let at = residual(&flap);
        let columns = [0, 1, 2].map(|axis| {
            let mut moved = flap.as_array();
            if let Some(angle) = moved.get_mut(axis) {
                *angle += DIFFERENCE_RAD;
            }
            let shifted = residual(&Flapping::from_array(moved));
            [0, 1, 2].map(|row| (get(shifted, row) - get(at, row)) / DIFFERENCE_RAD)
        });
        let Some(step) = solve(columns, at) else {
            return flap;
        };
        let current = flap.as_array();
        flap = Flapping::from_array([0, 1, 2].map(|axis| get(current, axis) - get(step, axis)));
    }
    flap
}

fn get(values: [f64; 3], index: usize) -> f64 {
    values.get(index).copied().unwrap_or(f64::NAN)
}

/// `x` with `J x = b`, for `J` given by its `columns`, by Cramer's rule; `None` if `J` is
/// singular or the result is not finite.
fn solve(columns: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let [first, second, third] = columns;
    let det = determinant(first, second, third);
    let x = [
        determinant(b, second, third) / det,
        determinant(first, b, third) / det,
        determinant(first, second, b) / det,
    ];
    x.iter().all(|value| value.is_finite()).then_some(x)
}

/// The determinant of the matrix with columns `a`, `b` and `c`.
fn determinant(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    let [a0, a1, a2] = a;
    let [b0, b1, b2] = b;
    let [c0, c1, c2] = c;
    a0 * (b1 * c2 - b2 * c1) - b0 * (a1 * c2 - a2 * c1) + c0 * (a1 * b2 - a2 * b1)
}

#[cfg(test)]
mod tests {
    use super::{Flapping, NEWTON_STEPS, determinant, newton, solve};

    /// A full matrix, by columns, with determinant −81; `J x = b` at `x = (1, −2, 3)`.
    const COLUMNS: [[f64; 3]; 3] = [[2.0, 1.0, 4.0], [-1.0, 3.0, 1.0], [5.0, 2.0, -2.0]];

    #[test]
    fn cramer_solves_a_full_system() {
        let [a, b, c] = COLUMNS;
        assert!(
            (determinant(a, b, c) + 81.0).abs() < 1e-12,
            "{}",
            determinant(a, b, c)
        );
        let rhs = [
            2.0 * 1.0 - 1.0 * -2.0 + 5.0 * 3.0,
            1.0 + 3.0 * -2.0 + 2.0 * 3.0,
            4.0 - 2.0 - 6.0,
        ];
        let x = solve(COLUMNS, rhs).unwrap();
        for (found, wanted) in x.into_iter().zip([1.0, -2.0, 3.0]) {
            assert!((found - wanted).abs() < 1e-12, "{x:?}");
        }
        assert!(solve([a, a, c], rhs).is_none(), "a singular matrix");
    }

    /// On a linear residual Newton's first step lands on the root, whatever the coupling.
    #[test]
    fn newton_solves_a_coupled_linear_residual() {
        assert_eq!(NEWTON_STEPS, 6);
        let residual = |flap: &Flapping| {
            let [x, y, z] = flap.as_array();
            [
                2.0 * x - y + 5.0 * z - 19.0,
                x + 3.0 * y + 2.0 * z - 1.0,
                4.0 * x + y - 2.0 * z + 4.0,
            ]
        };
        let flap = newton(Flapping::default(), &residual);
        let found = flap.as_array();
        for (value, wanted) in found.into_iter().zip([1.0, -2.0, 3.0]) {
            assert!((value - wanted).abs() < 1e-8, "{found:?}");
        }
    }
}
