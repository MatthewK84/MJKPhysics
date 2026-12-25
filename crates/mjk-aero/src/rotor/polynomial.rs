//! A propeller's coefficients as polynomials in the advance ratio
//! ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43),
//! [#46](https://github.com/MatthewK84/MJKPhysics/issues/46)), Eqs. (FWP-1) and (FWP-2).

use core::f64::consts::TAU;

use super::RotorError;

/// Past this advance ratio a cubic term grows with the airspeed squared, not cubed, Eq. (FWP-1).
///
/// Cubics are fitted up to about the advance ratio of no thrust, below 1 for a small aircraft's
/// propeller. Far past it, as for a stopped propeller, they mean nothing and would grow without
/// limit; held, the loads of a stopped propeller are finite and grow as drag does.
pub const MAX_CUBIC_ADVANCE_RATIO: f64 = 2.0;

/// Thrust and torque coefficients as cubics in the advance ratio `J = V/(nD)`, the constant term
/// first.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdvancePolynomials {
    /// `C_T = T/(ρn²D⁴)`.
    pub thrust: [f64; 4],
    /// `C_Q = Q/(ρn²D⁵)`.
    pub torque: [f64; 4],
}

/// What a propeller does to the air and its shaft.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PropellerLoads {
    /// Thrust, N; negative when it drags.
    pub thrust_n: f64,
    /// The torque it takes to turn, N·m; negative when the air turns it.
    pub torque_n_m: f64,
    /// The advance ratio, no more than [`MAX_CUBIC_ADVANCE_RATIO`].
    pub advance_ratio: f64,
    /// `C_T` at that advance ratio, for an airframe whose drag depends on it.
    pub thrust_coefficient: f64,
}

/// A propeller given by its polynomials and diameter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdvancePropeller {
    polynomials: AdvancePolynomials,
    diameter_m: f64,
}

/// `J`, held at [`MAX_CUBIC_ADVANCE_RATIO`], which is also its value at rest, Eq. (FWP-1).
fn advance_ratio(airspeed_m_s: f64, tip_step_m_s: f64) -> f64 {
    if airspeed_m_s >= MAX_CUBIC_ADVANCE_RATIO * tip_step_m_s {
        return MAX_CUBIC_ADVANCE_RATIO;
    }
    airspeed_m_s / tip_step_m_s
}

/// `c₀·x² + c₁·x·V + (c₂ + c₃·J)·V²` with `x = nD`: `C(J)·x²` without a division by `x`.
fn scaled(polynomial: [f64; 4], step: f64, airspeed: f64, ratio: f64) -> f64 {
    let [c0, c1, c2, c3] = polynomial;
    c0 * step * step + (c1 * step + (c2 + c3 * ratio) * airspeed) * airspeed
}

impl AdvancePropeller {
    /// A propeller of diameter `diameter_m` with coefficients `polynomials`.
    ///
    /// # Errors
    ///
    /// [`RotorError::Parameter`] if a coefficient is not finite, or the diameter, static thrust
    /// or static torque is not positive.
    pub fn new(polynomials: AdvancePolynomials, diameter_m: f64) -> Result<Self, RotorError> {
        let [static_thrust, ..] = polynomials.thrust;
        let [static_torque, ..] = polynomials.torque;
        for (name, value) in [
            ("the diameter", diameter_m),
            ("the static thrust coefficient", static_thrust),
            ("the static torque coefficient", static_torque),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(RotorError::Parameter { name, value });
            }
        }
        let mut all = polynomials.thrust.into_iter().chain(polynomials.torque);
        if let Some(value) = all.find(|value| !value.is_finite()) {
            let name = "a propeller coefficient";
            return Err(RotorError::Parameter { name, value });
        }
        Ok(Self {
            polynomials,
            diameter_m,
        })
    }

    /// The coefficients.
    #[must_use]
    pub const fn polynomials(&self) -> &AdvancePolynomials {
        &self.polynomials
    }

    /// The diameter, m.
    #[must_use]
    pub const fn diameter_m(&self) -> f64 {
        self.diameter_m
    }

    /// Thrust and torque turning at `speed_rad_s` in air of `density_kg_m3` passed through at
    /// `airspeed_m_s`, Eq. (FWP-2). Neither speed may be negative.
    #[must_use]
    pub fn loads(&self, speed_rad_s: f64, airspeed_m_s: f64, density_kg_m3: f64) -> PropellerLoads {
        let diameter = self.diameter_m;
        let step = speed_rad_s / TAU * diameter;
        let ratio = advance_ratio(airspeed_m_s, step);
        let of = |polynomial| scaled(polynomial, step, airspeed_m_s, ratio);
        let scale = density_kg_m3 * diameter * diameter;
        PropellerLoads {
            thrust_n: scale * of(self.polynomials.thrust),
            torque_n_m: scale * diameter * of(self.polynomials.torque),
            advance_ratio: ratio,
            thrust_coefficient: scaled(self.polynomials.thrust, 1.0, ratio, ratio),
        }
    }
}
