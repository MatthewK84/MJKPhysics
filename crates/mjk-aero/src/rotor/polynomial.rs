//! A propeller's coefficients as polynomials in the advance ratio
//! ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)).

/// Thrust and torque coefficients as cubics in the advance ratio `J = V/(nD)`, the constant term
/// first.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdvancePolynomials {
    /// `C_T = T/(ρn²D⁴)`.
    pub thrust: [f64; 4],
    /// `C_Q = Q/(ρn²D⁵)`.
    pub torque: [f64; 4],
}
