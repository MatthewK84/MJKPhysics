//! Pitt and Peters' dynamic inflow ([#22](https://github.com/MatthewK84/MJKPhysics/issues/22)),
//! Eqs. (ROTF-12) to (ROTF-14).
//!
//! The induced velocity over the disk is `λ = λ₀ + λ₁s (r/R) sin ψ + λ₁c (r/R) cos ψ`, in units
//! of the tip speed `ΩR`, with the azimuth `ψ` from the trailing position. The three states lag
//! the thrust and its two moments through the air's apparent mass. In steady state the uniform
//! part is Glauert's and the cosine part is the skewed wake's fore-and-aft gradient.
//!
//! This is the rate alone, a pure function of the states and the loading; integrating it in the
//! simulation loop, and choosing when to, goes with #23.

use core::f64::consts::PI;

use super::RotorError;

/// The apparent mass of the uniform state, `8/(3π)`, Eq. (ROTF-12).
pub const UNIFORM_MASS: f64 = 8.0 / (3.0 * PI);

/// The apparent mass of each first-harmonic state, `16/(45π)`, Eq. (ROTF-12).
pub const HARMONIC_MASS: f64 = 16.0 / (45.0 * PI);

/// The skewed wake's fore-and-aft gradient factor, `15π/64`, Eq. (ROTF-13).
const GRADIENT: f64 = 15.0 * PI / 64.0;

/// The three inflow states, Eq. (ROTF-12), in units of the tip speed, positive down through
/// the disk; or their rates per radian of rotor rotation.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct InflowStates {
    /// The uniform induced inflow `λ₀`.
    pub uniform: f64,
    /// The sine harmonic `λ₁s`, at the tip: positive with more inflow on the advancing side.
    pub sine: f64,
    /// The cosine harmonic `λ₁c`, at the tip: positive with more inflow at the trailing edge.
    pub cosine: f64,
}

/// What drives the inflow, Eq. (ROTF-12): the flight condition and the disk's loading as
/// coefficients over `ρπR²(ΩR)²`, the moments over a further `R`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct InflowLoading {
    /// The advance ratio `μ = V_x/ΩR`, not negative.
    pub advance_ratio: f64,
    /// The climb inflow `λ_c = V_z/ΩR`, positive in climb.
    pub climb_ratio: f64,
    /// The thrust coefficient `C_T`.
    pub thrust_coefficient: f64,
    /// The thrust's moment weighted by `sin ψ`: positive with more thrust on the advancing side.
    pub sine_moment_coefficient: f64,
    /// The thrust's moment weighted by `cos ψ`: positive with more thrust at the trailing edge.
    pub cosine_moment_coefficient: f64,
}

/// The rate of each inflow state per radian of rotor rotation, `dλ/d(Ωt)`, Eq. (ROTF-12).
///
/// # Errors
///
/// A [`RotorError`] if the advance ratio is negative or any input is not finite, or the total
/// inflow `λ_c + λ₀` or the mass-flow parameter of Eq. (ROTF-14) is not positive: the model
/// needs the air to pass down through the disk.
pub fn inflow_rate(
    states: &InflowStates,
    loading: &InflowLoading,
) -> Result<InflowStates, RotorError> {
    let mu = loading.advance_ratio;
    if !(mu.is_finite() && mu >= 0.0) {
        return Err(RotorError::Range {
            name: "the advance ratio",
            range: "finite and not negative",
            value: mu,
        });
    }
    let total = loading.climb_ratio + states.uniform;
    if !(total.is_finite() && total > 0.0) {
        return Err(RotorError::Range {
            name: "the total inflow ratio",
            range: "positive and finite, the air passing down through the disk",
            value: total,
        });
    }
    let resultant = (mu * mu + total * total).sqrt();
    let mass_flow = (mu * mu + total * states.uniform + total * total) / resultant;
    if !(mass_flow > 0.0 && states.sine.is_finite() && states.cosine.is_finite()) {
        return Err(RotorError::Parameter {
            name: "the mass-flow parameter",
            value: mass_flow,
        });
    }
    let forcing = [
        loading.thrust_coefficient,
        loading.sine_moment_coefficient,
        loading.cosine_moment_coefficient,
    ];
    if let Some(value) = forcing.into_iter().find(|value| !value.is_finite()) {
        return Err(RotorError::Range {
            name: "each loading coefficient",
            range: "finite",
            value,
        });
    }
    let restoring = restoring(states, mu / (resultant + total), total / resultant);
    Ok(InflowStates {
        uniform: (loading.thrust_coefficient - resultant * restoring.uniform) / UNIFORM_MASS,
        sine: (loading.sine_moment_coefficient - mass_flow * restoring.sine) / HARMONIC_MASS,
        cosine: (loading.cosine_moment_coefficient - mass_flow * restoring.cosine) / HARMONIC_MASS,
    })
}

/// The static gain matrix's inverse applied to the states, `L̂⁻¹ λ`, Eq. (ROTF-13), with the
/// wake skew `χ` given by `tan(χ/2)` and `cos χ`.
fn restoring(states: &InflowStates, half_skew_tan: f64, skew_cos: f64) -> InflowStates {
    let coupling = GRADIENT * half_skew_tan;
    let cosine_gain = 4.0 * skew_cos / (1.0 + skew_cos);
    let det = 0.5 * cosine_gain + coupling * coupling;
    InflowStates {
        uniform: (cosine_gain * states.uniform + coupling * states.cosine) / det,
        sine: states.sine * (1.0 + skew_cos) / 4.0,
        cosine: (0.5 * states.cosine - coupling * states.uniform) / det,
    }
}
