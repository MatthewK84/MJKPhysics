//! Pitt and Peters' dynamic inflow ([#22](https://github.com/MatthewK84/MJKPhysics/issues/22)),
//! Eqs. (ROTF-12) to (ROTF-14).
//!
//! The induced velocity over the disk is `λ = λ₀ + λ₁s (r/R) sin ψ + λ₁c (r/R) cos ψ`, in units
//! of the tip speed `ΩR`, with the azimuth `ψ` from the trailing position. The three states lag
//! the thrust and its two moments through the air's apparent mass. In steady state the uniform
//! part is Glauert's and the cosine part is the skewed wake's fore-and-aft gradient.
//!
//! [`inflow_rate`] is the model as published, in units of the tip speed and radians of rotation.
//! In velocities the rotor speed cancels out, Eq. (ROTF-15): [`InducedFlow`] is what the air
//! does, whatever the rotor does next, and [`Propeller::solve_with_inflow`] gives its rate.
//!
//! [`Propeller::solve_with_inflow`]: super::Propeller::solve_with_inflow

use core::f64::consts::PI;
use core::ops::{Add, Mul};

use mjk_dynamics::Coordinates;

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
    let wake = Wake {
        resultant,
        mass_flow,
        half_skew_tan: mu / (resultant + total),
        skew_cos: total / resultant,
    };
    Ok(rates(states, forcing, &wake))
}

/// The flow that carries the wake away, Eq. (ROTF-14): the mass-flow parameters `V_T` and `V_m`,
/// in the units of the states, and the skew `χ` as `tan(χ/2)` and `cos χ`.
struct Wake {
    resultant: f64,
    mass_flow: f64,
    half_skew_tan: f64,
    skew_cos: f64,
}

/// `M⁻¹(C − L⁻¹λ)`, Eq. (ROTF-12).
fn rates(states: &InflowStates, [thrust, sine, cosine]: [f64; 3], wake: &Wake) -> InflowStates {
    let restoring = restoring(states, wake.half_skew_tan, wake.skew_cos);
    InflowStates {
        uniform: (thrust - wake.resultant * restoring.uniform) / UNIFORM_MASS,
        sine: (sine - wake.mass_flow * restoring.sine) / HARMONIC_MASS,
        cosine: (cosine - wake.mass_flow * restoring.cosine) / HARMONIC_MASS,
    }
}

/// The air's induced velocity over a disk, m/s, positive down through it: the states of
/// Eq. (ROTF-12) times the tip speed, Eq. (ROTF-15); or their rates, m/s².
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct InducedFlow {
    /// The uniform part.
    pub uniform_m_s: f64,
    /// The sine harmonic at the tip: positive with more inflow on the advancing side.
    pub sine_m_s: f64,
    /// The cosine harmonic at the tip: positive with more inflow at the trailing edge.
    pub cosine_m_s: f64,
}

impl InducedFlow {
    /// The same `uniform_m_s` over the whole disk.
    #[must_use]
    pub const fn even(uniform_m_s: f64) -> Self {
        Self {
            uniform_m_s,
            sine_m_s: 0.0,
            cosine_m_s: 0.0,
        }
    }

    /// At the azimuth whose sine and cosine are given, m/s, of an annulus whose own harmonics
    /// these are.
    pub(super) fn at(&self, sin: f64, cos: f64) -> f64 {
        self.uniform_m_s + self.sine_m_s * sin + self.cosine_m_s * cos
    }
}

impl Add for InducedFlow {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            uniform_m_s: self.uniform_m_s + rhs.uniform_m_s,
            sine_m_s: self.sine_m_s + rhs.sine_m_s,
            cosine_m_s: self.cosine_m_s + rhs.cosine_m_s,
        }
    }
}

impl Mul<f64> for InducedFlow {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self {
            uniform_m_s: self.uniform_m_s * rhs,
            sine_m_s: self.sine_m_s * rhs,
            cosine_m_s: self.cosine_m_s * rhs,
        }
    }
}

/// First-order states, so all velocity-like.
impl Coordinates for InducedFlow {
    fn positions(self) -> Self {
        Self::default()
    }

    fn velocities(self) -> Self {
        self
    }

    fn project(self) -> Self {
        self
    }
}

/// What drives the induced flow of one disk, Eq. (ROTF-15).
pub(super) struct Drive {
    /// The hub's speed along its axis, m/s, positive in climb.
    pub(super) axial_m_s: f64,
    /// The hub's speed in the disk plane, m/s, not negative.
    pub(super) edgewise_m_s: f64,
    /// The disk's radius, m.
    pub(super) radius_m: f64,
    /// `T/(ρπR²)`, and the thrust's moments weighted by `sin ψ` and `cos ψ` over `ρπR³`, m²/s².
    pub(super) forcing: [f64; 3],
    /// The least flow down through the disk, m/s, Eq. (ROTF-17).
    pub(super) least_m_s: f64,
}

/// The rate of `flow`, m/s², Eq. (ROTF-15), and whether the wake's flow was held,
/// Eq. (ROTF-17).
pub(super) fn induced_rate(flow: &InducedFlow, drive: &Drive) -> (InducedFlow, bool) {
    let passing = drive.axial_m_s + flow.uniform_m_s;
    let through = passing.max(drive.least_m_s);
    let held = !(passing >= drive.least_m_s && flow.uniform_m_s >= 0.0);
    let resultant = libm::hypot(drive.edgewise_m_s, through);
    let wake = Wake {
        resultant,
        mass_flow: resultant + through * flow.uniform_m_s.max(0.0) / resultant,
        half_skew_tan: drive.edgewise_m_s / (resultant + through),
        skew_cos: through / resultant,
    };
    let states = InflowStates {
        uniform: flow.uniform_m_s,
        sine: flow.sine_m_s,
        cosine: flow.cosine_m_s,
    };
    let rate = rates(&states, drive.forcing, &wake);
    let per_radius = 1.0 / drive.radius_m;
    let rate = InducedFlow {
        uniform_m_s: rate.uniform * per_radius,
        sine_m_s: rate.sine * per_radius,
        cosine_m_s: rate.cosine * per_radius,
    };
    (rate, held)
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

#[cfg(test)]
mod tests {
    use super::{Drive, InducedFlow, InflowLoading, InflowStates, induced_rate, inflow_rate};

    const TIP_M_S: f64 = 55.0;
    const RADIUS_M: f64 = 0.127;

    fn drive(axial_m_s: f64, edgewise_m_s: f64) -> Drive {
        Drive {
            axial_m_s,
            edgewise_m_s,
            radius_m: RADIUS_M,
            forcing: [44.0, 3.0, -2.0],
            least_m_s: 0.5,
        }
    }

    /// The published model's rate, Eq. (ROTF-12), in m/s² by Eq. (ROTF-15).
    fn published(flow: &InducedFlow, drive: &Drive) -> [f64; 3] {
        let [thrust, sine, cosine] = drive.forcing;
        let states = InflowStates {
            uniform: flow.uniform_m_s / TIP_M_S,
            sine: flow.sine_m_s / TIP_M_S,
            cosine: flow.cosine_m_s / TIP_M_S,
        };
        let loading = InflowLoading {
            advance_ratio: drive.edgewise_m_s / TIP_M_S,
            climb_ratio: drive.axial_m_s / TIP_M_S,
            thrust_coefficient: thrust / (TIP_M_S * TIP_M_S),
            sine_moment_coefficient: sine / (TIP_M_S * TIP_M_S),
            cosine_moment_coefficient: cosine / (TIP_M_S * TIP_M_S),
        };
        let rate = inflow_rate(&states, &loading).unwrap();
        let speed_rad_s = TIP_M_S / RADIUS_M;
        [rate.uniform, rate.sine, rate.cosine].map(|rate| rate * speed_rad_s * TIP_M_S)
    }

    fn assert_close(found: InducedFlow, expected: [f64; 3]) {
        let found = [found.uniform_m_s, found.sine_m_s, found.cosine_m_s];
        for (value, wanted) in found.into_iter().zip(expected) {
            let error = (value - wanted).abs();
            assert!(
                error < 1e-10 * (1.0 + wanted.abs()),
                "{found:?} {expected:?}"
            );
        }
    }

    const FLOW: InducedFlow = InducedFlow {
        uniform_m_s: 4.0,
        sine_m_s: 0.7,
        cosine_m_s: 1.3,
    };

    /// The rotor speed cancels out: any tip speed gives the same rate in velocities.
    #[test]
    fn the_rate_in_velocities_is_the_published_one() {
        for (axial_m_s, edgewise_m_s) in [(0.0, 0.0), (3.0, 0.0), (-2.0, 8.0), (1.0, 12.0)] {
            let drive = drive(axial_m_s, edgewise_m_s);
            let (rate, held) = induced_rate(&FLOW, &drive);
            assert!(!held);
            assert_close(rate, published(&FLOW, &drive));
        }
    }

    /// With the air passing upward, the rate is that of the least flow downward.
    #[test]
    fn an_upward_flow_is_held_at_the_least_downward() {
        let (rate, held) = induced_rate(&FLOW, &drive(-9.0, 6.0));
        assert!(held);
        assert_close(rate, published(&FLOW, &drive(0.5 - 4.0, 6.0)));
        // Exactly the least flow is not held, and a little less is.
        assert!(!induced_rate(&FLOW, &drive(-3.5, 6.0)).1);
        assert!(induced_rate(&FLOW, &drive(-3.501, 6.0)).1);
    }

    /// An upward induced flow, a braking rotor's, does not count toward the wake's mass flow:
    /// `V_m = V_T`, and in climb each harmonic decays at `V_T/2` over its apparent mass.
    #[test]
    fn an_upward_induced_flow_leaves_the_mass_flow_to_the_climb() {
        let flow = InducedFlow {
            uniform_m_s: -1.0,
            ..FLOW
        };
        let (rate, held) = induced_rate(&flow, &drive(9.0, 0.0));
        assert!(held);
        let mass = super::HARMONIC_MASS * RADIUS_M;
        let expected = [
            (44.0 + 2.0 * 8.0) / (super::UNIFORM_MASS * RADIUS_M),
            (3.0 - 0.5 * 8.0 * 0.7) / mass,
            (-2.0 - 0.5 * 8.0 * 1.3) / mass,
        ];
        assert_close(rate, expected);
        let none = InducedFlow::default();
        assert!(!induced_rate(&none, &drive(9.0, 0.0)).1);
    }

    #[test]
    fn a_flow_that_is_not_a_number_is_held_and_stays_so() {
        let lost = InducedFlow::even(f64::NAN);
        let (rate, held) = induced_rate(&lost, &drive(0.0, 5.0));
        assert!(held && rate.uniform_m_s.is_nan());
    }
}
