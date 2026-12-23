//! Blade element momentum theory in axial flow
//! ([#21](https://github.com/MatthewK84/MJKPhysics/issues/21)), Eqs. (BEMT-1) to (BEMT-16).
//!
//! On each annulus the thrust of the blade elements, from their lift and drag, must equal the
//! thrust that annular momentum theory gives for the same induced velocity. That one equation in
//! the induced velocity is solved by bisection over a bracket, a fixed number of halvings, so the
//! work per solve and its result are the same on every platform. Swirl in the wake is neglected.

use core::f64::consts::PI;

use mjk_env::Air;

use super::RotorError;
use super::airfoil::Polar;
use super::blade::{Annulus, Blade};
use super::flapping::FlapHinge;

/// Halvings of each annulus's bracket, Eq. (BEMT-14): they narrow the widest bracket of a
/// subsonic blade, under 4·10⁴ m/s, to under 4·10⁻¹⁴ m/s.
pub const BISECTION_STEPS: u32 = 60;

/// The tip Mach number above which compressibility, neglected here, is flagged.
pub const TIP_MACH_LIMIT: f64 = 0.3;

/// The smallest |sin φ| used in Prandtl's losses, which hold `F = 1` as the inflow vanishes.
const MIN_SIN_INFLOW: f64 = 1e-9;

/// `tan φ` at the top of the bracket, an inflow angle of 89.4°, Eq. (BEMT-14).
const MAX_INFLOW_SLOPE: f64 = 100.0;

/// Where the model's assumptions do not hold for one solve. Results are still returned.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Validity {
    /// Descent within the vortex-ring band, −2 ≤ `V/v_h` < 0, where momentum theory does not
    /// hold, Eq. (BEMT-16).
    pub vortex_ring_state: bool,
    /// The tip Mach number is above [`TIP_MACH_LIMIT`].
    pub tip_mach_above_limit: bool,
    /// Annuli whose Reynolds number was outside the polar's rows.
    pub reynolds_out_of_range: u32,
    /// Annuli whose residual did not change sign over the bracket, so the end nearer a root was
    /// used, Eq. (BEMT-14).
    pub unbracketed: u32,
}

impl Validity {
    /// True if no assumption was broken.
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        !self.vortex_ring_state
            && !self.tip_mach_above_limit
            && self.reynolds_out_of_range == 0
            && self.unbracketed == 0
    }
}

/// A propeller's performance at one operating point, Eqs. (BEMT-15) and (BEMT-16).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Performance {
    /// Thrust along the axis, N; negative when the propeller brakes.
    pub thrust_n: f64,
    /// Torque the shaft must supply, N·m.
    pub torque_n_m: f64,
    /// Shaft power, W.
    pub power_w: f64,
    /// Thrust coefficient `T/(ρn²D⁴)`.
    pub thrust_coefficient: f64,
    /// Power coefficient `P/(ρn³D⁵)`.
    pub power_coefficient: f64,
    /// Advance ratio `V/(nD)`.
    pub advance_ratio: f64,
    /// Figure of merit, in hover with positive thrust and power only.
    pub figure_of_merit: Option<f64>,
    /// What the model's assumptions say about this point.
    pub validity: Validity,
}

/// A propeller: its blades and their airfoil.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Propeller {
    pub(super) blade: Blade,
    pub(super) polar: Polar,
    pub(super) hinge: Option<FlapHinge>,
}

/// The flow at one solve: what every annulus shares.
#[derive(Clone, Copy, Debug)]
pub(super) struct Flow {
    pub(super) speed_rad_s: f64,
    pub(super) axial_m_s: f64,
    pub(super) density_kg_m3: f64,
    pub(super) viscosity_pa_s: f64,
}

/// One annulus's loads, and what it flagged.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Loads {
    pub(super) thrust_n: f64,
    pub(super) torque_n_m: f64,
    pub(super) reynolds_out_of_range: bool,
}

impl Propeller {
    /// A propeller of `blade` with airfoil `polar` at every station.
    #[must_use]
    pub const fn new(blade: Blade, polar: Polar) -> Self {
        Self {
            blade,
            polar,
            hinge: None,
        }
    }

    /// The same propeller with blades that flap about an equivalent spring hinge, Eqs. (ROTF-8)
    /// to (ROTF-11); without one the blades are rigid.
    #[must_use]
    pub const fn with_flap_hinge(self, hinge: FlapHinge) -> Self {
        Self {
            hinge: Some(hinge),
            ..self
        }
    }

    /// The flap hinge, if the blades flap.
    #[must_use]
    pub const fn flap_hinge(&self) -> Option<FlapHinge> {
        self.hinge
    }

    /// The blades.
    #[must_use]
    pub const fn blade(&self) -> &Blade {
        &self.blade
    }

    /// The blades' airfoil.
    #[must_use]
    pub const fn polar(&self) -> &Polar {
        &self.polar
    }

    /// Performance turning at `speed_rad_s` with the air arriving along the axis at
    /// `axial_m_s` (positive in climb, against the thrust), in `air`.
    ///
    /// # Errors
    ///
    /// A [`RotorError`] if the speed is not positive and finite, or the axial velocity is not
    /// finite. A stopped rotor is outside the model.
    pub fn solve(
        &self,
        speed_rad_s: f64,
        axial_m_s: f64,
        air: &Air,
    ) -> Result<Performance, RotorError> {
        if !(speed_rad_s.is_finite() && speed_rad_s > 0.0) {
            return Err(RotorError::Parameter {
                name: "the rotor speed",
                value: speed_rad_s,
            });
        }
        if !axial_m_s.is_finite() {
            return Err(RotorError::Parameter {
                name: "the axial velocity",
                value: axial_m_s,
            });
        }
        let flow = Flow {
            speed_rad_s,
            axial_m_s,
            density_kg_m3: air.density_kg_m3,
            viscosity_pa_s: air.dynamic_viscosity_pa_s,
        };
        let mut validity = Validity::default();
        let (mut thrust_n, mut torque_n_m) = (0.0, 0.0);
        for annulus in self.blade.annuli() {
            let (loads, bracketed) = self.annulus(annulus, &flow);
            thrust_n += loads.thrust_n;
            torque_n_m += loads.torque_n_m;
            validity.reynolds_out_of_range += u32::from(loads.reynolds_out_of_range);
            validity.unbracketed += u32::from(!bracketed);
        }
        Ok(self.performance(
            &flow,
            thrust_n,
            torque_n_m,
            validity,
            air.speed_of_sound_m_s,
        ))
    }

    /// Totals into performance, Eqs. (BEMT-15) and (BEMT-16).
    fn performance(
        &self,
        flow: &Flow,
        thrust_n: f64,
        torque_n_m: f64,
        mut validity: Validity,
        speed_of_sound_m_s: f64,
    ) -> Performance {
        let radius_m = self.blade.radius_m();
        let diameter_m = 2.0 * radius_m;
        let revolutions_per_s = flow.speed_rad_s / (2.0 * PI);
        let rho = flow.density_kg_m3;
        let power_w = torque_n_m * flow.speed_rad_s;
        let disk_m2 = PI * radius_m * radius_m;
        let hover_induced_m_s = (thrust_n.abs() / (2.0 * rho * disk_m2)).sqrt();
        validity.vortex_ring_state =
            flow.axial_m_s < 0.0 && flow.axial_m_s >= -2.0 * hover_induced_m_s;
        let tip_m_s = flow.speed_rad_s * radius_m;
        let tip_mach =
            (tip_m_s * tip_m_s + flow.axial_m_s * flow.axial_m_s).sqrt() / speed_of_sound_m_s;
        validity.tip_mach_above_limit = tip_mach.is_nan() || tip_mach > TIP_MACH_LIMIT;
        let hover = flow.axial_m_s.abs() <= 0.0 && thrust_n > 0.0 && power_w > 0.0;
        let ideal_w = thrust_n * hover_induced_m_s;
        Performance {
            thrust_n,
            torque_n_m,
            power_w,
            thrust_coefficient: thrust_n
                / (rho * square(revolutions_per_s) * square(square(diameter_m))),
            power_coefficient: power_w
                / (rho
                    * revolutions_per_s
                    * square(revolutions_per_s)
                    * diameter_m
                    * square(square(diameter_m))),
            advance_ratio: flow.axial_m_s / (revolutions_per_s * diameter_m),
            figure_of_merit: hover.then(|| ideal_w / power_w),
            validity,
        }
    }

    /// One annulus's loads at its solved induced velocity, and whether its bracket held,
    /// Eq. (BEMT-14).
    pub(super) fn annulus(&self, annulus: &Annulus, flow: &Flow) -> (Loads, bool) {
        let (induced_m_s, bracketed) = self.annulus_inflow(annulus, flow);
        (self.balance(annulus, flow, induced_m_s).0, bracketed)
    }

    /// One annulus's solved induced velocity, m/s, and whether its bracket held, Eq. (BEMT-14).
    pub(super) fn annulus_inflow(&self, annulus: &Annulus, flow: &Flow) -> (f64, bool) {
        let residual = |induced_m_s: f64| {
            let (loads, momentum_n) = self.balance(annulus, flow, induced_m_s);
            loads.thrust_n - momentum_n
        };
        root(&residual, annulus.radius_m, flow)
    }

    /// The blade elements' loads, Eqs. (BEMT-2) and (BEMT-3), and the momentum thrust,
    /// Eq. (BEMT-4), of one annulus at `induced_m_s`.
    fn balance(&self, annulus: &Annulus, flow: &Flow, induced_m_s: f64) -> (Loads, f64) {
        let normal_m_s = flow.axial_m_s + induced_m_s;
        let tangential_m_s = flow.speed_rad_s * annulus.radius_m;
        let inflow_rad = libm::atan2(normal_m_s, tangential_m_s);
        let speed_sq = normal_m_s * normal_m_s + tangential_m_s * tangential_m_s;
        let rho = flow.density_kg_m3;
        let reynolds = rho * speed_sq.sqrt() * annulus.chord_m / flow.viscosity_pa_s;
        let section = self
            .polar
            .coefficients(annulus.twist_rad - inflow_rad, reynolds);
        let (sin, cos) = (libm::sin(inflow_rad), libm::cos(inflow_rad));
        let element = 0.5
            * rho
            * speed_sq
            * f64::from(self.blade.blades())
            * annulus.chord_m
            * annulus.width_m;
        let loads = Loads {
            thrust_n: element * (section.lift * cos - section.drag * sin),
            torque_n_m: element * (section.lift * sin + section.drag * cos) * annulus.radius_m,
            reynolds_out_of_range: section.reynolds_out_of_range,
        };
        let loss = self.loss(annulus.radius_m, sin);
        let momentum_n = 4.0
            * PI
            * rho
            * annulus.radius_m
            * annulus.width_m
            * loss
            * normal_m_s.abs()
            * induced_m_s;
        (loads, momentum_n)
    }

    /// Prandtl's tip and root loss factor at radius `radius_m` and inflow `sin φ`,
    /// Eqs. (BEMT-5) and (BEMT-6).
    pub(super) fn loss(&self, radius_m: f64, sin_inflow: f64) -> f64 {
        let losses = self.blade.losses();
        let half_blades = 0.5 * f64::from(self.blade.blades());
        let sin = sin_inflow.abs().max(MIN_SIN_INFLOW);
        let tip_m = self.blade.radius_m();
        let root_m = self.blade.root_ratio() * tip_m;
        let tip = if losses.tip {
            prandtl(half_blades * (tip_m - radius_m) / (radius_m * sin))
        } else {
            1.0
        };
        let root = if losses.root {
            prandtl(half_blades * (radius_m - root_m) / (root_m * sin))
        } else {
            1.0
        };
        tip * root
    }
}

/// Prandtl's factor `(2/π)·acos(e^(−f))`, Eq. (BEMT-5).
fn prandtl(exponent: f64) -> f64 {
    2.0 / PI * libm::acos(libm::exp(-exponent.max(0.0)))
}

/// The induced velocity at which `residual` vanishes on the annulus at `radius_m` in `flow`,
/// and whether its bracket held, Eq. (BEMT-14). Unbracketed, the end with the smaller residual
/// is used.
pub(super) fn root(residual: &impl Fn(f64) -> f64, radius_m: f64, flow: &Flow) -> (f64, bool) {
    let tangential_m_s = flow.speed_rad_s * radius_m;
    let (low_m_s, high_m_s) = bracket(tangential_m_s, flow.axial_m_s, residual);
    let at_low = residual(low_m_s);
    let at_high = residual(high_m_s);
    let bracketed = at_low >= 0.0 && at_high <= 0.0;
    let induced_m_s = if bracketed {
        bisect(residual, low_m_s, high_m_s)
    } else if at_low.abs() <= at_high.abs() {
        low_m_s
    } else {
        high_m_s
    };
    (induced_m_s, bracketed)
}

/// The bracket on the induced velocity of an annulus whose blade speed is `tangential_m_s`,
/// with the air arriving at `axial_m_s`, Eq. (BEMT-14).
///
/// In descent, if the momentum thrust with the flow coming up through the disk can carry the
/// blade elements' thrust, the root is on that branch, the windmill-brake state: from no induced
/// velocity to half the descent speed. Otherwise the flow goes down through the disk, from where
/// the far wake would stop (half the climb speed against it) or the disk's flow stops (in
/// descent), to the steepest inflow, where the section pushes backward.
fn bracket(tangential_m_s: f64, axial_m_s: f64, residual: &impl Fn(f64) -> f64) -> (f64, f64) {
    let half_m_s = -0.5 * axial_m_s;
    if axial_m_s < 0.0 && residual(half_m_s) <= 0.0 {
        return (0.0, half_m_s);
    }
    (
        half_m_s.max(-axial_m_s),
        steepest(tangential_m_s, axial_m_s),
    )
}

/// The induced velocity at which the inflow angle's tangent is [`MAX_INFLOW_SLOPE`], the top of
/// the bracket, Eq. (BEMT-14).
fn steepest(tangential_m_s: f64, axial_m_s: f64) -> f64 {
    tangential_m_s * MAX_INFLOW_SLOPE - axial_m_s
}

/// A root of `residual` in [`low`, `high`], where it falls from non-negative to non-positive,
/// after [`BISECTION_STEPS`] halvings, Eq. (BEMT-14).
fn bisect(residual: &impl Fn(f64) -> f64, low: f64, high: f64) -> f64 {
    let (mut low, mut high) = (low, high);
    // bound: BISECTION_STEPS passes.
    for _ in 0..BISECTION_STEPS {
        let middle = 0.5 * (low + high);
        if residual(middle) > 0.0 {
            low = middle;
        } else {
            high = middle;
        }
    }
    0.5 * (low + high)
}

fn square(value: f64) -> f64 {
    value * value
}
