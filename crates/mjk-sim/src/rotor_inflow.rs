//! The induced flow of a vehicle's rotors as states
//! ([#109](https://github.com/MatthewK84/MJKPhysics/issues/109)), Eqs. (VEH-6) to (VEH-8).
//!
//! The rotor model's harmonics are relative to the hub's motion through the air, whose direction
//! changes in flight. The states are therefore kept in body axes: the flow at the hub, and its
//! gradient across the disk as a vector. They are velocities, so they hold whatever the rotor's
//! speed does.

use core::ops::{Add, Mul};

use mjk_aero::rotor::{InducedFlow, Spin};
use mjk_dynamics::Coordinates;
use mjk_math::{Body, StateHash, StateHasher, Vec3};

/// One rotor's induced flow, positive down through the disk, Eq. (VEH-6); or its rate.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RotorInflow {
    /// The uniform part, m/s.
    pub uniform_m_s: f64,
    /// The gradient across the disk, body axes: how much more the flow is at the tip than at the
    /// hub, in the direction it rises most, m/s.
    pub gradient_b: Vec3<Body>,
}

/// The rotor's axes in body axes: `x` along the hub's motion in the disk plane, `y = z × x`.
#[derive(Clone, Copy, Debug)]
pub struct DiskAxes {
    /// Along the hub's motion in the disk plane.
    pub x: Vec3<Body>,
    /// Across it.
    pub y: Vec3<Body>,
}

/// `+1` if the advancing side is along `y`, `−1` if it is against it.
pub(crate) const fn advancing(spin: Spin) -> f64 {
    match spin {
        Spin::CounterClockwise => -1.0,
        Spin::Clockwise => 1.0,
    }
}

/// The side of the disk where the blades come toward the wind, of the side `y`.
pub(crate) fn advancing_side(y: Vec3<Body>, spin: Spin) -> Vec3<Body> {
    match spin {
        Spin::CounterClockwise => -y,
        Spin::Clockwise => y,
    }
}

impl RotorInflow {
    /// The flow as the rotor model's harmonics, for a rotor spinning `spin`, Eq. (VEH-7).
    #[must_use]
    pub fn harmonics(&self, axes: &DiskAxes, spin: Spin) -> InducedFlow {
        InducedFlow {
            uniform_m_s: self.uniform_m_s,
            sine_m_s: advancing(spin) * self.gradient_b.dot(axes.y),
            cosine_m_s: -self.gradient_b.dot(axes.x),
        }
    }

    /// The flow, or its rate, from the rotor model's harmonics: [`RotorInflow::harmonics`]
    /// undone.
    #[must_use]
    pub fn from_harmonics(flow: &InducedFlow, axes: &DiskAxes, spin: Spin) -> Self {
        Self {
            uniform_m_s: flow.uniform_m_s,
            gradient_b: axes.y * (advancing(spin) * flow.sine_m_s) - axes.x * flow.cosine_m_s,
        }
    }
}

impl Add for RotorInflow {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            uniform_m_s: self.uniform_m_s + rhs.uniform_m_s,
            gradient_b: self.gradient_b + rhs.gradient_b,
        }
    }
}

impl Mul<f64> for RotorInflow {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self {
            uniform_m_s: self.uniform_m_s * rhs,
            gradient_b: self.gradient_b * rhs,
        }
    }
}

impl StateHash for RotorInflow {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.uniform_m_s.hash_state(hasher);
        self.gradient_b.hash_state(hasher);
    }
}

/// The induced flow of a vehicle's `N` rotors, for a vehicle that has it as a state. A vehicle
/// that does not has none, which adds nothing to its fingerprint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleInflow<const N: usize>(pub Option<[RotorInflow; N]>);

impl<const N: usize> Default for VehicleInflow<N> {
    /// None.
    fn default() -> Self {
        Self(None)
    }
}

impl<const N: usize> VehicleInflow<N> {
    /// Each rotor's flow: still air if the vehicle has none.
    #[must_use]
    pub fn rotors(&self) -> [RotorInflow; N] {
        self.0.unwrap_or([RotorInflow::default(); N])
    }
}

/// None is zero: the sum has states if either does.
impl<const N: usize> Add for VehicleInflow<N> {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        let (Some(mut sum), Some(more)) = (self.0, rhs.0) else {
            return Self(self.0.or(rhs.0));
        };
        for (flow, extra) in sum.iter_mut().zip(more) {
            *flow = *flow + extra;
        }
        Self(Some(sum))
    }
}

impl<const N: usize> Mul<f64> for VehicleInflow<N> {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self(self.0.map(|rotors| rotors.map(|flow| flow * rhs)))
    }
}

/// First-order states, so all velocity-like.
impl<const N: usize> Coordinates for VehicleInflow<N> {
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

impl<const N: usize> StateHash for VehicleInflow<N> {
    fn hash_state(&self, hasher: &mut StateHasher) {
        if let Some(rotors) = &self.0 {
            rotors.hash_state(hasher);
        }
    }
}
