//! A fixed-wing aircraft's state and its tangent
//! ([#46](https://github.com/MatthewK84/MJKPhysics/issues/46)), Eq. (FWP-7).

use core::ops::{Add, Mul};

use mjk_aero::actuator::{MAX_SURFACES, ServoState};
use mjk_aero::propulsion::PowerState;
use mjk_dynamics::{Coordinates, RigidBodyCoordinates, RigidBodyTangent};
use mjk_math::{StateHash, StateHasher};

/// The state of every control surface's servo; unused past the last surface, and for a surface
/// without a servo.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Servos(pub [ServoState; MAX_SURFACES]);

impl Add for Servos {
    type Output = Self;
    fn add(mut self, rhs: Self) -> Self {
        for (servo, other) in self.0.iter_mut().zip(rhs.0) {
            *servo = *servo + other;
        }
        self
    }
}

impl Mul<f64> for Servos {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self(self.0.map(|servo| servo * rhs))
    }
}

impl Coordinates for Servos {
    fn positions(self) -> Self {
        Self(self.0.map(ServoState::positions))
    }

    fn velocities(self) -> Self {
        Self(self.0.map(ServoState::velocities))
    }

    fn project(self) -> Self {
        self
    }
}

/// The state of a fixed-wing aircraft; the same type holds its rate of change.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FixedWingState {
    /// The rigid body.
    pub body: RigidBodyCoordinates,
    /// The battery and the propeller's speed, which stays zero where the speed is steady.
    pub power: PowerState<1>,
    /// The servos.
    pub servos: Servos,
}

impl Add for FixedWingState {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            body: self.body + rhs.body,
            power: self.power + rhs.power,
            servos: self.servos + rhs.servos,
        }
    }
}

impl Mul<f64> for FixedWingState {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self {
            body: self.body * rhs,
            power: self.power * rhs,
            servos: self.servos * rhs,
        }
    }
}

impl Coordinates for FixedWingState {
    fn positions(self) -> Self {
        Self {
            body: self.body.positions(),
            power: self.power.positions(),
            servos: self.servos.positions(),
        }
    }

    fn velocities(self) -> Self {
        Self {
            body: self.body.velocities(),
            power: self.power.velocities(),
            servos: self.servos.velocities(),
        }
    }

    fn project(self) -> Self {
        Self {
            body: self.body.project(),
            power: self.power.project(),
            servos: self.servos,
        }
    }
}

impl StateHash for FixedWingState {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.body.hash_state(hasher);
        self.power.hash_state(hasher);
        self.servos.0.hash_state(hasher);
    }
}

/// Tangent coordinates of the aircraft's chart: the rigid body's (INT-6), and the rest, which
/// live in a vector space.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FixedWingTangent {
    /// The rigid body's tangent.
    pub body: RigidBodyTangent,
    /// The battery and the propeller's speed.
    pub power: PowerState<1>,
    /// The servos.
    pub servos: Servos,
}

impl Add for FixedWingTangent {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            body: self.body + rhs.body,
            power: self.power + rhs.power,
            servos: self.servos + rhs.servos,
        }
    }
}

impl Mul<f64> for FixedWingTangent {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self {
            body: self.body * rhs,
            power: self.power * rhs,
            servos: self.servos * rhs,
        }
    }
}

impl Coordinates for FixedWingTangent {
    fn positions(self) -> Self {
        Self {
            body: self.body.positions(),
            power: self.power.positions(),
            servos: self.servos.positions(),
        }
    }

    fn velocities(self) -> Self {
        Self {
            body: self.body.velocities(),
            power: self.power.velocities(),
            servos: self.servos.velocities(),
        }
    }

    /// Tangent vectors live in a vector space with no constraint to restore.
    fn project(self) -> Self {
        self
    }
}
