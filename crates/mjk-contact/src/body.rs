//! A body while the contact impulses act on it: Eqs. (CON-1) and (CON-9).

use mjk_dynamics::RigidBodyState;
use mjk_dynamics::mass::MassProperties;
use mjk_math::{Body, Mat3, Rotation, Vec3, World};

/// A body, or the world itself, which no impulse moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mover {
    inverse_mass_1_kg: f64,
    inverse_inertia_b: Mat3<Body>,
    inverse_inertia_w: Mat3<World>,
    /// The state at the start of the step.
    pub start: RigidBodyState,
    /// The state the step without contacts ends in.
    pub free: RigidBodyState,
    /// Its velocity now, m/s.
    pub velocity_m_s: Vec3<World>,
    /// Its angular velocity now, world axes, rad/s.
    pub omega_rad_s: Vec3<World>,
    /// How far it moves in this step, m.
    pub shift_m: Vec3<World>,
    /// How far it turns, rad.
    pub turn_rad: Vec3<World>,
    /// True once an impulse has acted on it in this step.
    pub is_pushed: bool,
}

impl Mover {
    /// The world.
    pub fn world() -> Self {
        let state = RigidBodyState::at_rest(Vec3::zero(), Rotation::identity());
        Self {
            inverse_mass_1_kg: 0.0,
            inverse_inertia_b: Mat3::zero(),
            inverse_inertia_w: Mat3::zero(),
            start: state,
            free: state,
            velocity_m_s: Vec3::zero(),
            omega_rad_s: Vec3::zero(),
            shift_m: Vec3::zero(),
            turn_rad: Vec3::zero(),
            is_pushed: false,
        }
    }

    /// A body with the mass properties `props`.
    pub fn new(props: &MassProperties) -> Self {
        Self {
            inverse_mass_1_kg: 1.0 / props.mass_kg(),
            inverse_inertia_b: props.inertia_inverse(),
            ..Self::world()
        }
    }

    /// Begins a step from `start`, which ends in `free` without contacts.
    pub fn begin(&mut self, start: &RigidBodyState, free: &RigidBodyState) {
        *self = Self {
            start: *start,
            free: *free,
            inverse_inertia_w: start.q_wb.transform(self.inverse_inertia_b),
            velocity_m_s: free.velocity_m_s,
            omega_rad_s: free.q_wb.rotate(free.omega_rad_s),
            ..Self {
                inverse_mass_1_kg: self.inverse_mass_1_kg,
                inverse_inertia_b: self.inverse_inertia_b,
                ..Self::world()
            }
        };
    }

    /// The change of its angular velocity by an impulse with the unit moment `turn`.
    pub fn spin(&self, turn: Vec3<World>) -> Vec3<World> {
        self.inverse_inertia_w * turn
    }

    /// How much an impulse moves it along the impulse's own direction, 1/kg.
    pub fn yielding_1_kg(&self, turn: Vec3<World>) -> f64 {
        self.inverse_mass_1_kg + turn.dot(self.spin(turn))
    }

    /// Applies an impulse, N·s, whose moment changes the angular velocity by `spin`, Eq. (CON-1).
    pub fn push(&mut self, impulse_n_s: Vec3<World>, spin_rad_s: Vec3<World>) {
        self.velocity_m_s += impulse_n_s * self.inverse_mass_1_kg;
        self.omega_rad_s += spin_rad_s;
    }

    /// The velocity of its point at `arm_m` from the center of mass, m/s.
    pub fn velocity_at(&self, arm_m: Vec3<World>) -> Vec3<World> {
        self.velocity_m_s + self.omega_rad_s.cross(arm_m)
    }

    /// How far its point at `arm_m` moves in this step, m.
    pub fn shift_at(&self, arm_m: Vec3<World>) -> Vec3<World> {
        self.shift_m + self.turn_rad.cross(arm_m)
    }

    /// Takes the step with the velocity it has now, Eq. (CON-9).
    pub fn travel(&mut self, dt_s: f64) {
        self.shift_m = self.velocity_m_s * dt_s;
        self.turn_rad = self.omega_rad_s * dt_s;
    }

    /// Holds it where the step started.
    pub fn hold(&mut self) {
        self.velocity_m_s = Vec3::zero();
        self.omega_rad_s = Vec3::zero();
        self.travel(0.0);
        self.is_pushed = true;
    }

    /// The state at the end of the step: that without contacts, if none pushed it.
    pub fn end(&self) -> RigidBodyState {
        if !self.is_pushed {
            return self.free;
        }
        let turn_b = self.start.q_wb.inverse().rotate(self.turn_rad);
        let q_wb = self.start.q_wb.plus(turn_b).renormalized();
        RigidBodyState {
            position_m: self.start.position_m + self.shift_m,
            velocity_m_s: self.velocity_m_s,
            q_wb,
            omega_rad_s: q_wb.inverse().rotate(self.omega_rad_s),
        }
    }
}
