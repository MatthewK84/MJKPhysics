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

/// Two bodies that push each other, to be read and written.
pub type Pair<'a> = [&'a mut Mover; 2];

/// Bodies `one` and `other` of `movers`.
pub fn pair(movers: &mut [Mover], [one, other]: [usize; 2]) -> Option<Pair<'_>> {
    movers.get_disjoint_mut([one, other]).ok()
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

    /// Gives it other mass properties from the next step on.
    pub fn reweigh(&mut self, props: &MassProperties) {
        self.inverse_mass_1_kg = 1.0 / props.mass_kg();
        self.inverse_inertia_b = props.inertia_inverse();
    }

    /// The velocity that a step without contacts would have given its point at `arm_m`, m/s.
    pub fn free_velocity_at(&self, arm_m: Vec3<World>) -> Vec3<World> {
        let omega = self.free.q_wb.rotate(self.free.omega_rad_s);
        self.free.velocity_m_s + omega.cross(arm_m)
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

    /// The change of its angular velocity by each turning impulse, 1/(kg·m²).
    pub const fn turning(&self) -> Mat3<World> {
        self.inverse_inertia_w
    }

    /// How much an impulse at `arm_m` from the center of mass moves that point, 1/kg, Eq. (JNT-3).
    pub fn yielding_at(&self, arm_m: Vec3<World>) -> Mat3<World> {
        let lever = Mat3::skew(arm_m);
        Mat3::from_diagonal([self.inverse_mass_1_kg; 3])
            + lever * self.inverse_inertia_w * lever.transpose()
    }

    /// Where it is at the start of the step.
    pub const fn at_start(&self) -> (Vec3<World>, Rotation<World, Body>) {
        (self.start.position_m, self.start.q_wb)
    }

    /// Where it would be after `dt_s` with the velocity it has now, Eq. (CON-9).
    pub fn ahead(&self, dt_s: f64) -> (Vec3<World>, Rotation<World, Body>) {
        self.shifted(self.velocity_m_s * dt_s, self.omega_rad_s * dt_s)
    }

    /// Where it is once it has moved.
    pub fn moved(&self) -> (Vec3<World>, Rotation<World, Body>) {
        self.shifted(self.shift_m, self.turn_rad)
    }

    /// Where it is after it has moved by `shift_m` and turned by `turn_rad`, world axes.
    fn shifted(
        &self,
        shift_m: Vec3<World>,
        turn_rad: Vec3<World>,
    ) -> (Vec3<World>, Rotation<World, Body>) {
        let turn_b = self.start.q_wb.inverse().rotate(turn_rad);
        (
            self.start.position_m + shift_m,
            self.start.q_wb.plus(turn_b).renormalized(),
        )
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
        let (position_m, q_wb) = self.moved();
        RigidBodyState {
            position_m,
            velocity_m_s: self.velocity_m_s,
            q_wb,
            omega_rad_s: q_wb.inverse().rotate(self.omega_rad_s),
        }
    }
}
