//! One point where two bodies touch, and the impulses that act there: Eqs. (CON-2) to (CON-8).

use core::f64::consts::TAU;

use mjk_math::{Vec3, World, larger, smaller};

use crate::body::{Mover, Pair, pair};
use crate::manifold::{Contact, Feature};
use crate::scene::{Material, Spring};

/// The fastest that a contact pushes overlapping bodies apart, m/s.
const PUSH_OUT_M_S: f64 = 3.0;

/// The damping ratio of the soft contact.
const DAMPING_RATIO: f64 = 10.0;

/// The soft contact's natural frequency, as a share of the physics rate.
const FREQUENCY: f64 = 0.125;

/// The slowest approach that bounces, m/s.
pub const BOUNCE_M_S: f64 = 0.2;

/// What touches what: the same from step to step while two shapes touch in the same way.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct Key {
    /// The two colliders.
    pub colliders: [usize; 2],
    /// The triangle of uneven ground.
    pub part: usize,
    /// The point among those of the two shapes.
    pub feature: Feature,
}

/// How a contact gives way: a spring and a damper over one step, Eq. (CON-5).
#[derive(Clone, Copy, Debug)]
pub struct Softness {
    /// The share of the overlap that is removed, 1/s.
    rate_1_s: f64,
    /// How much of the impulse of a rigid contact acts.
    share: f64,
    /// How much of the impulse so far is let go.
    release: f64,
}

/// A contact that does not give way at all.
const RIGID: Softness = Softness {
    rate_1_s: 0.0,
    share: 1.0,
    release: 0.0,
};

impl Softness {
    /// The soft contact for steps of `dt_s`.
    pub fn new(dt_s: f64) -> Self {
        let turn = TAU * FREQUENCY;
        let resistance = 2.0 * DAMPING_RATIO + turn;
        let stiffness = turn * resistance;
        Self {
            rate_1_s: turn / (resistance * dt_s),
            share: stiffness / (1.0 + stiffness),
            release: 1.0 / (1.0 + stiffness),
        }
    }

    /// `spring` pressed by a mass of `mass_kg` for a step of `dt_s`, Eq. (CON-11).
    fn of(spring: Spring, mass_kg: f64, dt_s: f64) -> Self {
        let resistance = spring.damping_n_s_m + dt_s * spring.stiffness_n_m;
        let stiffness = dt_s * resistance / mass_kg;
        Self {
            rate_1_s: spring.stiffness_n_m / resistance,
            share: stiffness / (1.0 + stiffness),
            release: 1.0 / (1.0 + stiffness),
        }
    }
}

/// One direction in which the two bodies push each other.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Row {
    direction: Vec3<World>,
    /// The change of each body's angular velocity by an impulse of 1 N·s.
    spins: [Vec3<World>; 2],
    /// The mass that the impulse has to move, kg, Eq. (CON-2).
    mass_kg: f64,
    impulse_n_s: f64,
}

/// A point where two bodies touch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    pub key: Key,
    /// The numbers of the two bodies; the normal points from the first to the second.
    pub bodies: [usize; 2],
    /// Where they touch, m.
    pub position_m: Vec3<World>,
    /// The distance between them at the start of the step, m.
    gap_m: f64,
    /// The point from each body's center of mass, m.
    arms_m: [Vec3<World>; 2],
    material: Material,
    normal: Row,
    tangents: [Row; 2],
    /// The speed at which they part before the impulses act, m/s: negative if they approach.
    pub parting_m_s: f64,
}

/// Two unit vectors across `normal` and each other.
fn across(normal: Vec3<World>) -> [Vec3<World>; 2] {
    let axis = if normal.x.abs().total_cmp(&0.6).is_lt() {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let first = normal.cross(axis);
    let first = first / first.norm();
    [first, normal.cross(first)]
}

impl Row {
    fn new(direction: Vec3<World>, movers: [&Mover; 2], arms_m: [Vec3<World>; 2]) -> Self {
        let [one, other] = movers;
        let [turn_one, turn_other] = arms_m.map(|arm| arm.cross(direction));
        let yielding = one.yielding_1_kg(turn_one) + other.yielding_1_kg(turn_other);
        Self {
            direction,
            spins: [one.spin(turn_one), other.spin(turn_other)],
            mass_kg: 1.0 / yielding,
            impulse_n_s: 0.0,
        }
    }

    /// Pushes the first body back and the second forward.
    fn push(&self, [one, other]: Pair<'_>, impulse_n_s: f64) {
        let [spin_one, spin_other] = self.spins;
        let push = self.direction * impulse_n_s;
        one.push(-push, spin_one * -impulse_n_s);
        other.push(push, spin_other * impulse_n_s);
    }
}

impl Point {
    /// The contact `found` between two bodies, whose `normal` points from the first to the second.
    pub fn new(
        (key, bodies): (Key, [usize; 2]),
        movers: [&Mover; 2],
        (normal, found): (Vec3<World>, &Contact),
        material: Material,
    ) -> Self {
        let arms_m = movers.map(|mover| found.position_m - mover.start.position_m);
        let [one, other] = movers;
        let [arm_one, arm_other] = arms_m;
        let parting = other.velocity_at(arm_other) - one.velocity_at(arm_one);
        Self {
            key,
            bodies,
            position_m: found.position_m,
            gap_m: found.distance_m,
            arms_m,
            material,
            normal: Row::new(normal, movers, arms_m),
            tangents: across(normal).map(|direction| Row::new(direction, movers, arms_m)),
            parting_m_s: parting.dot(normal),
        }
    }

    /// The impulse on the second body, N·s.
    pub fn impulse_n_s(&self) -> Vec3<World> {
        let [first, second] = self.tangents;
        let rows = [self.normal, first, second];
        rows.iter().fold(Vec3::zero(), |sum, row| {
            sum + row.direction * row.impulse_n_s
        })
    }

    /// The energy that the impulse took from the two bodies, J, Eq. (CON-12): the velocity at which
    /// they part here is `movers`' own once the step is solved.
    pub fn taken_j(&self, movers: [&Mover; 2]) -> f64 {
        let [one, other] = movers;
        let [arm_one, arm_other] = self.arms_m;
        let before = other.free_velocity_at(arm_other) - one.free_velocity_at(arm_one);
        let after = self.parting(movers);
        -0.5 * self.impulse_n_s().dot(before + after)
    }

    /// The unit vector from the first body to the second.
    pub const fn normal(&self) -> Vec3<World> {
        self.normal.direction
    }

    /// True if the bodies push each other here.
    pub fn is_pushing(&self) -> bool {
        self.normal.impulse_n_s > 0.0
    }

    /// Starts from the impulse that acted here in the last step, Eq. (CON-8).
    pub fn start_from(&mut self, movers: &mut [Mover], last_n_s: Vec3<World>) {
        let Some([one, other]) = pair(movers, self.bodies) else {
            return;
        };
        let [first, second] = &mut self.tangents;
        for row in [&mut self.normal, first, second] {
            row.impulse_n_s = last_n_s.dot(row.direction);
            row.push([&mut *one, &mut *other], row.impulse_n_s);
        }
    }

    /// The velocity of the second body relative to the first here, m/s.
    fn parting(&self, [one, other]: [&Mover; 2]) -> Vec3<World> {
        let [arm_one, arm_other] = self.arms_m;
        other.velocity_at(arm_other) - one.velocity_at(arm_one)
    }

    /// The distance between the bodies now, m, Eq. (CON-3).
    fn gap_now_m(&self, [one, other]: [&Mover; 2]) -> f64 {
        let [arm_one, arm_other] = self.arms_m;
        let apart = other.shift_at(arm_other) - one.shift_at(arm_one);
        self.gap_m + apart.dot(self.normal.direction)
    }

    /// Corrects the normal impulse so that the bodies part no slower than `wanted_m_s`,
    /// Eq. (CON-4). Gives how much it changed their speed, m/s.
    fn press(&mut self, pair: Pair<'_>, wanted_m_s: f64, soft: Softness) -> f64 {
        let [one, other] = pair;
        let parting_m_s = self.parting([one, other]).dot(self.normal.direction);
        let row = &mut self.normal;
        let missing = (wanted_m_s - parting_m_s) * soft.share * row.mass_kg;
        let now = larger(row.impulse_n_s * (1.0 - soft.release) + missing, 0.0);
        let change = now - row.impulse_n_s;
        row.impulse_n_s = now;
        row.push([one, other], change);
        change.abs() / row.mass_kg
    }

    /// Corrects the friction, which stays within the cone of the normal impulse, Eq. (CON-6).
    /// Gives how much it changed the bodies' speed, m/s.
    fn rub(&mut self, pair: Pair<'_>) -> f64 {
        let [one, other] = pair;
        let sliding = self.parting([one, other]);
        let most = self.material.friction * self.normal.impulse_n_s;
        let wanted = self
            .tangents
            .map(|row| row.impulse_n_s - sliding.dot(row.direction) * row.mass_kg);
        let [first, second] = wanted;
        let size = (first * first + second * second).sqrt();
        let keep = if size > most { most / size } else { 1.0 };
        let mut changed = 0.0_f64;
        for (row, want) in self.tangents.iter_mut().zip(wanted) {
            let change = want * keep - row.impulse_n_s;
            row.impulse_n_s = want * keep;
            row.push([&mut *one, &mut *other], change);
            changed = larger(changed, change.abs() / row.mass_kg);
        }
        changed
    }

    /// One pass over the point: friction, and then the normal impulse. `soft` also removes the
    /// overlap; without it, only the speed at which the bodies approach. Gives the largest change
    /// of their speed, m/s.
    pub fn solve(&mut self, movers: &mut [Mover], soft: Option<Softness>, dt_s: f64) -> f64 {
        let Some([one, other]) = pair(movers, self.bodies) else {
            return 0.0;
        };
        let gap_m = self.gap_now_m([one, other]);
        let is_apart = gap_m > 0.0;
        let (wanted_m_s, softness) = match (soft, self.material.spring) {
            // The speed that a spring gives is the bodies' own.
            (None, Some(_)) => return 0.0,
            // What this step did not bring together is for the next one to stop.
            (None, None) if is_apart && !self.is_pushing() => return 0.0,
            // It pushes once it is pressed in: until then any speed will do.
            (Some(_), Some(_)) if is_apart => (f64::NEG_INFINITY, RIGID),
            (Some(_), Some(spring)) => {
                let give = Softness::of(spring, self.normal.mass_kg, dt_s);
                (-gap_m * give.rate_1_s, give)
            }
            _ if is_apart => (-gap_m / dt_s, RIGID),
            (Some(hard), None) => (smaller(-gap_m * hard.rate_1_s, PUSH_OUT_M_S), hard),
            (None, None) => (0.0, RIGID),
        };
        let slid = self.rub([&mut *one, &mut *other]);
        larger(slid, self.press([one, other], wanted_m_s, softness))
    }

    /// True if the bodies bounce here: they are hard, met fast enough, and touched.
    pub fn bounces(&self) -> bool {
        let is_fast = self.parting_m_s.total_cmp(&-BOUNCE_M_S).is_lt();
        let is_hard = self.material.spring.is_none();
        self.is_pushing() && is_hard && is_fast && self.material.restitution.total_cmp(&0.0).is_gt()
    }

    /// Makes the bodies part at the share of the speed they met at that the material gives back,
    /// Eq. (CON-7). Gives how much it changed their speed, m/s.
    pub fn bounce(&mut self, movers: &mut [Mover]) -> f64 {
        let wanted_m_s = -self.material.restitution * self.parting_m_s;
        let bodies = pair(movers, self.bodies);
        bodies.map_or(0.0, |both| self.press(both, wanted_m_s, RIGID))
    }
}

#[cfg(test)]
pub mod tests {
    use super::{Key, Material, Point, RIGID, Softness, Spring, across};
    use crate::body::Mover;
    use crate::manifold::{Contact, Feature};
    use mjk_dynamics::RigidBodyState;
    use mjk_dynamics::mass::MassProperties;
    use mjk_math::{Mat3, Rotation, Vec3, World};

    /// A ball of 3 kg and 0.1 m at the origin, which a step without contacts would leave moving.
    pub fn ball(velocity_m_s: Vec3<World>) -> Mover {
        let inertia = Mat3::from_diagonal([0.012; 3]);
        let props = MassProperties::new(3.0, Vec3::zero(), inertia).expect("a ball");
        let start = RigidBodyState::at_rest(Vec3::zero(), Rotation::identity());
        let free = RigidBodyState {
            velocity_m_s,
            ..start
        };
        let mut mover = Mover::new(&props);
        mover.begin(&start, &free);
        mover
    }

    /// The point between `bodies` of `movers` below the ball, `gap_m` apart.
    pub fn below(movers: &[Mover; 2], bodies: [usize; 2], gap_m: f64) -> Point {
        let [one, other] = movers;
        let found = Contact {
            position_m: Vec3::new(0.0, 0.0, 0.1),
            distance_m: gap_m,
            feature: Feature::default(),
        };
        let material = Material {
            friction: 0.5,
            restitution: 0.0,
            spring: None,
        };
        let up = Vec3::new(0.0, 0.0, -1.0);
        Point::new(
            (Key::default(), bodies),
            [one, other],
            (up, &found),
            material,
        )
    }

    #[test]
    fn tangents_lie_across_every_normal() {
        for normal in [
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(0.6, 0.8, 0.0),
        ] {
            let [first, second] = across(normal);
            for tangent in [first, second] {
                assert!((tangent.norm() - 1.0).abs() < 1e-15, "{tangent:?}");
                assert!(tangent.dot(normal).abs() < 1e-15, "{tangent:?}");
            }
            assert!(first.dot(second).abs() < 1e-15);
        }
    }

    /// One pass gives the soft contact's share of the rigid impulse, and says how much it changed
    /// the ball's speed.
    #[test]
    fn a_pass_presses_as_far_as_the_contact_is_stiff() {
        let mut movers = [Mover::world(), ball(Vec3::new(0.0, 0.0, 2.0))];
        let mut point = below(&movers, [0, 1], 0.0);
        let soft = Softness {
            rate_1_s: 0.0,
            share: 0.25,
            release: 0.5,
        };
        // It would take 6 N·s to stop 3 kg at 2 m/s.
        let changed_m_s = point.solve(&mut movers, Some(soft), 1e-3);
        assert!((changed_m_s - 0.5).abs() < 1e-14, "{changed_m_s}");
        assert!((point.impulse_n_s().z + 1.5).abs() < 1e-14);
        // Half of that is let go, and a quarter of what is still missing, 4.5 N·s, added.
        point.solve(&mut movers, Some(soft), 1e-3);
        assert!((point.impulse_n_s().z + 1.875).abs() < 1e-14);
    }

    /// A ball that slips sideways at 0.7 m/s, and turns as it is stopped, resists with 2/7 of its mass.
    #[test]
    fn a_pass_rubs_as_far_as_the_slip() {
        let mut movers = [Mover::world(), ball(Vec3::new(0.7, 0.0, 4.0))];
        let mut point = below(&movers, [0, 1], 0.0);
        // First nothing presses, so nothing rubs.
        let pressed_m_s = point.solve(&mut movers, Some(RIGID), 1e-3);
        assert!((pressed_m_s - 4.0).abs() < 1e-14, "{pressed_m_s}");
        let slowed_m_s = point.solve(&mut movers, Some(RIGID), 1e-3);
        assert!((slowed_m_s - 0.7).abs() < 1e-14, "{slowed_m_s}");
        let [_, moving] = movers;
        assert!((moving.velocity_m_s.x - 0.5).abs() < 1e-14, "{moving:?}");
    }

    #[test]
    fn a_spring_gives_way_less_to_a_lighter_body() {
        let spring = Spring {
            stiffness_n_m: 1000.0,
            damping_n_s_m: 20.0,
        };
        // c + hk = 21 N·s/m, and h·21/m = 0.0105 for 2 kg.
        let soft = Softness::of(spring, 2.0, 1e-3);
        assert!((soft.rate_1_s - 1000.0 / 21.0).abs() < 1e-12);
        assert!((soft.share - 0.0105 / 1.0105).abs() < 1e-15);
        assert!((soft.release - 1.0 / 1.0105).abs() < 1e-15);
    }
}
