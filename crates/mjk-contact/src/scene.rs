//! Bodies that touch each other and the ground, and the impulses between them
//! ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)), by the method of ADR 0003.
//!
//! The step without contacts comes first, by whichever integrator. Then the contacts change its
//! velocities by impulses, one point after the other, over and over, until none of them changes
//! anything; and the bodies that were pushed take the step again at the new velocities. A body that
//! nothing touches keeps the integrator's step to the last bit.

use core::fmt;

use mjk_dynamics::RigidBodyState;
use mjk_dynamics::mass::MassProperties;
use mjk_math::{Body, Part, Rotation, StateHash, StateHasher, Vec3, World, larger};

use crate::body::Mover;
use crate::bounds::Ray;
use crate::cast::Hit;
use crate::fixture::Fixture;
use crate::gather::{Colliders, Points, Surface};
use crate::joint::{Joint, JointEnd, JointId, MAX_JOINTS};
use crate::link::{Link, Phase};
use crate::point::{Key, Point, Softness};
use crate::rest::Rests;
use crate::shape::Shape;
use crate::terrain::HeightField;

/// The most bodies in a scene.
pub const MAX_BODIES: usize = 16;

/// The most passes over the points of one step.
pub const MAX_ITERATIONS: u32 = 50;

/// The change of speed below which the impulses count as found, m/s.
const FOUND_M_S: f64 = 1e-7;

/// How a surface gives way, such as a landing leg's: a spring and a damper at each point where it is
/// touched, Eq. (CON-11).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spring {
    /// Force for each meter that it is pressed in, N/m.
    pub stiffness_n_m: f64,
    /// Force for each meter per second at which it is pressed in, N·s/m.
    pub damping_n_s_m: f64,
}

impl Spring {
    /// Two springs that press on each other: their shares of the way add up.
    #[must_use]
    pub fn with(self, other: Self) -> Self {
        let both = |one: f64, second: f64| one * second / (one + second);
        Self {
            stiffness_n_m: both(self.stiffness_n_m, other.stiffness_n_m),
            damping_n_s_m: both(self.damping_n_s_m, other.damping_n_s_m),
        }
    }
}

/// What a surface is made of.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Material {
    /// The coefficient of friction.
    pub friction: f64,
    /// The share of the speed at which it is hit that it gives back, from 0 to 1.
    pub restitution: f64,
    /// How it gives way; none if it is hard. What a spring gives back depends on its damping alone,
    /// and not on the restitution.
    pub spring: Option<Spring>,
}

impl Material {
    /// Two materials against each other: the geometric mean of the frictions, the greater
    /// restitution, and the springs of both.
    #[must_use]
    pub fn with(self, other: Self) -> Self {
        Self {
            friction: (self.friction * other.friction).sqrt(),
            restitution: larger(self.restitution, other.restitution),
            spring: match (self.spring, other.spring) {
                (Some(one), Some(second)) => Some(one.with(second)),
                (one, second) => one.or(second),
            },
        }
    }
}

/// A body's name in its scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct BodyId(usize);

/// Why a body or a joint could not join a scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SceneError {
    /// There are [`MAX_BODIES`] already.
    Full,
    /// There are [`MAX_JOINTS`] already.
    JointsFull,
    /// A joint's end is on a body that is not in the scene.
    NoSuchBody,
    /// Both ends of a joint are on the same body.
    SameBody,
    /// A rope's length is not positive.
    RopeLength,
    /// A hinge's axis is not a unit vector.
    HingeAxis,
    /// A hinge's limits are not in order within half a turn of zero.
    HingeLimits,
}

impl fmt::Display for SceneError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Full => write!(f, "a scene holds no more than {MAX_BODIES} bodies"),
            Self::JointsFull => write!(f, "a scene holds no more than {MAX_JOINTS} joints"),
            Self::NoSuchBody => f.write_str("a joint needs bodies that are in the scene"),
            Self::SameBody => f.write_str("a joint needs two bodies, or one and the world"),
            Self::RopeLength => f.write_str("a rope's length must be positive"),
            Self::HingeAxis => f.write_str("a hinge's axis must be a unit vector"),
            Self::HingeLimits => {
                f.write_str("a hinge's limits must be in order and within half a turn of zero")
            }
        }
    }
}

impl std::error::Error for SceneError {}

/// How the impulses of a step were found.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SolveReport {
    /// The points where bodies touched or might have touched within the step.
    pub points: usize,
    /// The points there was no room for: more than zero is a fault of the scene.
    pub dropped: u32,
    /// The passes made over the points to find the impulses.
    pub iterations: u32,
    /// The most the last pass changed the speed at which two bodies part, m/s.
    pub residual_m_s: f64,
    /// The bodies asleep.
    pub asleep: usize,
}

/// A point where something pushed a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Touch {
    /// The first body; none is the world.
    pub first: Option<BodyId>,
    /// The second.
    pub second: Option<BodyId>,
    /// Where they touch, m.
    pub position_m: Vec3<World>,
    /// The unit vector from the first to the second.
    pub normal: Vec3<World>,
    /// The impulse on the second in the last step, N·s.
    pub impulse_n_s: Vec3<World>,
    /// The speed at which they met, m/s; negative if they parted.
    pub approach_m_s: f64,
    /// The energy that the impulse took from the two in the last step, J, Eq. (CON-12); negative if it
    /// gave them some.
    pub taken_j: f64,
    /// Which of the first body's shapes, and which of the second's, touch: their numbers in the order
    /// in which each body's, or the world's, were added.
    pub shapes: [usize; 2],
}

/// An impulse kept for the next step.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Memory {
    key: Key,
    impulse_n_s: Vec3<World>,
}

impl StateHash for Memory {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.impulse_n_s.hash_state(hasher);
    }
}

/// A scene of bodies, obstacles and ground.
#[derive(Clone, Debug, PartialEq)]
pub struct ContactWorld {
    /// The world itself, and then the bodies.
    movers: Vec<Mover>,
    reaches_m: Vec<f64>,
    colliders: Colliders,
    points: Points,
    memory: Vec<Memory>,
    links: Vec<Link>,
    rests: Rests,
}

impl StateHash for ContactWorld {
    /// What the scene keeps from step to step: the last impulses, in the order of their points
    /// and of the joints, and how long each body has been at rest. The bodies' states are the caller's.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.memory.hash_state(hasher);
        self.links.hash_state(hasher);
        self.rests.hash_state(hasher);
    }
}

impl Default for ContactWorld {
    fn default() -> Self {
        Self::new()
    }
}

/// The body of number `index`; none for the world.
fn name(index: usize) -> Option<BodyId> {
    (index > 0).then_some(BodyId(index))
}

impl ContactWorld {
    /// An empty scene.
    #[must_use]
    pub fn new() -> Self {
        let mut rests = Rests::default();
        rests.add();
        Self {
            movers: vec![Mover::world()],
            reaches_m: vec![0.0],
            colliders: Colliders::new(),
            points: Points::new(),
            memory: Vec::with_capacity(crate::gather::MAX_POINTS),
            links: Vec::new(),
            rests,
        }
    }

    /// Adds a body of one or more shapes.
    ///
    /// # Errors
    ///
    /// [`SceneError::Full`] if there are [`MAX_BODIES`] already.
    pub fn add_body(
        &mut self,
        props: &MassProperties,
        shapes: &[(Fixture, Material)],
    ) -> Result<BodyId, SceneError> {
        let body = self.movers.len();
        if body > MAX_BODIES {
            return Err(SceneError::Full);
        }
        self.movers.push(Mover::new(props));
        self.rests.add();
        for (fixture, material) in shapes {
            self.colliders.add(body, fixture.clone(), *material);
        }
        self.reaches_m.push(self.colliders.reach_m(body));
        Ok(BodyId(body))
    }

    /// Adds a shape that does not move, at `position_m` with the axes `q_wp`: an obstacle, or flat
    /// ground.
    pub fn add_fixed(
        &mut self,
        shape: Shape,
        (position_m, q_wp): (Vec3<World>, Rotation<World, Part>),
        material: Material,
    ) {
        let fixture = Fixture {
            shape,
            position_m: Vec3::from_array(position_m.to_array()),
            q_bp: Rotation::from_unit_quat(q_wp.unit_quat()),
        };
        self.colliders.add_fixed(Surface::Shape(fixture), material);
    }

    /// Adds uneven ground.
    pub fn add_ground(&mut self, ground: HeightField, material: Material) {
        self.colliders.add_fixed(Surface::Ground(ground), material);
    }

    /// Joins two bodies, or a body and the world. A ball joint or a hinge also lets its two bodies
    /// pass through each other. The ends should be where the joint has them: a joint that starts out
    /// of place jumps there in one step.
    ///
    /// # Errors
    ///
    /// A [`SceneError`] if there are [`MAX_JOINTS`] already, or if the joint makes no sense.
    pub fn add_joint(&mut self, ends: [JointEnd; 2], joint: Joint) -> Result<JointId, SceneError> {
        joint.check()?;
        let [one, other] = ends.map(|end| end.body.map_or(0, |body| body.0));
        if one == other {
            return Err(SceneError::SameBody);
        }
        if one.max(other) >= self.movers.len() {
            return Err(SceneError::NoSuchBody);
        }
        let number = self.links.len();
        if number >= MAX_JOINTS {
            return Err(SceneError::JointsFull);
        }
        let link = Link::new([one, other], ends.map(|end| end.at_m), joint);
        if link.is_tight() {
            self.colliders.join(link.bodies);
        }
        self.links.push(link);
        Ok(JointId(number))
    }

    /// What a joint did to its second body in the last step: the impulse, N·s, and the turning
    /// impulse, N·m·s.
    #[must_use]
    pub fn joint_impulses(&self, joint: JointId) -> Option<[Vec3<World>; 2]> {
        self.links.get(joint.0).map(Link::impulses)
    }

    /// Gives a body's next step: where it starts, and where it would end without contacts.
    pub fn place(&mut self, body: BodyId, start: &RigidBodyState, free: &RigidBodyState) {
        if let Some(mover) = self.movers.get_mut(body.0) {
            mover.begin(start, free);
        }
    }

    /// The state of a body at the end of the step.
    #[must_use]
    pub fn state(&self, body: BodyId) -> Option<RigidBodyState> {
        self.movers.get(body.0).map(Mover::end)
    }

    /// What `ray` meets first of the ground and the obstacles; the bodies do not stop it.
    #[must_use]
    pub fn ray_cast(&self, ray: &Ray) -> Option<Hit> {
        self.colliders.ray_cast(ray)
    }

    /// True if a body is asleep.
    #[must_use]
    pub fn is_asleep(&self, body: BodyId) -> bool {
        self.rests.is_asleep(body.0)
    }

    /// The points where something pushed in the last step.
    pub fn touches(&self) -> impl Iterator<Item = Touch> + Clone {
        let pushing = self.points.found.iter().filter(|point| point.is_pushing());
        pushing.map(|point| self.touch(point))
    }

    fn touch(&self, point: &Point) -> Touch {
        let [first, second] = point.bodies;
        let [one, other] = point.key.colliders.map(|own| self.colliders.shape(own));
        let movers = self.movers.get(first).zip(self.movers.get(second));
        Touch {
            first: name(first),
            second: name(second),
            position_m: point.position_m,
            normal: point.normal(),
            impulse_n_s: point.impulse_n_s(),
            approach_m_s: -point.parting_m_s,
            taken_j: movers.map_or(0.0, |(a, b)| point.taken_j([a, b])),
            // A point with the world is named by the body's shape first.
            shapes: if first == 0 {
                [other, one]
            } else {
                [one, other]
            },
        }
    }

    /// Lets everything pass through a body's shape, given by its number in the order in which the body's
    /// were added, or makes it solid again.
    pub fn set_solid(&mut self, body: BodyId, shape: usize, is_solid: bool) {
        self.colliders.set_solid(body.0, shape, is_solid);
    }

    /// Lets two bodies pass through each other for good.
    pub fn let_through(&mut self, one: BodyId, other: BodyId) {
        self.colliders.join([one.0, other.0]);
    }

    /// Gives a body that has lost a part the mass properties `props`, and measures its shapes and its
    /// ends of joints from its new center of mass, which is `by_m` from the old one. Where it is, is
    /// the caller's to say with the next [`ContactWorld::place`].
    pub fn reweigh(&mut self, body: BodyId, props: &MassProperties, by_m: Vec3<Body>) {
        if let Some(mover) = self.movers.get_mut(body.0) {
            mover.reweigh(props);
        }
        self.colliders.recenter(body.0, by_m);
        if let Some(reach_m) = self.reaches_m.get_mut(body.0) {
            *reach_m = self.colliders.reach_m(body.0);
        }
        for link in &mut self.links {
            link.recenter(body.0, by_m);
        }
    }

    /// Finds the impulses of a step of `dt_s`, for all bodies placed before.
    pub fn solve(&mut self, dt_s: f64) -> SolveReport {
        self.colliders.gather(&self.movers, &mut self.points, dt_s);
        let near = self.points.found.iter().map(|point| point.bodies);
        let holding = self
            .links
            .iter()
            .filter(|link| link.is_holding(&self.movers));
        let touching = near.chain(holding.map(|link| link.bodies));
        self.rests
            .wake(&self.movers, &self.reaches_m, &touching, dt_s);
        self.recall();
        let (iterations, residual_m_s) = self.stop(dt_s);
        self.hold();
        let points = &self.points.found;
        self.rests
            .settle(&self.movers, &self.reaches_m, points, dt_s);
        self.keep();
        SolveReport {
            points: self.points.found.len(),
            dropped: self.points.dropped,
            iterations,
            residual_m_s,
            asleep: self.rests.asleep(),
        }
    }

    /// Starts each point from its impulse in the last step, Eq. (CON-8).
    fn recall(&mut self) {
        for point in &mut self.points.found {
            let kept = self
                .memory
                .binary_search_by_key(&point.key, |kept| kept.key);
            if let Some(last) = kept.ok().and_then(|index| self.memory.get(index)) {
                point.start_from(&mut self.movers, last.impulse_n_s);
            }
        }
    }

    /// Keeps the impulses for the next step.
    fn keep(&mut self) {
        self.memory.clear();
        let kept = self.points.found.iter().map(|point| Memory {
            key: point.key,
            impulse_n_s: point.impulse_n_s(),
        });
        self.memory.extend(kept);
    }

    /// Goes over the points and the joints until a pass changes nothing. Gives the passes made and
    /// what the last one changed, m/s.
    fn repeat(
        &mut self,
        phase: Phase,
        mut change: impl FnMut(&mut Point, &mut [Mover]) -> f64,
    ) -> (u32, f64) {
        let rests = &self.rests;
        // Between bodies that sleep nothing changes.
        let is_busy = |bodies: [usize; 2]| {
            let moves = |body: usize| body > 0 && !rests.is_asleep(body);
            bodies.into_iter().any(moves)
        };
        let mut left_m_s = 0.0;
        for pass in 1..=MAX_ITERATIONS {
            let links = self.links.iter_mut().filter(|link| is_busy(link.bodies));
            let joined_m_s = links
                .map(|link| link.solve(&mut self.movers, phase))
                .fold(0.0, larger);
            let points = self.points.found.iter_mut();
            left_m_s = points
                .filter(|point| is_busy(point.bodies))
                .map(|point| change(point, &mut self.movers))
                .fold(joined_m_s, larger);
            if left_m_s.total_cmp(&FOUND_M_S).is_lt() {
                return (pass, left_m_s);
            }
        }
        (MAX_ITERATIONS, left_m_s)
    }

    /// Starts each joint's `phase` from its impulses in the last step.
    fn begin(&mut self, phase: Phase) {
        for link in &mut self.links {
            link.begin(&mut self.movers, phase);
        }
    }

    /// Moves the bodies for `dt_s`, and marks those that something pushed.
    fn travel(&mut self, dt_s: f64) {
        for mover in &mut self.movers {
            mover.travel(dt_s);
        }
        self.mark();
    }

    /// Stops the bodies that would run into each other or leave their joints, moves them, and lets
    /// them bounce.
    fn stop(&mut self, dt_s: f64) -> (u32, f64) {
        if self.points.found.is_empty() && self.links.is_empty() {
            return (0, 0.0);
        }
        let soft = Softness::new(dt_s);
        let reach = Phase::Reach(dt_s);
        self.begin(reach);
        let found = self.repeat(reach, |point, movers| point.solve(movers, Some(soft), dt_s));
        self.travel(dt_s);
        // The speed that removed the overlap is not the bodies' own.
        self.begin(Phase::Settle);
        let relaxed = self.repeat(Phase::Settle, |point, movers| {
            point.solve(movers, None, dt_s)
        });
        let bounced = self.repeat(Phase::Settle, |point, movers| {
            if point.bounces() {
                point.bounce(movers)
            } else {
                0.0
            }
        });
        self.mark();
        let rounds = [found, relaxed, bounced];
        let iterations = rounds.iter().map(|(passes, _)| passes).sum();
        let residuals = rounds.iter().map(|(_, left_m_s)| *left_m_s);
        (iterations, residuals.fold(0.0, larger))
    }

    /// Marks the bodies that something pushes or holds.
    fn mark(&mut self) {
        let points = self.points.found.iter().filter(|point| point.is_pushing());
        let links = self.links.iter().filter(|link| link.is_acting());
        let pushed = points.map(|point| point.bodies);
        for body in pushed.chain(links.map(|link| link.bodies)).flatten() {
            if let Some(mover) = self.movers.get_mut(body) {
                mover.is_pushed = true;
            }
        }
    }

    /// Holds the bodies that sleep.
    fn hold(&mut self) {
        for (body, mover) in self.movers.iter_mut().enumerate() {
            if self.rests.is_asleep(body) {
                mover.hold();
            }
        }
    }
}
