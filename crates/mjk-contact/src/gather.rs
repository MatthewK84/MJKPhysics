//! Finding the points where the bodies of a scene touch each other and the world.

use mjk_math::{Body, Vec3, larger};

use crate::body::Mover;
use crate::bounds::{Bounds, Ray};
use crate::cast::{Hit, ray_cast};
use crate::distance::Placed;
use crate::fixed_tree::FixedTree;
use crate::fixture::Fixture;
use crate::manifold::{Manifold, manifold};
use crate::point::{Key, Point};
use crate::scene::Material;
use crate::shape::Shape;
use crate::terrain::{HeightField, Prism};
use crate::tree::{Leaf, MovingTree};

/// The most points at which the bodies of a scene touch.
pub const MAX_POINTS: usize = 256;

/// How far apart shapes at rest still count as touching, m.
const MARGIN_M: f64 = 1e-3;

/// A shape of a body.
#[derive(Clone, Debug, PartialEq)]
pub struct Collider {
    pub body: usize,
    pub fixture: Fixture,
    pub material: Material,
    /// False while nothing can touch it.
    is_solid: bool,
    leaf: Leaf,
    /// How far it reaches from the body's center of mass, m.
    reach_m: f64,
}

/// What does not move.
#[derive(Clone, Debug, PartialEq)]
pub enum Surface {
    /// A shape, in a fixture on the world itself.
    Shape(Fixture),
    /// Uneven ground.
    Ground(HeightField),
}

#[derive(Clone, Debug, PartialEq)]
struct Fixed {
    surface: Surface,
    material: Material,
}

/// All that can touch.
#[derive(Clone, Debug, PartialEq)]
pub struct Colliders {
    moving: Vec<Collider>,
    tree: MovingTree<usize>,
    fixed: Vec<Fixed>,
    /// The fixed shapes with an end.
    obstacles: FixedTree<usize>,
    /// The fixed surfaces without one: half-spaces and uneven ground.
    grounds: Vec<usize>,
    /// Bodies that a joint holds together, which do not push each other.
    joined: Vec<[usize; 2]>,
    /// Pairs whose boxes touch: two moving colliders.
    pairs: Vec<[usize; 2]>,
    /// Room to meet uneven ground in; it is out while the shapes are met.
    room: Option<Prism>,
}

/// The points found, in the order of their keys.
#[derive(Clone, Debug, PartialEq)]
pub struct Points {
    pub found: Vec<Point>,
    /// The points there was no room for.
    pub dropped: u32,
}

impl Points {
    pub fn new() -> Self {
        Self {
            found: Vec::with_capacity(MAX_POINTS),
            dropped: 0,
        }
    }

    fn clear(&mut self) {
        self.found.clear();
        self.dropped = 0;
    }

    fn add(&mut self, point: &Point) {
        if self.found.len() < MAX_POINTS {
            self.found.push(*point);
        } else {
            self.dropped += 1;
        }
    }

    /// Adds the points of `manifold` between two bodies, whose keys begin with `key`.
    fn add_all(
        &mut self,
        (key, bodies): (Key, [usize; 2]),
        movers: &[Mover],
        manifold: &Manifold,
        material: Material,
    ) {
        let [one, other] = bodies.map(|body| movers.get(body));
        let Some(both) = one.zip(other) else {
            return;
        };
        for contact in manifold.contacts() {
            let key = Key {
                feature: contact.feature,
                ..key
            };
            let touch = (manifold.normal, contact);
            self.add(&Point::new(
                (key, bodies),
                [both.0, both.1],
                touch,
                material,
            ));
        }
    }
}

/// The least box around a fixed surface; none if it has no end.
fn extent(fixed: &Fixed) -> Option<Bounds> {
    match &fixed.surface {
        Surface::Shape(fixture) if fixture.shape != Shape::HalfSpace => {
            Some(on_the_world(fixture).bounds())
        }
        Surface::Shape(_) | Surface::Ground(_) => None,
    }
}

/// The place of a fixture on the world.
fn on_the_world(fixture: &Fixture) -> Placed<'_> {
    fixture.placed(&Mover::world().start)
}

/// How far two bodies may come toward each other in one step, m, and a margin: the points that
/// may touch before it is over, Eq. (CON-3).
fn margin_m(ways_m: [f64; 2]) -> f64 {
    let [one, other] = ways_m;
    one + other + MARGIN_M
}

impl Colliders {
    pub fn new() -> Self {
        Self {
            moving: Vec::new(),
            // The boxes grow with the bodies' speeds, so no further room is needed.
            tree: MovingTree::new(0.0),
            fixed: Vec::new(),
            obstacles: FixedTree::new(Vec::new()),
            grounds: Vec::new(),
            joined: Vec::new(),
            pairs: Vec::with_capacity(MAX_POINTS),
            room: Some(Prism::default()),
        }
    }

    /// Lets two bodies pass through each other: a joint holds them together.
    pub fn join(&mut self, bodies: [usize; 2]) {
        self.joined.push(bodies);
    }

    /// True if two shapes of these bodies can push each other.
    fn may_meet(&self, one: usize, other: usize) -> bool {
        let is_joined = |own: &[usize; 2]| own.contains(&one) && own.contains(&other);
        one != other && !self.joined.iter().any(is_joined)
    }

    /// Fixes a shape to a body.
    pub fn add(&mut self, body: usize, fixture: Fixture, material: Material) {
        self.moving.push(Collider {
            body,
            reach_m: fixture.reach_m(),
            leaf: self.tree.insert(Bounds::default(), self.moving.len()),
            fixture,
            material,
            is_solid: true,
        });
    }

    /// The number of the first shape of `body`: a body's shapes follow each other.
    fn first(&self, body: usize) -> usize {
        self.moving.partition_point(|own| own.body < body)
    }

    /// The number of a collider among the shapes of its body, or of the world.
    pub fn shape(&self, collider: usize) -> usize {
        let fixed = self.moving.len();
        let first = self.moving.get(collider).map(|own| self.first(own.body));
        collider - first.unwrap_or(fixed)
    }

    /// Lets everything pass through the shape of number `shape` of `body`, or makes it solid again.
    pub fn set_solid(&mut self, body: usize, shape: usize, is_solid: bool) {
        let number = self.first(body) + shape;
        let found = self.moving.get_mut(number);
        if let Some(own) = found.filter(|own| own.body == body) {
            own.is_solid = is_solid;
        }
    }

    /// Measures the shapes of `body` from a center of mass that has moved by `by_m`.
    pub fn recenter(&mut self, body: usize, by_m: Vec3<Body>) {
        for own in self.moving.iter_mut().filter(|own| own.body == body) {
            own.fixture.position_m -= by_m;
            own.reach_m = own.fixture.reach_m();
        }
    }

    /// Adds something that does not move.
    pub fn add_fixed(&mut self, surface: Surface, material: Material) {
        self.fixed.push(Fixed { surface, material });
        let extents = self.fixed.iter().map(extent).enumerate();
        let ended = extents.clone();
        self.obstacles = FixedTree::new(
            ended
                .filter_map(|(number, bounds)| Some((bounds?, number)))
                .collect(),
        );
        let endless = extents.filter(|(_, bounds)| bounds.is_none());
        self.grounds = endless.map(|(number, _)| number).collect();
    }

    /// How far a body's shapes reach from its center of mass, m.
    pub fn reach_m(&self, body: usize) -> f64 {
        let own = self.moving.iter().filter(|collider| collider.body == body);
        own.map(|collider| collider.reach_m).fold(0.0, larger)
    }

    /// How far a point of the collider moves in the step, m, at most.
    fn way_m(&self, number: usize, movers: &[Mover], dt_s: f64) -> f64 {
        let collider = self.moving.get(number);
        let mover = collider.and_then(|own| movers.get(own.body).zip(Some(own.reach_m)));
        mover.map_or(0.0, |(body, reach_m)| {
            (body.velocity_m_s.norm() + body.omega_rad_s.norm() * reach_m) * dt_s
        })
    }

    /// Finds the points where the bodies touch or may touch within the step.
    pub fn gather(&mut self, movers: &[Mover], points: &mut Points, dt_s: f64) {
        points.clear();
        for number in 0..self.moving.len() {
            self.place(number, movers, dt_s);
        }
        let mut room = self.room.take().unwrap_or_default();
        for number in 0..self.moving.len() {
            self.meet_world(number, movers, (points, &mut room), dt_s);
        }
        self.room = Some(room);
        let mut pairs = core::mem::take(&mut self.pairs);
        pairs.clear();
        self.tree.pairs(|one, other| {
            pairs.push([one.min(other), one.max(other)]);
        });
        for pair in &pairs {
            self.meet(*pair, movers, points, dt_s);
        }
        self.pairs = pairs;
        points.found.sort_unstable_by_key(|point| point.key);
    }

    /// Moves a collider's box to where it is, as large as it may move.
    fn place(&mut self, number: usize, movers: &[Mover], dt_s: f64) {
        let way_m = self.way_m(number, movers, dt_s) + MARGIN_M;
        let Some(collider) = self.moving.get(number) else {
            return;
        };
        if let Some(mover) = movers.get(collider.body) {
            let bounds = collider.fixture.placed(&mover.start).bounds();
            let grown = bounds.grown(Vec3::new(way_m, way_m, way_m));
            self.tree.update(collider.leaf, &grown);
        }
    }

    /// The points between a moving collider and what does not move.
    fn meet_world(
        &self,
        number: usize,
        movers: &[Mover],
        (points, room): (&mut Points, &mut Prism),
        dt_s: f64,
    ) {
        let Some(collider) = self.moving.get(number).filter(|own| own.is_solid) else {
            return;
        };
        let Some(mover) = movers.get(collider.body) else {
            return;
        };
        let shape = collider.fixture.placed(&mover.start);
        let far_m = margin_m([self.way_m(number, movers, dt_s), 0.0]);
        let near = shape.bounds().grown(Vec3::new(far_m, far_m, far_m));
        let mut touch = |other: usize| {
            let Some(fixed) = self.fixed.get(other) else {
                return;
            };
            let material = collider.material.with(fixed.material);
            let mut add = |part: usize, found: &Manifold| {
                let key = Key {
                    // The world's colliders follow the bodies'.
                    colliders: [number, self.moving.len() + other],
                    part,
                    ..Key::default()
                };
                points.add_all((key, [0, collider.body]), movers, found, material);
            };
            match &fixed.surface {
                Surface::Shape(own) => manifold(&on_the_world(own), &shape, far_m)
                    .iter()
                    .for_each(|found| add(0, found)),
                Surface::Ground(ground) => ground
                    .manifolds(&shape, far_m, room)
                    .for_each(|(part, found)| add(part, &found)),
            }
        };
        self.grounds.iter().for_each(|other| touch(*other));
        self.obstacles.near(&near, touch);
    }

    /// What `ray` meets first of all that does not move.
    pub fn ray_cast(&self, ray: &Ray) -> Option<Hit> {
        let mut first: Option<Hit> = None;
        // What is left of the ray up to the nearest hit so far.
        let mut left = *ray;
        let mut meet = |number: usize| {
            let met = self.fixed.get(number).and_then(|own| match &own.surface {
                Surface::Shape(shape) => ray_cast(&left, &on_the_world(shape)),
                Surface::Ground(ground) => ground.ray_cast(&left),
            });
            if let Some(hit) = met {
                left.length_m = hit.distance_m;
                first = Some(hit);
            }
        };
        self.grounds.iter().for_each(|number| meet(*number));
        self.obstacles.along(ray, meet);
        first
    }

    /// The points between two moving colliders of different bodies.
    fn meet(&self, colliders: [usize; 2], movers: &[Mover], points: &mut Points, dt_s: f64) {
        let [one, other] =
            colliders.map(|number| self.moving.get(number).filter(|own| own.is_solid));
        let Some((one, other)) = one
            .zip(other)
            .filter(|(a, b)| self.may_meet(a.body, b.body))
        else {
            return;
        };
        let bodies = [one.body, other.body];
        let [mover_one, mover_other] = bodies.map(|body| movers.get(body));
        let Some((mover_one, mover_other)) = mover_one.zip(mover_other) else {
            return;
        };
        let far_m = margin_m(colliders.map(|number| self.way_m(number, movers, dt_s)));
        let shape_one = one.fixture.placed(&mover_one.start);
        let shape_other = other.fixture.placed(&mover_other.start);
        if let Some(found) = manifold(&shape_one, &shape_other, far_m) {
            let key = Key {
                colliders,
                ..Key::default()
            };
            let material = one.material.with(other.material);
            points.add_all((key, bodies), movers, &found, material);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Colliders, Fixed, Key, MARGIN_M, Points, Surface, extent, margin_m};
    use crate::point::tests::ball;
    use crate::{Bounds, Fixture, HeightField, Material, Shape};
    use mjk_math::{Rotation, Vec3};

    const DT_S: f64 = 1e-3;
    const PLAIN: Material = Material {
        friction: 0.5,
        restitution: 0.0,
        spring: None,
    };

    fn sphere(radius_m: f64, at_m: [f64; 3]) -> Fixture {
        Fixture {
            shape: Shape::sphere(radius_m).expect("a sphere"),
            position_m: Vec3::from_array(at_m),
            q_bp: Rotation::identity(),
        }
    }

    /// Two bodies: one of two balls, and one of a single ball.
    fn two_bodies() -> Colliders {
        let mut colliders = Colliders::new();
        colliders.add(1, sphere(0.1, [0.3, 0.0, 0.0]), PLAIN);
        colliders.add(1, sphere(0.1, [-0.9, 0.0, 0.0]), PLAIN);
        colliders.add(2, sphere(0.2, [0.0, 0.0, 0.0]), PLAIN);
        colliders
    }

    #[test]
    fn only_what_has_an_end_has_a_box() {
        let round = Surface::Shape(sphere(0.5, [1.0, 2.0, 3.0]));
        let fixed = |surface: Surface| Fixed {
            surface,
            material: PLAIN,
        };
        let wanted = Bounds {
            low_m: Vec3::new(0.5, 1.5, 2.5),
            high_m: Vec3::new(1.5, 2.5, 3.5),
        };
        assert_eq!(extent(&fixed(round)), Some(wanted));
        let mut endless = sphere(0.5, [0.0; 3]);
        endless.shape = Shape::HalfSpace;
        assert_eq!(extent(&fixed(Surface::Shape(endless))), None);
        let ground = HeightField::new(Vec3::zero(), 1.0, [2, 2], &[0.0; 4]).expect("ground");
        assert_eq!(extent(&fixed(Surface::Ground(ground))), None);
    }

    #[test]
    fn the_margin_is_as_far_as_the_bodies_come() {
        assert!((margin_m([0.2, 0.3]) - 0.5 - MARGIN_M).abs() < 1e-15);
        let colliders = two_bodies();
        assert!((colliders.reach_m(1) - 1.0).abs() < 1e-15);
        assert!((colliders.reach_m(2) - 0.2).abs() < 1e-15);
        let mut turning = ball(Vec3::new(3.0, 0.0, 0.0));
        turning.omega_rad_s = Vec3::new(0.0, 0.0, 5.0);
        let movers = [turning; 3];
        // 3 m/s, and 5 rad/s at 0.4 m.
        assert!((colliders.way_m(0, &movers, 0.1) - 0.5).abs() < 1e-15);
    }

    /// Bodies far apart are not even tried, and each point is named by what touches.
    #[test]
    fn points_are_named_by_what_touches() {
        let mut colliders = two_bodies();
        let flat = sphere(0.1, [0.0; 3]);
        let half_space = Fixture {
            shape: Shape::HalfSpace,
            ..flat
        };
        colliders.add_fixed(Surface::Shape(half_space), PLAIN);
        colliders.add_fixed(Surface::Shape(sphere(0.1, [0.3, 0.0, 0.05])), PLAIN);
        let ground = HeightField::new(Vec3::new(-0.8, -0.3, 0.0), 1.0, [2, 2], &[0.0; 4]);
        colliders.add_fixed(Surface::Ground(ground.expect("ground")), PLAIN);
        let mut movers = [ball(Vec3::zero()); 3];
        let mut points = Points::new();
        colliders.gather(&movers, &mut points, DT_S);
        let mut near: Vec<[usize; 2]> = Vec::new();
        colliders.tree.pairs(|one, other| near.push([one, other]));
        assert_eq!(near.len(), 1, "{near:?}");
        let named: Vec<Key> = points.found.iter().map(|point| point.key).collect();
        assert!(named.is_sorted() && named.windows(2).all(|pair| pair.first() != pair.last()));
        let mut touching: Vec<_> = named.iter().map(|key| (key.colliders, key.part)).collect();
        touching.dedup();
        // The two bodies; then each ball with the plane, the fixed ball and the ground, which
        // number on after the three that move. The last ball is over the ground's second half.
        let wanted = [
            ([0, 2], 0),
            ([0, 3], 0),
            ([0, 4], 0),
            ([1, 3], 0),
            ([2, 3], 0),
        ];
        assert_eq!(
            touching.split_last(),
            Some((&([2, 5], 1), wanted.as_slice()))
        );
        for place in &mut movers {
            place.start.position_m = Vec3::new(9.0, 9.0, -9.0);
        }
        colliders.gather(&movers, &mut points, DT_S);
        assert!(points.found.iter().all(|point| point.bodies == [1, 2]));
    }
}
