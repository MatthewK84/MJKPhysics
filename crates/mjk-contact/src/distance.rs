//! The signed distance between two placed shapes ([#55](https://github.com/MatthewK84/MJKPhysics/issues/55)),
//! Eqs. (COL-1) to (COL-7).
//!
//! Round shapes against each other and anything against a half-space have closed forms. Every other
//! pair goes through GJK while the cores are apart and through EPA once they overlap. The
//! radii of round shapes come on top, so two shapes whose radii alone overlap are still a distance
//! problem.

use mjk_math::{Part, Rotation, Vec3, World};

use crate::bounds::Bounds;
use crate::shape::Shape;
use crate::simplex::{Simplex, Vertex};
use crate::{epa, gjk};

/// Cores closer than this have no direction between them, m.
const COINCIDENT_M: f64 = 1e-12;

/// A shape and where it is.
#[derive(Clone, Copy, Debug)]
pub struct Placed<'a> {
    /// The shape.
    pub shape: &'a Shape,
    /// Its origin, world axes, m.
    pub position_m: Vec3<World>,
    /// Its part axes in the world.
    pub q_wp: Rotation<World, Part>,
}

/// How far apart two shapes are, or how deep in each other.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Separation {
    /// The distance between the surfaces, m; negative by the depth if they overlap. Two half-spaces
    /// are never told apart: infinite.
    pub distance_m: f64,
    /// The unit vector from the first shape to the second. Moving the second along it by the
    /// depth, and no shorter way, parts two shapes that overlap.
    pub normal: Vec3<World>,
    /// The first shape's point nearest to the second or deepest in it, m.
    pub on_a_m: Vec3<World>,
    /// The second shape's.
    pub on_b_m: Vec3<World>,
}

impl Separation {
    /// The same with the shapes' roles changed.
    #[must_use]
    pub fn flipped(&self) -> Self {
        Self {
            distance_m: self.distance_m,
            normal: -self.normal,
            on_a_m: self.on_b_m,
            on_b_m: self.on_a_m,
        }
    }

    /// Never near.
    const fn never() -> Self {
        Self {
            distance_m: f64::INFINITY,
            normal: Vec3::new(0.0, 0.0, 1.0),
            on_a_m: Vec3::zero(),
            on_b_m: Vec3::zero(),
        }
    }
}

impl Placed<'_> {
    /// The point of the core farthest along `direction`, m, relative to the shape's origin.
    fn core_support_m(&self, direction: Vec3<World>) -> Vec3<World> {
        let own = self.q_wp.inverse().rotate(direction);
        self.q_wp.rotate(self.shape.core_support_m(own))
    }

    /// How far the shape reaches along the unit vector `direction` from the world's origin, m.
    #[must_use]
    pub fn reach_m(&self, direction: Vec3<World>) -> f64 {
        if matches!(self.shape, Shape::HalfSpace) {
            return f64::INFINITY;
        }
        let farthest = self.position_m + self.core_support_m(direction);
        direction.dot(farthest) + self.shape.radius_m()
    }

    /// The least box along the world's axes that holds the shape; without end for a half-space.
    #[must_use]
    pub fn bounds(&self) -> Bounds {
        let far = |side: f64| {
            Vec3::new(
                side * self.reach_m(Vec3::new(side, 0.0, 0.0)),
                side * self.reach_m(Vec3::new(0.0, side, 0.0)),
                side * self.reach_m(Vec3::new(0.0, 0.0, side)),
            )
        };
        Bounds {
            low_m: far(-1.0),
            high_m: far(1.0),
        }
    }

    /// The outward normal of a half-space: up out of the ground.
    pub(crate) fn up(&self) -> Vec3<World> {
        self.q_wp.rotate(Vec3::new(0.0, 0.0, -1.0))
    }
}

/// Two shapes' cores, seen from the origin of the first: positions near zero lose the least.
struct Pair<'a> {
    a: &'a Placed<'a>,
    b: &'a Placed<'a>,
    offset_m: Vec3<World>,
}

impl<'a> Pair<'a> {
    fn new(a: &'a Placed<'a>, b: &'a Placed<'a>) -> Self {
        Self {
            a,
            b,
            offset_m: b.position_m - a.position_m,
        }
    }

    /// The point of the cores' difference farthest along `direction`, Eq. (COL-2).
    fn support(&self, direction: Vec3<World>) -> Vertex {
        let on_a_m = self.a.core_support_m(direction);
        let other_m = self.offset_m + self.b.core_support_m(-direction);
        Vertex {
            apart_m: on_a_m - other_m,
            on_a_m,
        }
    }

    /// The shapes' separation from their cores', Eq. (COL-6): `core_m` along `normal` from the
    /// first core's point `on_a_m`.
    fn grown(&self, core_m: f64, normal: Vec3<World>, on_a_m: Vec3<World>) -> Separation {
        let (one_m, other_m) = (self.a.shape.radius_m(), self.b.shape.radius_m());
        let from = self.a.position_m + on_a_m;
        Separation {
            distance_m: core_m - one_m - other_m,
            normal,
            on_a_m: from + normal * one_m,
            on_b_m: from + normal * (core_m - other_m),
        }
    }

    /// The separation when the cores' nearest points are those of `nearest`, unless the cores
    /// touch.
    fn apart(&self, nearest: &Vertex) -> Option<Separation> {
        let core_m = nearest.apart_m.norm();
        core_m
            .total_cmp(&COINCIDENT_M)
            .is_gt()
            .then(|| self.grown(core_m, -nearest.apart_m / core_m, nearest.on_a_m))
    }
}

/// The separation of `a` and `b`, Eq. (COL-7) for a half-space and else by their cores.
#[must_use]
pub fn distance(a: &Placed<'_>, b: &Placed<'_>) -> Separation {
    match (a.shape, b.shape) {
        (Shape::HalfSpace, Shape::HalfSpace) => Separation::never(),
        (_, Shape::HalfSpace) => above(a, b),
        (Shape::HalfSpace, _) => above(b, a).flipped(),
        (Shape::Round(_), Shape::Round(_)) => between_rounds(a, b),
        _ => general_distance(a, b),
    }
}

/// The separation of `a` and `b` by GJK and EPA alone, without a closed form. Neither may be a
/// half-space, and one must be a hull if their cores can touch.
#[must_use]
pub fn general_distance(a: &Placed<'_>, b: &Placed<'_>) -> Separation {
    let pair = Pair::new(a, b);
    let support = |direction: Vec3<World>| pair.support(direction);
    let apart = pair.apart(&gjk::nearest(&support, pair.offset_m));
    let overlap = || {
        let found = epa::overlap(&support)?;
        Some(pair.grown(-found.depth_m, found.normal, found.on_a_m))
    };
    apart.or_else(overlap).unwrap_or_else(Separation::never)
}

/// The separation of `shape` from the half-space `ground`, Eq. (COL-7).
fn above(shape: &Placed<'_>, ground: &Placed<'_>) -> Separation {
    let up = ground.up();
    let lowest_m = shape.position_m + shape.core_support_m(-up) - up * shape.shape.radius_m();
    let distance_m = (lowest_m - ground.position_m).dot(up);
    Separation {
        distance_m,
        normal: -up,
        on_a_m: lowest_m,
        on_b_m: lowest_m - up * distance_m,
    }
}

/// The separation of two spheres or capsules. The difference of their segments is a parallelogram,
/// and its nearest point to the origin lies in one of its halves.
fn between_rounds(a: &Placed<'_>, b: &Placed<'_>) -> Separation {
    let pair = Pair::new(a, b);
    let axis = |shape: &Placed<'_>| shape.q_wp.rotate(Vec3::new(0.0, 0.0, 1.0));
    let (one, other) = (axis(a), axis(b));
    let (half_a, half_b) = (one * half_m(a.shape), other * half_m(b.shape));
    let corner = |on_a_m: Vec3<World>, on_b_m: Vec3<World>| Vertex {
        apart_m: on_a_m - (pair.offset_m + on_b_m),
        on_a_m,
    };
    let diagonal = [corner(half_a, -half_b), corner(-half_a, half_b)];
    let nearest = [corner(half_a, half_b), corner(-half_a, -half_b)]
        .map(|tip| Simplex::new(diagonal.into_iter().chain([tip])).nearest())
        .map(|half| half.vertex)
        .into_iter()
        .min_by(|first, second| first.apart_m.norm().total_cmp(&second.apart_m.norm()))
        .unwrap_or_default();
    pair.apart(&nearest).unwrap_or_else(|| {
        // Crossed segments part along the line across both, segments in line any way across them.
        let down = Vec3::new(0.0, 0.0, 1.0);
        let across = [one.cross(other), one.cross(down), Vec3::new(1.0, 0.0, 0.0)];
        let normal = across.into_iter().find_map(Vec3::normalized);
        pair.grown(0.0, normal.unwrap_or(down), nearest.on_a_m)
    })
}

/// Half the length of a round shape's segment, m.
const fn half_m(shape: &Shape) -> f64 {
    match shape {
        Shape::Round(round) => round.half_m(),
        Shape::Hull(_) | Shape::HalfSpace => 0.0,
    }
}
