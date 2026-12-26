//! What a ray meets first, or a shape that moves along one
//! ([#56](https://github.com/MatthewK84/MJKPhysics/issues/56)): for rangefinders and for cameras
//! that must not pass through walls.

use mjk_math::{Part, Vec3, World, smaller};

use crate::bounds::Ray;
use crate::distance::{Placed, Separation, distance};
use crate::hull::ConvexHull;
use crate::shape::Shape;
use crate::sweep::advance;

/// Where a ray meets a shape.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    /// How far along the ray, m; zero if it starts inside.
    pub distance_m: f64,
    /// The surface's outward unit normal there; against the ray if it starts inside.
    pub normal: Vec3<World>,
}

/// A ray in a shape's own axes: its start and its direction.
type Line = [Vec3<Part>; 2];

/// Where a line from outside enters a convex shape, m along it, and the normal there.
type Entry = (f64, Vec3<Part>);

/// True if a point lies in the shape.
fn holds(shape: &Shape, point: Vec3<Part>) -> bool {
    match shape {
        Shape::Round(round) => {
            let z = point.z.clamp(-round.half_m(), round.half_m());
            (point - Vec3::new(0.0, 0.0, z)).norm() <= round.radius_m()
        }
        Shape::Hull(hull) => {
            let mut heights = hull
                .faces()
                .iter()
                .map(|face| face.normal.dot(point) - face.offset_m);
            heights.all(|height| height <= 0.0)
        }
        Shape::HalfSpace => point.z >= 0.0,
    }
}

/// The entry into the ground, whose surface is the plane of `x` and `y`: behind the start if the
/// line leads up, and nowhere if it is level.
fn into_ground([origin, along]: Line) -> Entry {
    (-origin.z / along.z, Vec3::new(0.0, 0.0, -1.0))
}

/// The entry into a hull, Eq. (COL-15): through the last of the planes that the line enters, if it
/// has left none by then.
fn into_hull([origin, along]: Line, hull: &ConvexHull) -> Option<Entry> {
    let mut entry: Option<Entry> = None;
    let mut leaves = f64::INFINITY;
    for face in hull.faces() {
        let height = face.normal.dot(origin) - face.offset_m;
        let fall = -along.dot(face.normal);
        let at = height / fall;
        if fall > 0.0 {
            let later = entry.is_none_or(|(last, _)| at.total_cmp(&last).is_gt());
            entry = if later {
                Some((at, face.normal))
            } else {
                entry
            };
        } else if fall < 0.0 {
            leaves = smaller(leaves, at);
        } else if height.total_cmp(&0.0).is_gt() {
            return None;
        }
    }
    entry.filter(|(at, _)| *at <= leaves)
}

/// The entry into a sphere, Eq. (COL-16), of a line that starts at `from` its center.
fn into_sphere([from, along]: Line, radius_m: f64) -> Option<Entry> {
    let nearest = -from.dot(along);
    let beside = from + along * nearest;
    let half = (radius_m * radius_m - beside.norm_squared()).sqrt();
    let at = nearest - half;
    // Past the sphere's rim the root is not a number.
    (!at.is_nan()).then(|| (at, (from + along * at) / radius_m))
}

/// The entry into a capsule: into its cylinder between the half-spheres, or into one of those.
fn into_round(line: Line, half_m: f64, radius_m: f64) -> Option<Entry> {
    let [origin, along] = line;
    let flat = |v: Vec3<Part>| Vec3::new(v.x, v.y, 0.0);
    let speed = flat(along).norm();
    let side = into_sphere([flat(origin), flat(along) / speed], radius_m)
        .map(|(at, normal)| (at / speed, normal))
        .filter(|(at, _)| (origin.z + along.z * at).abs() <= half_m);
    let ends = [origin.z - half_m, origin.z + half_m]
        .map(|z| into_sphere([Vec3::new(origin.x, origin.y, z), along], radius_m));
    let entries = ends.into_iter().chain([side]).flatten();
    entries.min_by(|(one, _), (other, _)| one.total_cmp(other))
}

/// Where `ray` first meets `placed`; none if it does not.
#[must_use]
pub fn ray_cast(ray: &Ray, placed: &Placed<'_>) -> Option<Hit> {
    let own = placed.q_wp.inverse();
    let origin = own.rotate(ray.origin_m - placed.position_m);
    if holds(placed.shape, origin) {
        return Some(Hit::at_once(ray));
    }
    let line = [origin, own.rotate(ray.direction)];
    let (distance_m, normal) = match placed.shape {
        Shape::Round(round) => into_round(line, round.half_m(), round.radius_m()),
        Shape::Hull(hull) => into_hull(line, hull),
        Shape::HalfSpace => Some(into_ground(line)),
    }?;
    (0.0..=ray.length_m).contains(&distance_m).then(|| Hit {
        distance_m,
        normal: placed.q_wp.rotate(normal),
    })
}

impl Hit {
    /// Where a ray that starts inside a solid meets it.
    pub(crate) fn at_once(ray: &Ray) -> Self {
        Self {
            distance_m: 0.0,
            normal: -ray.direction,
        }
    }
}

/// Where `shape` first touches `target` as it moves along the unit vector `direction` for up to
/// `length_m` without turning: how far it has come, m, and the two shapes' separation there.
#[must_use]
pub fn shape_cast(
    shape: &Placed<'_>,
    direction: Vec3<World>,
    length_m: f64,
    target: &Placed<'_>,
) -> Option<(f64, Separation)> {
    let apart = |come_m: f64| {
        let there = Placed {
            position_m: shape.position_m + direction * come_m,
            ..*shape
        };
        distance(&there, target)
    };
    advance(apart, |normal| direction.dot(normal), length_m)
}
