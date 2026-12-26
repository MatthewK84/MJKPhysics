//! How deep two convex cores overlap, Eq. (COL-5), after van den Bergen: a polyhedron inside the
//! difference of the cores is grown at its side nearest the origin until that side is part of the
//! difference's surface.
//!
//! The polyhedron starts as any tetrahedron with a volume. The origin may lie outside it: a side
//! that has the origin in front of it is at a negative distance, so it is the nearest and is grown
//! first.

use mjk_math::{Vec3, World};

use crate::simplex::{Simplex, Vertex};

/// The most corners the polyhedron grows to; a million random pairs needed up to 20.
const MAX_CORNERS: usize = 64;

/// The most sides of a closed polyhedron of triangles with that many corners: twice as many less
/// four.
const MAX_SIDES: usize = 124;

/// The tilt given to every direction, so that of several points equally far along it, which may lie
/// on one line, a corner of the difference is found.
const TILT: Vec3<World> = Vec3::new(5.1e-11, 7.3e-11, 3.7e-11);

/// The least growth that counts, m.
const GROWTH_M: f64 = 1e-10;

/// How far in front of a side a point must lie to see it, m: more than rounding, less than the least
/// growth.
const SEEN_M: f64 = 1e-11;

/// A triangle of the polyhedron's surface, counterclockwise from outside.
#[derive(Clone, Copy, Debug)]
struct Side {
    /// Its corners among the surface's.
    corners: [usize; 3],
    normal: Vec3<World>,
    distance_m: f64,
}

/// The overlap: the way out that is shortest.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Overlap {
    /// The direction in which the second core leaves the first by the shortest way.
    pub normal: Vec3<World>,
    /// How far it must go, m.
    pub depth_m: f64,
    /// The first core's point that is deepest in the second, m.
    pub on_a_m: Vec3<World>,
}

/// A closed surface of triangles, in a fixed amount of memory.
struct Surface {
    corners: [Vertex; MAX_CORNERS],
    count: usize,
    sides: [Option<Side>; MAX_SIDES],
}

/// A tetrahedron inside the difference: two points far apart, one far from their line and one far
/// from the plane of the three. `None` if the difference has no volume.
fn tetrahedron(support: &impl Fn(Vec3<World>) -> Vertex) -> Option<[Vertex; 4]> {
    let forward = Vec3::new(1.0, 0.0, 0.0);
    let (first, second) = (support(forward), support(-forward));
    // The one of two points that is farther from the first two along a direction.
    let farthest = |direction: Vec3<World>| {
        let reach = |vertex: &Vertex| (vertex.apart_m - first.apart_m).dot(direction).abs();
        let ends = [support(direction), support(-direction)];
        ends.into_iter()
            .max_by(|one, other| reach(one).total_cmp(&reach(other)))
    };
    let along = second.apart_m - first.apart_m;
    let aside = [Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)].map(|axis| axis.cross(along));
    let widest = aside
        .into_iter()
        .max_by(|one, other| one.norm().total_cmp(&other.norm()))?;
    let third = farthest(widest.normalized()?)?;
    let plane = along.cross(third.apart_m - first.apart_m).normalized()?;
    let last = farthest(plane)?;
    // Counterclockwise from outside: the last corner lies behind the first three.
    let height_m = (last.apart_m - first.apart_m).dot(plane);
    Some(if height_m.is_sign_positive() {
        [first, third, second, last]
    } else {
        [first, second, third, last]
    })
}

/// The edges of a side in order.
const fn edges([a, b, c]: [usize; 3]) -> [[usize; 2]; 3] {
    [[a, b], [b, c], [c, a]]
}

impl Surface {
    /// The surface of a tetrahedron whose last corner lies behind the side of the first three.
    fn new(tetrahedron: [Vertex; 4]) -> Self {
        let mut surface = Self {
            corners: [Vertex::default(); MAX_CORNERS],
            count: 0,
            sides: [None; MAX_SIDES],
        };
        for corner in tetrahedron {
            surface.add(corner);
        }
        let first = [[0, 1, 2], [0, 3, 1], [1, 3, 2], [2, 3, 0]].map(|side| surface.side(side));
        for (slot, side) in surface.sides.iter_mut().zip(first) {
            *slot = Some(side);
        }
        surface
    }

    /// Keeps `corner`, and gives its number.
    fn add(&mut self, corner: Vertex) -> usize {
        let number = self.count;
        if let Some(slot) = self.corners.get_mut(number) {
            *slot = corner;
            self.count += 1;
        }
        number
    }

    /// The vertices of three corners.
    fn vertices(&self, corners: [usize; 3]) -> [Vertex; 3] {
        corners.map(|number| self.corners.get(number).copied().unwrap_or_default())
    }

    /// The side with these corners; one without an area faces nowhere, infinitely far away, so
    /// that it is never grown or seen but still closes the surface.
    fn side(&self, corners: [usize; 3]) -> Side {
        let [a, b, c] = self.vertices(corners).map(|corner| corner.apart_m);
        let normal = (b - a).cross(c - a).normalized();
        Side {
            corners,
            normal: normal.unwrap_or_default(),
            distance_m: normal.map_or(f64::INFINITY, |normal| normal.dot(a)),
        }
    }

    /// The side whose plane is nearest the origin.
    fn nearest(&self) -> Option<&Side> {
        let sides = self.sides.iter().flatten();
        sides.min_by(|one, other| one.distance_m.total_cmp(&other.distance_m))
    }

    /// The side with the point nearest the origin, and that point. Of several sides in one plane,
    /// one holds it.
    fn foot(&self) -> Option<(&Side, Vertex)> {
        let feet = self.sides.iter().flatten().map(|side| {
            let simplex = Simplex::new(self.vertices(side.corners));
            (side, simplex.nearest().vertex)
        });
        let far = |vertex: &Vertex| vertex.apart_m.norm();
        feet.min_by(|(_, one), (_, other)| far(one).total_cmp(&far(other)))
    }

    /// Adds `corner`: the sides that it sees make way for new ones from their outline to it.
    fn grow(&mut self, corner: Vertex) {
        let number = self.add(corner);
        let sees = |side: &Side| {
            let height_m = side.normal.dot(corner.apart_m) - side.distance_m;
            height_m.total_cmp(&SEEN_M).is_gt()
        };
        let mut outline = [None; MAX_SIDES];
        for side in self.sides.iter().flatten().filter(|side| sees(side)) {
            for edge in edges(side.corners) {
                toggle(&mut outline, edge);
            }
        }
        for slot in &mut self.sides {
            *slot = slot.filter(|side| !sees(side));
        }
        for [a, b] in outline.into_iter().flatten() {
            let side = self.side([a, b, number]);
            if let Some(slot) = self.sides.iter_mut().find(|slot| slot.is_none()) {
                *slot = Some(side);
            }
        }
    }
}

/// Adds `edge` to `outline`, or takes out the same edge walked the other way: the side beyond it
/// is gone too.
fn toggle(outline: &mut [Option<[usize; 2]>], [a, b]: [usize; 2]) {
    if let Some(slot) = outline.iter_mut().find(|slot| **slot == Some([b, a])) {
        *slot = None;
    } else if let Some(slot) = outline.iter_mut().find(|slot| slot.is_none()) {
        *slot = Some([a, b]);
    }
}

/// How deep two cores overlap whose difference has its farthest points at `support`; `None` if the
/// difference has no volume.
pub fn overlap(support: &impl Fn(Vec3<World>) -> Vertex) -> Option<Overlap> {
    let tilted = |direction: Vec3<World>| support(direction + TILT);
    let mut surface = Surface::new(tetrahedron(&tilted)?);
    for _ in 4..MAX_CORNERS {
        let side = surface.nearest()?;
        let next = tilted(side.normal);
        let growth_m = side.normal.dot(next.apart_m) - side.distance_m;
        if growth_m.total_cmp(&GROWTH_M).is_lt() {
            break;
        }
        surface.grow(next);
    }
    let (side, foot) = surface.foot()?;
    Some(Overlap {
        normal: side.normal,
        depth_m: side.distance_m,
        on_a_m: foot.on_a_m,
    })
}

#[cfg(test)]
mod tests {
    use super::{MAX_CORNERS, MAX_SIDES, Surface, tetrahedron};
    use crate::simplex::Vertex;
    use mjk_math::{Vec3, World};

    #[test]
    fn there_is_room_for_every_side() {
        assert_eq!(MAX_SIDES, 2 * MAX_CORNERS - 4);
    }

    /// Whichever way the last corner lies, every side of the first tetrahedron faces away from its
    /// middle.
    #[test]
    fn the_first_tetrahedron_faces_outward() {
        let corners: [Vec3<World>; 4] = [
            Vec3::new(3.0, 0.1, 0.0),
            Vec3::new(-3.0, 0.0, 0.2),
            Vec3::new(0.3, 4.0, 1.0),
            Vec3::new(0.1, 1.0, 5.0),
        ];
        for (mirror, shift) in [
            (1.0, 0.0),
            (-1.0, 0.0),
            (1.0, 20.0),
            (-1.0, 20.0),
            (1.0, -20.0),
        ] {
            let support = |direction: Vec3<World>| {
                let ends = corners
                    .map(|corner| Vec3::new(corner.x, corner.y * mirror + shift, corner.z + shift));
                let height = |end: &Vec3<World>| direction.dot(*end);
                let farthest = ends
                    .into_iter()
                    .max_by(|a, b| height(a).total_cmp(&height(b)));
                Vertex {
                    apart_m: farthest.unwrap(),
                    on_a_m: Vec3::zero(),
                }
            };
            let first = tetrahedron(&support).unwrap();
            let sum = first
                .iter()
                .fold(Vec3::zero(), |sum, corner| sum + corner.apart_m);
            for side in Surface::new(first).sides.iter().flatten() {
                assert!(side.normal.dot(sum * 0.25) < side.distance_m, "{side:?}");
            }
        }
    }
}
