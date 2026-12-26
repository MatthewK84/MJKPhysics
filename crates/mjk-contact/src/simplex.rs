//! The point nearest the origin on a point, segment, triangle or tetrahedron, Eq. (COL-4), by
//! trying each of its parts.
//!
//! The nearest point is the foot of the perpendicular on the part it lies in, so it is the nearest
//! of the feet that lie inside their part. Trying them all needs no case for a simplex that is
//! nearly flat: a part without an area or a volume is passed over, and its corners remain.

use std::cmp::Ordering;

use mjk_math::{Vec3, World};

/// A point of the difference of two shapes, Eq. (COL-2), and the first shape's point behind it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vertex {
    /// The first shape's point minus the second's, m.
    pub apart_m: Vec3<World>,
    /// The first shape's point, m.
    pub on_a_m: Vec3<World>,
}

/// The corners of each edge and side of a tetrahedron. Those past the last corner of a smaller
/// simplex are passed over.
const EDGES: [[usize; 2]; 6] = [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]];
const SIDES: [[usize; 3]; 4] = [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]];

/// Up to four vertices.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Simplex {
    slots: [Option<Vertex>; 4],
}

/// The nearest point, and what is left of the simplex: the part it lies in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nearest {
    /// The point, as a vertex.
    pub vertex: Vertex,
    /// The part of the simplex that holds it.
    pub part: Simplex,
}

/// The share of each corner in the foot of the perpendicular on the segment; `None` if it has no
/// length or the foot lies outside.
fn on_edge([a, b]: [Vec3<World>; 2]) -> Option<[f64; 2]> {
    let along = b - a;
    let share = -a.dot(along) / along.norm_squared();
    (0.0..=1.0).contains(&share).then_some([1.0 - share, share])
}

/// The share of each corner in the foot of the perpendicular on the triangle; `None` if it has no
/// area or the foot lies outside.
fn on_side([a, b, c]: [Vec3<World>; 3]) -> Option<[f64; 3]> {
    let normal = (b - a).cross(c - a);
    let area = normal.norm_squared();
    let shares = [b.cross(c), c.cross(a), a.cross(b)].map(|part| normal.dot(part) / area);
    inside(shares)
}

/// True if the tetrahedron has a volume and the origin inside: the four that the origin makes with
/// its sides turn the same way.
fn encloses([a, b, c, d]: [Vec3<World>; 4]) -> bool {
    let parts = [
        b.dot(c.cross(d)),
        -a.dot(c.cross(d)),
        a.dot(b.cross(d)),
        -a.dot(b.cross(c)),
    ];
    let turns = parts.map(|part| part.total_cmp(&0.0));
    turns == [Ordering::Greater; 4] || turns == [Ordering::Less; 4]
}

/// `shares` if every one is finite and none is negative.
fn inside<const N: usize>(shares: [f64; N]) -> Option<[f64; N]> {
    let whole = 0.0..=f64::MAX;
    shares
        .iter()
        .all(|share| whole.contains(share))
        .then_some(shares)
}

impl Simplex {
    /// The simplex of `vertices`, of which there may be up to four.
    pub fn new(vertices: impl IntoIterator<Item = Vertex>) -> Self {
        let mut simplex = Self::default();
        for (slot, vertex) in simplex.slots.iter_mut().zip(vertices) {
            *slot = Some(vertex);
        }
        simplex
    }

    /// The vertices, in order.
    pub fn vertices(&self) -> impl Iterator<Item = &Vertex> {
        self.slots.iter().flatten()
    }

    /// The simplex with `vertex` in its first free place.
    #[must_use]
    pub fn with(&self, vertex: Vertex) -> Self {
        Self::new(self.vertices().copied().chain([vertex]))
    }

    /// The vertices at `places`, if all are there.
    fn corners<const N: usize>(&self, places: [usize; N]) -> Option<[Vertex; N]> {
        let mut corners = [Vertex::default(); N];
        for (corner, place) in corners.iter_mut().zip(places) {
            *corner = self.slots.get(place).copied().flatten()?;
        }
        Some(corners)
    }

    /// The foot of the perpendicular on the part with corners at `places`, by its rule `shares`.
    fn foot<const N: usize>(
        &self,
        places: [usize; N],
        shares: impl Fn([Vec3<World>; N]) -> Option<[f64; N]>,
    ) -> Option<Nearest> {
        let corners = self.corners(places)?;
        let shares = shares(corners.map(|corner| corner.apart_m))?;
        let mut vertex = Vertex::default();
        for (corner, share) in corners.iter().zip(shares) {
            vertex.apart_m += corner.apart_m * share;
            vertex.on_a_m += corner.on_a_m * share;
        }
        Some(Nearest {
            vertex,
            part: Self::new(corners),
        })
    }

    /// The point nearest the origin. An empty simplex gives the origin.
    #[must_use]
    pub fn nearest(&self) -> Nearest {
        let whole = self.corners([0, 1, 2, 3]);
        if whole.is_some_and(|corners| encloses(corners.map(|corner| corner.apart_m))) {
            return Nearest {
                vertex: Vertex::default(),
                part: *self,
            };
        }
        let corners = [0, 1, 2, 3].map(|place| self.foot([place], |_| Some([1.0])));
        let edges = EDGES.map(|places| self.foot(places, on_edge));
        let sides = SIDES.map(|places| self.foot(places, on_side));
        let feet = corners.into_iter().chain(edges).chain(sides).flatten();
        let empty = Nearest {
            vertex: Vertex::default(),
            part: Self::default(),
        };
        let far = |foot: &Nearest| foot.vertex.apart_m.norm_squared();
        feet.min_by(|one, other| far(one).total_cmp(&far(other)))
            .unwrap_or(empty)
    }
}
