//! The distance between two convex cores that are apart, Eq. (COL-3), after Gilbert, Johnson and
//! Keerthi: a simplex inside the difference of the cores is moved toward the origin until nothing
//! of the difference lies nearer.

use mjk_math::{Vec3, World};

use crate::simplex::{Simplex, Vertex};

/// Steps before the search gives up with what it has; the cores of two shapes need far fewer.
const MAX_STEPS: usize = 64;

/// The point of the difference nearest the origin: the origin itself, to rounding, if the cores
/// overlap or touch. `support` gives the point farthest along a direction, and `toward` is any
/// direction.
pub fn nearest(support: &impl Fn(Vec3<World>) -> Vertex, toward: Vec3<World>) -> Vertex {
    let mut best = Simplex::new([support(toward)]).nearest();
    for _ in 0..MAX_STEPS {
        let at = best.vertex.apart_m;
        let found = best.part.with(support(-at)).nearest();
        let nearer = found.vertex.apart_m.norm().total_cmp(&at.norm());
        if nearer.is_ge() {
            break;
        }
        best = found;
    }
    best.vertex
}
