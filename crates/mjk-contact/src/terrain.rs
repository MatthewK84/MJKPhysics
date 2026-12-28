//! Uneven ground from a grid of heights ([#55](https://github.com/MatthewK84/MJKPhysics/issues/55)).
//!
//! Each cell of the grid is two triangles, each the top of a prism that reaches far down, so a body
//! that sinks in is pushed up and out. A body that slides over the seam between two prisms must not
//! catch on the hidden side of the next one, so a contact at an edge or a corner counts only if the
//! ground falls away from it on every side, Eq. (COL-13); else it is taken along the triangle's own
//! normal.
//!
//! Only the heights are kept, and a triangle is worked out when something comes near it. So ground 10 km
//! wide with a height every 10 m takes 8 MB, and what lies near a place is found at once, however much
//! ground there is.

use std::fmt;
use std::ops::Range;

use mjk_math::{Part, Rotation, Vec3, World, larger, smaller};

use crate::bounds::Ray;
use crate::cast::Hit;
use crate::distance::{Placed, Separation, distance};
use crate::hull::ConvexHull;
use crate::manifold::{Manifold, over_face, touching};
use crate::shape::Shape;

/// The most cells of a grid: 20 km by 20 km of them 10 m wide.
pub const MAX_CELLS: usize = 4_000_000;

/// How far a prism reaches below the lowest corner of its cell, m.
const DEPTH_M: f64 = 10.0;

/// The slope of the ground against a contact that rounding can cause.
const RISE: f64 = 1e-6;

/// A contact this near an edge is on it, m.
const ON_EDGE_M: f64 = 1e-6;

/// Why a grid was refused.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TerrainError {
    /// The spacing is not positive and finite, m.
    Spacing(f64),
    /// The grid needs at least two points each way and at most [`MAX_CELLS`] cells.
    Grid {
        /// Points toward north.
        north: usize,
        /// Points toward east.
        east: usize,
    },
    /// There are not as many heights as points.
    Heights {
        /// How many there are.
        found: usize,
        /// How many the grid has.
        points: usize,
    },
    /// A height is not finite, or the steepest cell is too steep to build.
    Height,
}

impl fmt::Display for TerrainError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Spacing(value_m) => {
                write!(
                    f,
                    "the spacing must be positive and finite; found {value_m} m"
                )
            }
            Self::Grid { north, east } => write!(
                f,
                "a grid needs 2 points or more each way and at most {MAX_CELLS} cells; \
                 found {north} by {east} points"
            ),
            Self::Heights { found, points } => {
                write!(f, "the grid has {points} points; found {found} heights")
            }
            Self::Height => f.write_str("every height must be finite"),
        }
    }
}

impl std::error::Error for TerrainError {}

/// One triangle of the ground.
#[derive(Clone, Debug, PartialEq)]
struct Triangle {
    corners_m: [Vec3<World>; 3],
    normal: Vec3<World>,
}

/// Room for the prism under a triangle, which every triangle that something is near to takes in turn:
/// making room for each would allocate memory while a flight goes on.
#[derive(Clone, Debug, PartialEq)]
pub struct Prism(Shape);

impl Default for Prism {
    fn default() -> Self {
        Self(Shape::Hull(ConvexHull::any_prism()))
    }
}

impl Prism {
    /// The prism under `triangle`, as deep as [`DEPTH_M`] below its lowest corner. `None` if one of its
    /// sides has no width, which the grid rules out.
    fn under(&mut self, triangle: &Triangle) -> Option<Placed<'_>> {
        let [first, second, third] = triangle.corners_m;
        let lowest_m = larger(larger(first.z, second.z), third.z);
        let own = |vector: Vec3<World>| Vec3::<Part>::from_array(vector.to_array());
        let top_m = triangle.corners_m.map(|corner| own(corner - first));
        if let Shape::Hull(hull) = &mut self.0 {
            hull.set_prism(top_m, own(triangle.normal), lowest_m + DEPTH_M - first.z)?;
        }
        Some(Placed {
            shape: &self.0,
            position_m: first,
            q_wp: Rotation::identity(),
        })
    }
}

/// Uneven ground.
#[derive(Clone, Debug, PartialEq)]
pub struct HeightField {
    origin_m: Vec3<World>,
    spacing_m: f64,
    north: usize,
    east: usize,
    heights_m: Vec<f64>,
}

/// A place in a grid: steps toward north and east.
type Place = [usize; 2];

/// The corners of a cell's two triangles from its southwest corner, counterclockwise as seen from
/// above.
const HALVES: [[Place; 3]; 2] = [[[0, 0], [0, 1], [1, 1]], [[0, 0], [1, 1], [1, 0]]];

/// The far corner of the triangle beyond each edge of the two, from the same corner.
const BEYOND: [[[isize; 2]; 3]; 2] = [[[-1, 0], [1, 2], [1, 0]], [[0, 1], [2, 1], [0, -1]]];

/// The other ends of the six edges that leave a point.
const AROUND: [[isize; 2]; 6] = [[0, 1], [1, 1], [1, 0], [0, -1], [-1, -1], [-1, 0]];

/// The places at `steps` from `from`; none for one that lies south or west of the grid.
fn places(from: Place, steps: &[[isize; 2]]) -> impl Iterator<Item = Option<Place>> {
    steps.iter().map(move |[up, right]| {
        let [north, east] = from;
        Some([
            north.checked_add_signed(*up)?,
            east.checked_add_signed(*right)?,
        ])
    })
}

/// The unit normal, up out of the ground, of a triangle with these corners.
fn normal([a, b, c]: [Vec3<World>; 3]) -> Option<Vec3<World>> {
    (b - a).cross(c - a).normalized()
}

/// Fails unless the grid can be built.
fn check(spacing_m: f64, [north, east]: [usize; 2], heights_m: &[f64]) -> Result<(), TerrainError> {
    if !(spacing_m.is_finite() && spacing_m > 0.0) {
        return Err(TerrainError::Spacing(spacing_m));
    }
    let cells = north
        .saturating_sub(1)
        .saturating_mul(east.saturating_sub(1));
    if cells == 0 || cells > MAX_CELLS {
        return Err(TerrainError::Grid { north, east });
    }
    let (found, points) = (heights_m.len(), north * east);
    if found != points {
        return Err(TerrainError::Heights { found, points });
    }
    if !heights_m.iter().all(|height| height.is_finite()) {
        return Err(TerrainError::Height);
    }
    Ok(())
}

/// How far along `ray` it meets the triangle with these corners and this `normal` from above, m.
fn below([a, b, c]: [Vec3<World>; 3], normal: Vec3<World>, ray: &Ray) -> Option<f64> {
    let fall = -ray.direction.dot(normal);
    let at = (ray.origin_m - a).dot(normal) / fall;
    let point = ray.at_m(at);
    let is_inside = [(a, b), (b, c), (c, a)].into_iter().all(|(from, to)| {
        let along = to - from;
        normal.dot(along.cross(point - from)) >= -ON_EDGE_M * along.norm()
    });
    let is_above = fall.total_cmp(&0.0).is_gt();
    (is_above && is_inside && (0.0..=ray.length_m).contains(&at)).then_some(at)
}

/// The whole number just below `value`, but from 0 to `most`.
fn floor_index(value: f64, most: usize) -> usize {
    let mut index = 0;
    // One bit after the other, from the largest: `f64` has no conversion to a whole number that is not
    // `as`.
    for bit in (0..usize::BITS.min(31)).rev() {
        let tried = index + (1_usize << bit);
        let is_below = u32::try_from(tried).is_ok_and(|steps| f64::from(steps) <= value);
        if tried <= most && is_below {
            index = tried;
        }
    }
    index
}

impl Triangle {
    fn new(corners_m: [Vec3<World>; 3]) -> Option<Self> {
        Some(Self {
            corners_m,
            normal: normal(corners_m)?,
        })
    }

    /// Which of its edges `at_m` lies on: from the first corner to the second, and so on.
    fn on_edges(&self, at_m: Vec3<World>) -> [bool; 3] {
        let [a, b, c] = self.corners_m;
        [(a, b), (b, c), (c, a)].map(|(from, to)| {
            let along = (to - from).normalized();
            let inside_m = along.map(|way| self.normal.dot(way.cross(at_m - from)));
            inside_m.is_some_and(|inside_m| inside_m.total_cmp(&ON_EDGE_M).is_lt())
        })
    }
}

impl HeightField {
    /// The ground through points `spacing_m` apart, `north` by `east` of them, from `origin_m`, the
    /// southwest corner. `heights_m` are above the origin's height, row by row from the south,
    /// each from west to east.
    ///
    /// # Errors
    ///
    /// A [`TerrainError`] if the spacing is not positive, the grid has no cell or too many, or a
    /// height is missing or not finite.
    pub fn new(
        origin_m: Vec3<World>,
        spacing_m: f64,
        [north, east]: [usize; 2],
        heights_m: &[f64],
    ) -> Result<Self, TerrainError> {
        check(spacing_m, [north, east], heights_m)?;
        let field = Self {
            origin_m,
            spacing_m,
            north,
            east,
            heights_m: heights_m.to_vec(),
        };
        if field.is_buildable() {
            Ok(field)
        } else {
            Err(TerrainError::Height)
        }
    }

    /// True if every triangle has a normal: the steepest that these heights could make is not so steep,
    /// nor a level one so small, that its numbers leave the range of a number.
    fn is_buildable(&self) -> bool {
        let start = [f64::INFINITY, f64::NEG_INFINITY];
        let [low, high] = self.heights_m.iter().fold(start, |[low, high], own| {
            [smaller(low, *own), larger(high, *own)]
        });
        let steepest = [
            Vec3::zero(),
            Vec3::new(self.spacing_m, 0.0, low - high),
            Vec3::new(0.0, self.spacing_m, low - high),
        ];
        let level = [
            Vec3::zero(),
            Vec3::new(self.spacing_m, 0.0, 0.0),
            Vec3::new(0.0, self.spacing_m, 0.0),
        ];
        normal(steepest).is_some() && normal(level).is_some()
    }

    /// One triangle of the cell at `place`.
    fn triangle(&self, place: Place, half: usize) -> Option<Triangle> {
        self.corners_m(place, half).and_then(Triangle::new)
    }

    /// A point of the ground, m; none beyond the grid.
    fn point_m(&self, [north, east]: Place) -> Option<Vec3<World>> {
        if east >= self.east {
            return None;
        }
        let height_m = self.heights_m.get(north * self.east + east)?;
        let along = |steps: usize| Some(f64::from(u32::try_from(steps).ok()?) * self.spacing_m);
        Some(self.origin_m + Vec3::new(along(north)?, along(east)?, -height_m))
    }

    /// The corners of one triangle of the cell at `place`, m.
    fn corners_m(&self, [north, east]: Place, half: usize) -> Option<[Vec3<World>; 3]> {
        let mut corners = [Vec3::zero(); 3];
        for (corner, [up, right]) in corners.iter_mut().zip(HALVES.get(half)?) {
            *corner = self.point_m([north + up, east + right])?;
        }
        Some(corners)
    }

    /// The number of a triangle.
    const fn number(&self, [north, east]: Place, half: usize) -> usize {
        2 * (north * (self.east - 1) + east) + half
    }

    /// True if a contact at a triangle's edge or corner is one with the ground, and not with the
    /// hidden side of the triangle's prism: the ground falls away from it on every side,
    /// Eq. (COL-13).
    fn stands_out(
        &self,
        (place, half): (Place, usize),
        triangle: &Triangle,
        found: &Separation,
    ) -> bool {
        let [first, second, third] = triangle.corners_m;
        let at_m = found.on_a_m;
        let above_m = (at_m - first).dot(triangle.normal);
        if above_m.total_cmp(&-ON_EDGE_M).is_lt() {
            return false;
        }
        let falls = |to: Option<Place>, from: Vec3<World>| {
            let way = to
                .and_then(|there| self.point_m(there))
                .and_then(|far| (far - from).normalized());
            way.is_some_and(|way| way.dot(found.normal) <= RISE)
        };
        let beyond = |edge: usize, from: Vec3<World>| {
            let steps = BEYOND.get(half).and_then(|edges| edges.get(edge..=edge));
            places(place, steps.unwrap_or_default()).all(|to| falls(to, from))
        };
        let around = |corner: usize, from: Vec3<World>| {
            let [north, east] = place;
            let steps = HALVES.get(half).and_then(|corners| corners.get(corner));
            let [up, right] = steps.copied().unwrap_or_default();
            places([north + up, east + right], &AROUND).all(|to| falls(to, from))
        };
        match triangle.on_edges(at_m) {
            [true, true, _] => around(1, second),
            [_, true, true] => around(2, third),
            [true, _, true] => around(0, first),
            [true, ..] => beyond(0, first),
            [_, true, _] => beyond(1, second),
            [_, _, true] => beyond(2, third),
            [false, false, false] => false,
        }
    }

    /// Where `shape` touches one triangle or is no farther than `margin_m` from it. `behind_m` is the
    /// shape's middle, unless that lies below the ground: a triangle that faces away from it, on the
    /// far side of a ridge, does not push it.
    fn manifold(
        &self,
        (place, half): (Place, usize),
        shape: &Placed<'_>,
        behind_m: Option<Vec3<World>>,
        (margin_m, room): (f64, &mut Prism),
    ) -> Option<Manifold> {
        let triangle = self.triangle(place, half)?;
        let prism = room.under(&triangle)?;
        let found = distance(&prism, shape);
        if self.stands_out((place, half), &triangle, &found) {
            return touching(&prism, shape, &found, margin_m);
        }
        let height_m = |at: Vec3<World>| (at - prism.position_m).dot(triangle.normal);
        if behind_m.is_some_and(|middle| height_m(middle).is_sign_negative()) {
            return None;
        }
        over_face(&prism, triangle.normal, shape, margin_m)
    }

    /// True if a triangle lies below the height whose z is `lowest_m`, so that nothing down to there
    /// touches it. It spares a flight high above the ground all the rest.
    fn is_far_below(&self, place: Place, half: usize, lowest_m: f64) -> bool {
        let corners_m = self.corners_m(place, half);
        corners_m.is_some_and(|corners| corners.iter().all(|corner| corner.z > lowest_m))
    }

    /// The cells along one axis that lie between `from_m` and `to_m` from the origin.
    fn cells(&self, from_m: f64, to_m: f64, points: usize) -> Range<usize> {
        let line = |index: usize| {
            let steps = u32::try_from(index).map_or(f64::INFINITY, f64::from);
            steps * self.spacing_m
        };
        // Division rounds, so the lines beside the one that it gives are looked at too.
        let near = |place_m: f64| {
            let index = floor_index(place_m / self.spacing_m, points);
            index.saturating_sub(1)..points.min(index + 3)
        };
        // The first cell that ends beyond `from_m`, and the first that starts beyond `to_m`.
        let first = near(from_m).find(|index| *index > 0 && line(*index) >= from_m);
        let last = near(to_m).find(|index| line(*index) > to_m);
        first.map_or(points, |index| index - 1)..last.unwrap_or(points - 1)
    }

    /// Where `shape` touches the ground or is no farther than `margin_m` from it: for each triangle
    /// that it touches, the triangle's number and the manifold, its normal up out of the ground. `room`
    /// is any [`Prism`]; what is in it does not matter.
    pub fn manifolds<'a>(
        &'a self,
        shape: &'a Placed<'a>,
        margin_m: f64,
        room: &'a mut Prism,
    ) -> impl Iterator<Item = (usize, Manifold)> + 'a {
        let bounds = shape.bounds();
        let middle = bounds.middle_m();
        let ground_m = self.height_m(middle.x, middle.y);
        let above = ground_m.is_some_and(|height_m| height_m.total_cmp(&-middle.z).is_lt());
        let middle = above.then_some(middle);
        let margin = Vec3::new(margin_m, margin_m, 0.0);
        let (low, high) = (
            bounds.low_m - margin - self.origin_m,
            bounds.high_m + margin - self.origin_m,
        );
        let columns = self.cells(low.y, high.y, self.east);
        let cells = self
            .cells(low.x, high.x, self.north)
            .flat_map(move |row| columns.clone().map(move |column| (row, column)));
        let lowest_m = bounds.high_m.z + margin_m;
        let halves = cells.flat_map(|(row, column)| [([row, column], 0), ([row, column], 1)]);
        halves
            .filter(move |(place, half)| !self.is_far_below(*place, *half, lowest_m))
            .filter_map(move |(place, half)| {
                let found = self.manifold((place, half), shape, middle, (margin_m, room))?;
                Some((self.number(place, half), found))
            })
    }

    /// The southwest corner of the map: north and east of the world's origin, m.
    #[must_use]
    pub const fn southwest_m(&self) -> [f64; 2] {
        [self.origin_m.x, self.origin_m.y]
    }

    /// The distance between two heights, m.
    #[must_use]
    pub const fn spacing_m(&self) -> f64 {
        self.spacing_m
    }

    /// How many heights there are to the north and to the east.
    #[must_use]
    pub const fn points(&self) -> [usize; 2] {
        [self.north, self.east]
    }

    /// The heights, m above the world's origin, in rows from the south, each from west to east.
    pub fn heights_m(&self) -> impl Iterator<Item = f64> {
        self.heights_m
            .iter()
            .map(|height_m| height_m - self.origin_m.z)
    }

    /// The ground's height at a point of the map, m above the world's origin; none beyond the
    /// grid.
    #[must_use]
    pub fn height_m(&self, north_m: f64, east_m: f64) -> Option<f64> {
        let (x, y) = (north_m - self.origin_m.x, east_m - self.origin_m.y);
        let row = self.cells(x, x, self.north).next()?;
        let column = self.cells(y, y, self.east).next()?;
        // Both triangles start at the southwest corner, and part along the way northeast.
        let [corner, ..] = self.corners_m([row, column], 0)?;
        let (north, east) = (north_m - corner.x, east_m - corner.y);
        let is_western = north.total_cmp(&east).is_gt();
        let corners_m = self.corners_m([row, column], usize::from(is_western))?;
        let up = normal(corners_m)?;
        let offset = up.x * north + up.y * east;
        Some(offset / up.z - corner.z)
    }

    /// Where `ray` first meets the ground; none if it does not.
    #[must_use]
    pub fn ray_cast(&self, ray: &Ray) -> Option<Hit> {
        let start = ray.origin_m;
        if self
            .height_m(start.x, start.y)
            .is_some_and(|height_m| -start.z <= height_m)
        {
            return Some(Hit::at_once(ray));
        }
        let strips = self.rows_along(ray);
        let mut rows = strips.map(|row| self.meets_in_row(ray, row));
        rows.find_map(|hit| hit)
    }

    /// The rows of cells that `ray` crosses, in its own order.
    fn rows_along(&self, ray: &Ray) -> impl Iterator<Item = usize> + use<> {
        let (start, end) = (ray.origin_m, ray.at_m(ray.length_m));
        let (from_m, to_m) = (start.x - self.origin_m.x, end.x - self.origin_m.x);
        let rows = self.cells(
            smaller(from_m, to_m) - ON_EDGE_M,
            larger(from_m, to_m) + ON_EDGE_M,
            self.north,
        );
        let count = rows.len();
        let is_southward = to_m < from_m;
        (0..count).map(move |step| {
            let along = if is_southward { count - 1 - step } else { step };
            rows.start + along
        })
    }

    /// Where `ray` first meets a triangle of the cells in `row`.
    fn meets_in_row(&self, ray: &Ray, row: usize) -> Option<Hit> {
        let (from_m, to_m) = self.within_row(ray, row)?;
        let west = |along_m: f64| ray.at_m(along_m).y - self.origin_m.y;
        let (enters_m, leaves_m) = (west(from_m), west(to_m));
        let columns = self.cells(
            smaller(enters_m, leaves_m) - ON_EDGE_M,
            larger(enters_m, leaves_m) + ON_EDGE_M,
            self.east,
        );
        let halves = columns.flat_map(|column| [([row, column], 0), ([row, column], 1)]);
        let hits = halves.filter_map(|(place, half)| self.meets(ray, place, half));
        hits.min_by(|one, other| one.distance_m.total_cmp(&other.distance_m))
    }

    /// From where to where along `ray` it is over the cells in `row`, m, and a little more.
    fn within_row(&self, ray: &Ray, row: usize) -> Option<(f64, f64)> {
        let south_m = f64::from(u32::try_from(row).ok()?) * self.spacing_m;
        let start_m = ray.origin_m.x - self.origin_m.x;
        // A ray along the row is infinitely far from both of its lines, one behind it and one ahead.
        let at = |line_m: f64| ((line_m - start_m) / ray.direction.x).clamp(0.0, ray.length_m);
        let (one, other) = (
            at(south_m - ON_EDGE_M),
            at(south_m + self.spacing_m + ON_EDGE_M),
        );
        Some((smaller(one, other), larger(one, other)))
    }

    /// Where `ray` meets one triangle from above.
    fn meets(&self, ray: &Ray, place: Place, half: usize) -> Option<Hit> {
        let corners_m = self.corners_m(place, half)?;
        let up = normal(corners_m)?;
        Some(Hit {
            distance_m: below(corners_m, up, ray)?,
            normal: up,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{
        DEPTH_M, HeightField, ON_EDGE_M, Prism, TerrainError, Triangle, below, floor_index,
    };
    use crate::bounds::Ray;
    use mjk_math::{Vec3, World};

    /// Rounding must not let a ray slip between two triangles, however large they are.
    #[test]
    fn a_ray_within_rounding_of_an_edge_meets_the_triangle() {
        let corners_m = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(100.0, 0.0, 0.0),
            Vec3::new(0.0, 100.0, 0.0),
        ];
        let turned = [corners_m[0], corners_m[2], corners_m[1]];
        let found = [corners_m, turned].map(Triangle::new);
        let up = |triangle: &&Triangle| triangle.normal.z < 0.0;
        let triangle = found.iter().flatten().find(up).expect("one faces up");
        let down = |outside_m: f64| {
            let from = Vec3::new(50.0, -outside_m, -2.0);
            let ray = Ray {
                origin_m: from,
                direction: Vec3::new(0.0, 0.0, 1.0),
                length_m: 5.0,
            };
            below(triangle.corners_m, triangle.normal, &ray)
        };
        assert_eq!(down(0.5 * ON_EDGE_M), Some(2.0));
        assert_eq!(down(2.0 * ON_EDGE_M), None);
    }

    /// Level ground of 3 by 3 heights, 1 m apart, 2 m above the origin.
    fn level() -> Result<HeightField, TerrainError> {
        HeightField::new(Vec3::new(0.0, 0.0, -2.0), 1.0, [3, 3], &[0.0; 9])
    }

    /// Only the cells below a stretch are looked at; one that ends on a line has the cells on both sides.
    #[test]
    fn a_stretch_finds_its_own_cells() -> Result<(), TerrainError> {
        let origin_m = Vec3::new(0.0, 0.0, 0.0);
        let field = HeightField::new(origin_m, 1.0, [8, 2], &[0.0; 16])?;
        for (from_m, to_m, expected) in [
            (2.2, 2.8, 2..3),
            (2.2, 4.8, 2..5),
            (3.0, 3.5, 2..4),
            (2.5, 3.0, 2..4),
            (-1.0, 0.5, 0..1),
            (6.5, 9.0, 6..7),
        ] {
            assert_eq!(field.cells(from_m, to_m, 8), expected, "{from_m} {to_m}");
        }
        Ok(())
    }

    /// The same along the grid's four sides: a ray that rounding put beside the grid is on it.
    #[test]
    fn a_ray_within_rounding_of_the_grid_meets_it() -> Result<(), TerrainError> {
        let field = level()?;
        let half = 0.5_f64.sqrt();
        let meets = |north_m: f64, east_m: f64, direction: [f64; 2]| {
            let [north, east] = direction.map(|own| own * half);
            let ray = Ray {
                origin_m: Vec3::new(north_m, east_m, -3.0),
                direction: Vec3::new(north, east, half),
                length_m: 5.0,
            };
            field.ray_cast(&ray).is_some()
        };
        let (near, far) = (0.5 * ON_EDGE_M, 2.0 * ON_EDGE_M);
        for (is_met, outside_m) in [(true, near), (false, far)] {
            assert_eq!(meets(-outside_m, 0.3, [0.0, 1.0]), is_met);
            assert_eq!(meets(2.0 + outside_m, 0.3, [0.0, 1.0]), is_met);
            assert_eq!(meets(0.3, -outside_m, [1.0, 0.0]), is_met);
            assert_eq!(meets(0.3, 2.0 + outside_m, [1.0, 0.0]), is_met);
        }
        Ok(())
    }

    /// The prism's bottom is a fixed depth below the lowest corner, wherever the first one is.
    #[test]
    fn a_prism_is_as_deep_wherever_its_first_corner_is() {
        for first_m in [-120.0, -100.0, 30.0] {
            let corners_m = [
                Vec3::<World>::new(0.0, 0.0, first_m),
                Vec3::new(0.0, 10.0, -100.0),
                Vec3::new(10.0, 0.0, -110.0),
            ];
            let triangle = Triangle::new(corners_m).expect("a triangle");
            let mut room = Prism::default();
            let prism = room.under(&triangle).expect("a prism");
            let bottom_m = prism.bounds().high_m.z;
            assert!((bottom_m - (first_m.max(-100.0) + DEPTH_M)).abs() < 1e-9);
        }
    }

    /// Ground is passed over only if all of a triangle is below what flies over it.
    #[test]
    fn a_triangle_is_far_below_if_all_of_it_is() -> Result<(), TerrainError> {
        let field = level()?;
        let is_far_below = |lowest_m: f64| field.is_far_below([0, 1], 1, lowest_m);
        assert!(is_far_below(-2.1));
        assert!(!is_far_below(-2.0));
        assert!(!is_far_below(-1.9));
        Ok(())
    }

    #[test]
    fn a_floor_is_the_whole_number_below() {
        for (value, most, floor) in [
            (0.0, 9, 0),
            (0.999, 9, 0),
            (1.0, 9, 1),
            (7.5, 9, 7),
            (9.0, 9, 9),
            (1234.5, 9, 9),
            (999_999.9, 4_000_000, 999_999),
            (-3.0, 9, 0),
            (f64::NAN, 9, 0),
            (f64::INFINITY, 1000, 1000),
        ] {
            assert_eq!(floor_index(value, most), floor, "{value} up to {most}");
        }
    }
}
