//! Uneven ground from a grid of heights ([#55](https://github.com/MatthewK84/MJKPhysics/issues/55)).
//!
//! Each cell of the grid is two triangles, each the top of a prism that reaches far down, so a body
//! that sinks in is pushed up and out. A body that slides over the seam between two prisms must not
//! catch on the hidden side of the next one, so a contact at an edge or a corner counts only if the
//! ground falls away from it on every side, Eq. (COL-13); else it is taken along the triangle's own
//! normal.

use std::fmt;

use mjk_math::{Part, Rotation, Vec3, World};

use crate::distance::{Placed, Separation, distance};
use crate::manifold::{Manifold, over_face, touching};
use crate::shape::Shape;

/// The most cells of a grid.
pub const MAX_CELLS: usize = 16_384;

/// How far the prisms reach below the lowest point, m.
const DEPTH_M: f64 = 10.0;

/// The least cosine between a contact's normal and the triangle's for it to be on the flat.
const ALIGNED: f64 = 1.0 - 1e-9;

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
    prism: Shape,
    corners_m: [Vec3<World>; 3],
    normal: Vec3<World>,
}

/// Uneven ground.
#[derive(Clone, Debug, PartialEq)]
pub struct HeightField {
    origin_m: Vec3<World>,
    spacing_m: f64,
    north: usize,
    east: usize,
    heights_m: Vec<f64>,
    triangles: Vec<Triangle>,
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

impl Triangle {
    /// The triangle with its prism, down to `bottom_m`.
    fn new(corners_m: [Vec3<World>; 3], bottom_m: f64) -> Option<Self> {
        let [first, ..] = corners_m;
        let below = corners_m.map(|corner| Vec3::new(corner.x, corner.y, bottom_m));
        let points = corners_m.into_iter().chain(below);
        let points = points.map(|corner| Vec3::<Part>::from_array((corner - first).to_array()));
        Some(Self {
            prism: Shape::hull(&points.collect::<Vec<_>>()).ok()?,
            corners_m,
            normal: normal(corners_m)?,
        })
    }

    fn placed(&self) -> Placed<'_> {
        let [first, ..] = self.corners_m;
        Placed {
            shape: &self.prism,
            position_m: first,
            q_wp: Rotation::identity(),
        }
    }

    /// Which of its edges `at_m` lies on: from the first corner to the second, and so on.
    fn on_edges(&self, at_m: Vec3<World>) -> [bool; 3] {
        let [a, b, c] = self.corners_m;
        [(a, b), (b, c), (c, a)].map(|(from, to)| {
            let along = to - from;
            let inside_m = self.normal.dot(along.cross(at_m - from)) / along.norm();
            inside_m.total_cmp(&ON_EDGE_M).is_lt()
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
        let mut field = Self {
            origin_m,
            spacing_m,
            north,
            east,
            heights_m: heights_m.to_vec(),
            triangles: Vec::new(),
        };
        let lowest_m = heights_m.iter().copied().fold(f64::INFINITY, f64::min);
        let bottom_m = origin_m.z - lowest_m + DEPTH_M;
        let places = (1..north).flat_map(|n| (1..east).map(move |e| [n - 1, e - 1]));
        let halves = places.flat_map(|place| [(place, 0), (place, 1)]);
        let triangles = halves.map(|(place, half)| {
            let corners_m = field.corners_m(place, half)?;
            Triangle::new(corners_m, bottom_m)
        });
        let triangles: Option<Vec<Triangle>> = triangles.collect();
        field.triangles = triangles.ok_or(TerrainError::Height)?;
        Ok(field)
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
    fn stands_out(&self, place: Place, half: usize, found: &Separation) -> Option<bool> {
        let triangle = self.triangles.get(self.number(place, half))?;
        let [first, second, third] = triangle.corners_m;
        let at_m = found.on_a_m;
        if (at_m - first).dot(triangle.normal) < -ON_EDGE_M {
            return Some(false);
        }
        let falls = |to: Option<Place>, from: Vec3<World>| {
            let way = to
                .and_then(|there| self.point_m(there))
                .map(|far| far - from);
            way.is_some_and(|way| way.dot(found.normal) <= RISE * way.norm())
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
        Some(match triangle.on_edges(at_m) {
            [true, true, _] => around(1, second),
            [_, true, true] => around(2, third),
            [true, _, true] => around(0, first),
            [true, ..] => beyond(0, first),
            [_, true, _] => beyond(1, second),
            [_, _, true] => beyond(2, third),
            [false, false, false] => false,
        })
    }

    /// Where `shape` touches one triangle or is no farther than `margin_m` from it. `behind_m` is the
    /// shape's middle, unless that lies below the ground: a triangle that faces away from it, on the
    /// far side of a ridge, does not push it.
    fn manifold(
        &self,
        (place, half): (Place, usize),
        shape: &Placed<'_>,
        behind_m: Option<Vec3<World>>,
        margin_m: f64,
    ) -> Option<Manifold> {
        let triangle = self.triangles.get(self.number(place, half))?;
        let prism = triangle.placed();
        let found = distance(&prism, shape);
        let is_flat = found.normal.dot(triangle.normal) >= ALIGNED;
        if is_flat || self.stands_out(place, half, &found)? {
            return touching(&prism, shape, &found, margin_m);
        }
        let height_m = |at: Vec3<World>| (at - prism.position_m).dot(triangle.normal);
        if behind_m.is_some_and(|middle| height_m(middle).is_sign_negative()) {
            return None;
        }
        over_face(&prism, triangle.normal, shape, margin_m)
    }

    /// The cells along one axis that lie between `from_m` and `to_m` from the origin.
    fn cells(&self, from_m: f64, to_m: f64, points: usize) -> std::ops::Range<usize> {
        // The first cell that ends beyond `from_m`, and the first that starts beyond `to_m`.
        let line = |index: &usize| {
            let steps = u32::try_from(*index).map_or(f64::INFINITY, f64::from);
            steps * self.spacing_m
        };
        let first = (1..points).find(|index| line(index) >= from_m);
        let last = (0..points).find(|index| line(index) > to_m);
        first.map_or(points, |index| index - 1)..last.unwrap_or(points - 1).min(points - 1)
    }

    /// Where `shape` touches the ground or is no farther than `margin_m` from it: for each triangle
    /// that it touches, the triangle's number and the manifold, its normal up out of the ground.
    pub fn manifolds<'a>(
        &'a self,
        shape: &'a Placed<'a>,
        margin_m: f64,
    ) -> impl Iterator<Item = (usize, Manifold)> + 'a {
        let [low, high] = shape.bounds_m();
        let middle = (low + high) * 0.5;
        let ground_m = self.height_m(middle.x, middle.y);
        let above = ground_m.is_some_and(|height_m| -middle.z > height_m);
        let middle = above.then_some(middle);
        let margin = Vec3::new(margin_m, margin_m, 0.0);
        let (low, high) = (low - margin - self.origin_m, high + margin - self.origin_m);
        let columns = self.cells(low.y, high.y, self.east);
        let cells = self
            .cells(low.x, high.x, self.north)
            .flat_map(move |row| columns.clone().map(move |column| (row, column)));
        cells.flat_map(move |(row, column)| {
            [0, 1].into_iter().filter_map(move |half| {
                let place = [row, column];
                let found = self.manifold((place, half), shape, middle, margin_m)?;
                Some((self.number(place, half), found))
            })
        })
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
        let is_western = north_m - corner.x > east_m - corner.y;
        let number = self.number([row, column], usize::from(is_western));
        let up = self.triangles.get(number)?.normal;
        let offset = up.x * (north_m - corner.x) + up.y * (east_m - corner.y);
        Some(offset / up.z - corner.z)
    }
}
