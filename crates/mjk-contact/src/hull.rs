//! Convex hulls: their corners, and their faces as flat polygons.
//!
//! A hull is built once, when its shape is loaded, by trying the plane of every three points. That
//! is slow for many points and simple for the few a collision shape needs.

use std::cmp::Ordering;

use mjk_math::{Part, Vec3, larger, smaller};

use crate::shape::ShapeError;

/// The most points a hull is built from.
pub const MAX_HULL_POINTS: usize = 64;

/// Points this near a plane or a line lie on it, m.
const TOLERANCE_M: f64 = 1e-9;

/// How far apart two unit normals count as different.
const SAME_NORMAL: f64 = 1e-6;

/// A flat face of a hull.
#[derive(Clone, Debug, PartialEq)]
pub struct Face {
    /// The outward unit normal.
    pub normal: Vec3<Part>,
    /// The face's distance from the origin along the normal, m.
    pub offset_m: f64,
    /// Its corners among the hull's, counterclockwise as seen from outside.
    pub corners: Vec<usize>,
}

/// A convex polyhedron.
#[derive(Clone, Debug, PartialEq)]
pub struct ConvexHull {
    corners_m: Vec<Vec3<Part>>,
    faces: Vec<Face>,
}

/// The points a hull is built from, each in a place of its own.
struct Cloud {
    points_m: Vec<Vec3<Part>>,
}

/// `points_m` checked, less those in the place of an earlier one.
fn cloud(points_m: &[Vec3<Part>]) -> Result<Cloud, ShapeError> {
    let found = points_m.len();
    if !(4..=MAX_HULL_POINTS).contains(&found) {
        return Err(ShapeError::Points { found });
    }
    if !points_m.iter().all(|point| point.is_finite()) {
        return Err(ShapeError::Infinite);
    }
    let mut apart: Vec<Vec3<Part>> = Vec::new();
    for point in points_m {
        let gap_m = |other: &Vec3<Part>| (*other - *point).norm();
        if apart
            .iter()
            .all(|other| gap_m(other).total_cmp(&TOLERANCE_M).is_gt())
        {
            apart.push(*point);
        }
    }
    Ok(Cloud { points_m: apart })
}

/// Which of two ways from one point turns more to the left about `normal`; ways in line with each
/// other, to within [`TOLERANCE_M`] at their ends, are equal.
fn turn(normal: Vec3<Part>, one: Vec3<Part>, other: Vec3<Part>) -> Ordering {
    let left = normal.dot(one.cross(other));
    let least = larger(one.norm(), other.norm()) * TOLERANCE_M;
    if left.abs().total_cmp(&least).is_le() {
        return Ordering::Equal;
    }
    left.total_cmp(&0.0)
}

impl Cloud {
    /// The outward normal and offset of the plane through three points if every point lies on one
    /// side of it; none if the three lie on a line.
    fn plane(&self, a: Vec3<Part>, b: Vec3<Part>, c: Vec3<Part>) -> Option<(Vec3<Part>, f64)> {
        let (one, other) = (b - a, c - a);
        let normal = one.cross(other).normalized()?;
        if turn(normal, one, other).is_eq() {
            return None;
        }
        let heights = self.points_m.iter().map(|point| normal.dot(*point - a));
        let (low, high) = heights.fold((0.0_f64, 0.0_f64), |(low, high), height| {
            (smaller(low, height), larger(high, height))
        });
        let is_flat = |height: f64| height.abs().total_cmp(&TOLERANCE_M).is_le();
        if is_flat(high) {
            Some((normal, normal.dot(a)))
        } else if is_flat(low) {
            Some((-normal, -normal.dot(a)))
        } else {
            None
        }
    }

    /// The corners of the face on the plane, counterclockwise as seen from outside, each found from
    /// the one before.
    fn outline(&self, normal: Vec3<Part>, offset_m: f64) -> Vec<usize> {
        let near = |(_, point): &(usize, &Vec3<Part>)| {
            let height_m = normal.dot(**point) - offset_m;
            height_m.abs().total_cmp(&TOLERANCE_M).is_le()
        };
        let on_plane = self.points_m.iter().enumerate().filter(near);
        let on_plane: Vec<usize> = on_plane.map(|(index, _)| index).collect();
        let first = self.farthest(&on_plane);
        let mut corners = Vec::new();
        let mut last = first;
        for _ in 0..on_plane.len() {
            corners.push(last);
            last = self.after(last, &on_plane, normal);
            if last == first {
                break;
            }
        }
        corners
    }

    fn point(&self, index: usize) -> Vec3<Part> {
        self.points_m.get(index).copied().unwrap_or_default()
    }

    /// The point of `among` farthest from the origin: like the farthest from any place, a corner of
    /// their outline.
    fn farthest(&self, among: &[usize]) -> usize {
        let far = |index: usize| self.point(index).norm();
        let farthest = among
            .iter()
            .copied()
            .max_by(|one, other| far(*one).total_cmp(&far(*other)));
        farthest.unwrap_or(0)
    }

    /// The corner that follows `corner` on the outline of `among`: the point that leaves every other
    /// on its left, and the farthest such.
    fn after(&self, corner: usize, among: &[usize], normal: Vec3<Part>) -> usize {
        let way = |index: usize| self.point(index) - self.point(corner);
        let order = |one: &usize, other: &usize| {
            let (one, other) = (way(*one), way(*other));
            let farther = other.norm().total_cmp(&one.norm());
            turn(normal, one, other).reverse().then(farther)
        };
        among.iter().copied().min_by(order).unwrap_or(corner)
    }

    /// The faces, one for each plane that has every point on one side.
    fn faces(&self) -> Result<Vec<Face>, ShapeError> {
        let mut faces: Vec<Face> = Vec::new();
        for (a, b, c) in triples(&self.points_m) {
            let Some((normal, offset_m)) = self.plane(a, b, c) else {
                continue;
            };
            let turned = |face: &Face| (face.normal - normal).norm();
            if faces
                .iter()
                .all(|face| turned(face).total_cmp(&SAME_NORMAL).is_gt())
            {
                let corners = self.outline(normal, offset_m);
                faces.push(Face {
                    normal,
                    offset_m,
                    corners,
                });
            }
        }
        // Points in one plane give at most that plane.
        if faces.len() < 4 {
            return Err(ShapeError::Flat);
        }
        Ok(faces)
    }
}

/// Each of `points` with those after it.
fn heads(points: &[Vec3<Part>]) -> impl Iterator<Item = (&Vec3<Part>, &[Vec3<Part>])> {
    std::iter::successors(points.split_first(), |(_, rest)| rest.split_first())
}

/// Every three of `points`.
fn triples(points: &[Vec3<Part>]) -> impl Iterator<Item = (Vec3<Part>, Vec3<Part>, Vec3<Part>)> {
    heads(points).flat_map(|(a, others)| {
        heads(others).flat_map(move |(b, rest)| rest.iter().map(move |c| (*a, *b, *c)))
    })
}

impl ConvexHull {
    /// The convex hull of `points_m`.
    ///
    /// # Errors
    ///
    /// A [`ShapeError`] if there are fewer than four points or more than [`MAX_HULL_POINTS`], one
    /// is not finite, or all lie in one plane.
    pub fn new(points_m: &[Vec3<Part>]) -> Result<Self, ShapeError> {
        let cloud = cloud(points_m)?;
        let mut faces = cloud.faces()?;
        // Keep the points that are corners, under new numbers.
        let mut kept: Vec<usize> = Vec::new();
        for corner in faces.iter_mut().flat_map(|face| face.corners.iter_mut()) {
            let place = kept.iter().position(|index| index == corner);
            let number = place.unwrap_or(kept.len());
            if place.is_none() {
                kept.push(*corner);
            }
            *corner = number;
        }
        let corners = kept.iter().filter_map(|index| cloud.points_m.get(*index));
        Ok(Self {
            corners_m: corners.copied().collect(),
            faces,
        })
    }

    /// An upright prism under a triangle, for [`ConvexHull::set_prism`] to give a size and place.
    pub(crate) fn any_prism() -> Self {
        let face = |corners: &[usize]| Face {
            normal: Vec3::zero(),
            offset_m: 0.0,
            corners: corners.to_vec(),
        };
        // The top's corners come first, and below each its own at the bottom.
        let sides = [[0, 3, 4, 1], [1, 4, 5, 2], [2, 5, 3, 0]];
        let ends = [face(&[0, 1, 2]), face(&[3, 5, 4])];
        Self {
            corners_m: vec![Vec3::zero(); 6],
            faces: ends
                .into_iter()
                .chain(sides.iter().map(|own| face(own)))
                .collect(),
        }
    }

    /// Moves the corners of [`ConvexHull::any_prism`] to the prism under the triangle `top_m`, whose
    /// corners come counterclockwise as seen from above and whose unit normal is `normal`, down to
    /// `bottom_m` below the origin. It allocates nothing. `None` if a side has no width.
    pub(crate) fn set_prism(
        &mut self,
        top_m: [Vec3<Part>; 3],
        normal: Vec3<Part>,
        bottom_m: f64,
    ) -> Option<()> {
        let [first, second, third] = top_m;
        let down = Vec3::new(0.0, 0.0, 1.0);
        let out = |from: Vec3<Part>, to: Vec3<Part>| {
            let along = to - from;
            down.cross(Vec3::new(along.x, along.y, 0.0)).normalized()
        };
        let planes = [
            (normal, first),
            (down, Vec3::new(0.0, 0.0, bottom_m)),
            (out(first, second)?, first),
            (out(second, third)?, second),
            (out(third, first)?, third),
        ];
        for (face, (facing, on_m)) in self.faces.iter_mut().zip(planes) {
            face.normal = facing;
            face.offset_m = facing.dot(on_m);
        }
        let below = top_m.map(|corner| Vec3::new(corner.x, corner.y, bottom_m));
        let corners = top_m.into_iter().chain(below);
        for (corner, place) in self.corners_m.iter_mut().zip(corners) {
            *corner = place;
        }
        Some(())
    }

    /// The corners, m.
    #[must_use]
    pub fn corners_m(&self) -> &[Vec3<Part>] {
        &self.corners_m
    }

    /// The faces.
    #[must_use]
    pub fn faces(&self) -> &[Face] {
        &self.faces
    }

    /// The corner farthest along `direction`, m; the first of several.
    #[must_use]
    pub fn support_m(&self, direction: Vec3<Part>) -> Vec3<Part> {
        let farthest = self.support(direction);
        self.corners_m.get(farthest).copied().unwrap_or_default()
    }

    /// The number of that corner.
    fn support(&self, direction: Vec3<Part>) -> usize {
        let depths = self.corners_m.iter().map(|corner| -direction.dot(*corner));
        let first = depths
            .enumerate()
            .min_by(|(_, one), (_, other)| one.total_cmp(other));
        first.map_or(0, |(index, _)| index)
    }

    /// The face that looks most along `direction`.
    #[must_use]
    pub fn face_along(&self, direction: Vec3<Part>) -> Option<&Face> {
        most_along(self.faces.iter(), direction)
    }

    /// Of the faces that meet at the corner farthest along `direction`, the one that looks most
    /// that way.
    #[must_use]
    pub fn face_at_support(&self, direction: Vec3<Part>) -> Option<&Face> {
        let corner = self.support(direction);
        let meets = |face: &&Face| face.corners.contains(&corner);
        most_along(self.faces.iter().filter(meets), direction)
    }
}

/// The first of the faces that look most along `direction`.
fn most_along<'a>(
    faces: impl Iterator<Item = &'a Face>,
    direction: Vec3<Part>,
) -> Option<&'a Face> {
    let away = |face: &Face| -face.normal.dot(direction);
    faces.min_by(|one, other| away(one).total_cmp(&away(other)))
}

#[cfg(test)]
mod tests {
    use mjk_math::Xoshiro256StarStar;

    use super::*;

    /// The face of `hull` in the plane of `face`, if it has one.
    fn same_plane<'a>(hull: &'a ConvexHull, face: &Face) -> Option<&'a Face> {
        hull.faces().iter().find(|own| {
            let turned = (own.normal - face.normal).norm();
            turned < 1e-9 && (own.offset_m - face.offset_m).abs() < 1e-9
        })
    }

    /// The corners of `face` in order, from the one nearest to a place that has a nearest.
    fn outline(hull: &ConvexHull, face: &Face) -> Vec<Vec3<Part>> {
        let corners = face
            .corners
            .iter()
            .filter_map(|own| hull.corners_m().get(*own));
        let mut corners: Vec<Vec3<Part>> = corners.copied().collect();
        let from = Vec3::new(91.0, 47.0, -23.0);
        let far = corners.iter().map(|corner| (*corner - from).norm());
        let nearest = far
            .enumerate()
            .min_by(|one, other| one.1.total_cmp(&other.1));
        corners.rotate_left(nearest.map_or(0, |(index, _)| index));
        corners
    }

    /// A prism whose corners were set is the hull that those corners have.
    #[test]
    fn a_prism_is_the_hull_of_its_corners() {
        let mut random = Xoshiro256StarStar::named(62, "prisms");
        let mut prism = ConvexHull::any_prism();
        for _ in 0..500 {
            let mut near = |most: f64| most * (2.0 * random.next_f64() - 1.0);
            let top = [
                Vec3::zero(),
                Vec3::new(near(3.0), 10.0 + near(3.0), near(8.0)),
                Vec3::new(10.0 + near(3.0), near(3.0), near(8.0)),
            ];
            let [first, second, third] = top;
            let up = (second - first).cross(third - first).normalized();
            let up = up.expect("a normal");
            assert!(up.z < 0.0, "out of the ground");
            prism.set_prism(top, up, 20.0).expect("a prism");
            let hull = ConvexHull::new(prism.corners_m()).expect("a hull");
            assert_eq!((hull.faces().len(), prism.faces().len()), (5, 5));
            for face in hull.faces() {
                let own = same_plane(&prism, face).expect("the same face");
                assert_eq!(outline(&prism, own), outline(&hull, face));
            }
        }
        let across = Vec3::new(1.0, 0.0, 0.0);
        let upright = [Vec3::zero(), Vec3::new(0.0, 0.0, 1.0), across];
        assert_eq!(prism.set_prism(upright, across, 20.0), None);
    }
}
