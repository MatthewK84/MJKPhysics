//! Collision shapes ([#55](https://github.com/MatthewK84/MJKPhysics/issues/55)), each in part axes
//! of its own.
//!
//! A sphere and a capsule are a point and a segment with a radius around them, a box is a convex
//! hull, and the ground is a half-space. So every curved surface is at a fixed distance from a
//! straight one, and the distance between two shapes is exact.

use std::fmt;

use mjk_math::{Part, Vec3};

use crate::hull::{ConvexHull, MAX_HULL_POINTS};

/// Why a shape was refused.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShapeError {
    /// A size is not positive and finite.
    Size {
        /// Which one.
        name: &'static str,
        /// Its value, m.
        value_m: f64,
    },
    /// A hull has fewer than four points or more than [`MAX_HULL_POINTS`].
    Points {
        /// How many it has.
        found: usize,
    },
    /// A hull's point is not finite.
    Infinite,
    /// A hull's points lie in one plane.
    Flat,
}

impl fmt::Display for ShapeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Size { name, value_m } => {
                write!(
                    f,
                    "the {name} must be positive and finite; found {value_m} m"
                )
            }
            Self::Points { found } => {
                write!(
                    f,
                    "a hull takes 4 to {MAX_HULL_POINTS} points; found {found}"
                )
            }
            Self::Infinite => f.write_str("a hull's points must be finite"),
            Self::Flat => f.write_str("a hull's points must not lie in one plane"),
        }
    }
}

impl std::error::Error for ShapeError {}

/// Everything within a radius of a segment along the part's `z` axis; of a point if the segment
/// has no length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Round {
    half_m: f64,
    radius_m: f64,
}

impl Round {
    /// Half the length of the segment, m; zero for a sphere.
    #[must_use]
    pub const fn half_m(&self) -> f64 {
        self.half_m
    }

    /// The radius, m.
    #[must_use]
    pub const fn radius_m(&self) -> f64 {
        self.radius_m
    }
}

/// A collision shape.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    /// A sphere or a capsule.
    Round(Round),
    /// A box or another convex hull.
    Hull(ConvexHull),
    /// Everything below the part's `x`–`y` plane, on the side of positive `z`: the ground, with
    /// `z` down.
    HalfSpace,
}

/// `value_m` if it is positive and finite.
fn sized(name: &'static str, value_m: f64) -> Result<f64, ShapeError> {
    if value_m.is_finite() && value_m > 0.0 {
        return Ok(value_m);
    }
    Err(ShapeError::Size { name, value_m })
}

impl Shape {
    /// A sphere about the origin.
    ///
    /// # Errors
    ///
    /// A [`ShapeError`] if the radius is not positive and finite.
    pub fn sphere(radius_m: f64) -> Result<Self, ShapeError> {
        Ok(Self::Round(Round {
            half_m: 0.0,
            radius_m: sized("radius", radius_m)?,
        }))
    }

    /// A capsule along the `z` axis whose half-spheres are centered at `±half_m`.
    ///
    /// # Errors
    ///
    /// A [`ShapeError`] if either size is not positive and finite.
    pub fn capsule(half_m: f64, radius_m: f64) -> Result<Self, ShapeError> {
        Ok(Self::Round(Round {
            half_m: sized("half-length", half_m)?,
            radius_m: sized("radius", radius_m)?,
        }))
    }

    /// A box about the origin that reaches `half_m` along each axis.
    ///
    /// # Errors
    ///
    /// A [`ShapeError`] if a size is not positive and finite.
    pub fn cuboid(half_m: [f64; 3]) -> Result<Self, ShapeError> {
        for value_m in half_m {
            sized("half-size", value_m)?;
        }
        let [half_x, half_y, half_z] = half_m;
        let corners = [-half_x, half_x].into_iter().flat_map(|x| {
            let sides = [-half_y, half_y].into_iter();
            sides.flat_map(move |y| [Vec3::new(x, y, -half_z), Vec3::new(x, y, half_z)])
        });
        let corners: Vec<Vec3<Part>> = corners.collect();
        Self::hull(&corners)
    }

    /// The convex hull of `points_m`.
    ///
    /// # Errors
    ///
    /// A [`ShapeError`] if there are too few or too many points, one is not finite, or all lie in
    /// one plane.
    pub fn hull(points_m: &[Vec3<Part>]) -> Result<Self, ShapeError> {
        ConvexHull::new(points_m).map(Self::Hull)
    }

    /// The radius around the shape's straight core, m.
    #[must_use]
    pub const fn radius_m(&self) -> f64 {
        match self {
            Self::Round(round) => round.radius_m,
            Self::Hull(_) | Self::HalfSpace => 0.0,
        }
    }

    /// The point of the shape's straight core farthest along `direction`, m, Eq. (COL-1). A
    /// half-space, which has none, gives its origin.
    #[must_use]
    pub fn core_support_m(&self, direction: Vec3<Part>) -> Vec3<Part> {
        match self {
            Self::Round(round) => Vec3::new(0.0, 0.0, round.half_m.copysign(direction.z)),
            Self::Hull(hull) => hull.support_m(direction),
            Self::HalfSpace => Vec3::zero(),
        }
    }

    /// How far the shape reaches from `from`, m.
    #[must_use]
    pub fn reach_m(&self, from: Vec3<Part>) -> f64 {
        let far = |corner: Vec3<Part>| (corner - from).norm();
        match self {
            Self::Round(round) => {
                let [one, other] = [-round.half_m, round.half_m].map(|z| Vec3::new(0.0, 0.0, z));
                far(one).max(far(other)) + round.radius_m
            }
            Self::Hull(hull) => hull
                .corners_m()
                .iter()
                .copied()
                .map(far)
                .fold(0.0, f64::max),
            Self::HalfSpace => f64::INFINITY,
        }
    }
}
