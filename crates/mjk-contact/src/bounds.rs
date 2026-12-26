//! Boxes along the world's axes that hold a shape, and the ways through them.

use mjk_math::{Vec3, World, larger, smaller};

/// A box along the world's axes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bounds {
    /// Its least coordinates, m.
    pub low_m: Vec3<World>,
    /// Its greatest, m.
    pub high_m: Vec3<World>,
}

/// `pick` of each pair of coordinates.
fn each(a: Vec3<World>, b: Vec3<World>, pick: impl Fn(f64, f64) -> f64) -> Vec3<World> {
    Vec3::new(pick(a.x, b.x), pick(a.y, b.y), pick(a.z, b.z))
}

impl Bounds {
    /// The least box that holds both.
    #[must_use]
    pub fn union(&self, other: &Self) -> Self {
        Self {
            low_m: each(self.low_m, other.low_m, smaller),
            high_m: each(self.high_m, other.high_m, larger),
        }
    }

    /// True if the two share a point.
    #[must_use]
    pub fn overlaps(&self, other: &Self) -> bool {
        let gap = each(self.high_m, other.low_m, |high, low| high - low);
        let other_gap = each(other.high_m, self.low_m, |high, low| high - low);
        let least = each(gap, other_gap, smaller).to_array();
        least.iter().all(|gap_m| *gap_m >= 0.0)
    }

    /// True if `other` lies inside.
    #[must_use]
    pub fn holds(&self, other: &Self) -> bool {
        self.union(other) == *self
    }

    /// The box with `reach_m` more on every side.
    #[must_use]
    pub fn grown(&self, reach_m: Vec3<World>) -> Self {
        Self {
            low_m: self.low_m - reach_m,
            high_m: self.high_m + reach_m,
        }
    }

    /// Its size along each axis, m.
    #[must_use]
    pub fn size_m(&self) -> Vec3<World> {
        self.high_m - self.low_m
    }

    /// Its middle, m.
    #[must_use]
    pub fn middle_m(&self) -> Vec3<World> {
        (self.low_m + self.high_m) * 0.5
    }

    /// Half its surface, m²: how likely a stray line is to meet it, Eq. (COL-14).
    #[must_use]
    pub fn half_surface_m2(&self) -> f64 {
        let Vec3 { x, y, z, .. } = self.size_m();
        x * y + y * z + z * x
    }

    /// True if `ray` meets it, Eq. (COL-15).
    #[must_use]
    pub fn meets(&self, ray: &Ray) -> bool {
        let to = |corner: Vec3<World>| (corner - ray.origin_m).to_array();
        let sides = to(self.low_m).into_iter().zip(to(self.high_m));
        let mut stay = (0.0, ray.length_m);
        for ((low, high), along) in sides.zip(ray.direction.to_array()) {
            stay = clip(stay, [(-along, -low), (along, high)]);
        }
        stay.0 <= stay.1
    }
}

/// What is left of the stretch `stay` of a line under each limit: the line rises by the first
/// number per meter, and may rise to the second.
fn clip(stay: (f64, f64), limits: [(f64, f64); 2]) -> (f64, f64) {
    limits.into_iter().fold(stay, |(from, to), (rise, most)| {
        let at = most / rise;
        if rise > 0.0 {
            (from, smaller(to, at))
        } else if rise < 0.0 {
            (larger(from, at), to)
        } else if most < 0.0 {
            (f64::INFINITY, to)
        } else {
            (from, to)
        }
    })
}

/// A stretch of a straight line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ray {
    /// Where it starts, m.
    pub origin_m: Vec3<World>,
    /// The unit vector along it.
    pub direction: Vec3<World>,
    /// How far it goes, m.
    pub length_m: f64,
}

impl Ray {
    /// The point `distance_m` along it, m.
    #[must_use]
    pub fn at_m(&self, distance_m: f64) -> Vec3<World> {
        self.origin_m + self.direction * distance_m
    }
}
