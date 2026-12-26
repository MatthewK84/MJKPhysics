//! The part of a flat outline that lies over a face, after Sutherland and Hodgman: each side of
//! the face cuts off what lies beyond it.

use mjk_math::{Vec3, World};

/// The most points an outline grows to: a face's corners, up to 64, and one more for each side of the
/// other that cuts it.
const MAX_OUTLINE: usize = 128;

/// How far beyond a side a point still counts as over the face, m, so that faces of one size keep
/// their corners as they shift against each other by rounding.
const BESIDE_M: f64 = 1e-6;

/// A line that bounds the outline.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum Line {
    /// The edge of the outline's own shape that starts at this corner.
    Own(usize),
    /// The side of the face that starts at this corner.
    Side(usize),
    /// None: the point stands alone.
    #[default]
    None,
}

/// A point of the outline and the two lines that meet there: the same two from step to step as
/// long as the shapes touch in the same way.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Meeting {
    pub at_m: Vec3<World>,
    pub lines: [Line; 2],
}

/// The points of an outline, in order.
#[derive(Clone, Copy, Debug)]
pub struct Outline {
    points: [Meeting; MAX_OUTLINE],
    count: usize,
}

/// A side of a face.
#[derive(Clone, Copy, Debug)]
pub struct Side {
    /// The corner it starts at.
    pub from: usize,
    /// That corner's position, m.
    pub at_m: Vec3<World>,
    /// The unit vector away from the face, along its plane.
    pub outward: Vec3<World>,
}

impl Outline {
    /// The outline through `points`.
    pub fn new(points: impl Iterator<Item = Meeting>) -> Self {
        let mut outline = Self {
            points: [Meeting::default(); MAX_OUTLINE],
            count: 0,
        };
        for point in points {
            outline.push(point);
        }
        outline
    }

    fn push(&mut self, point: Meeting) {
        if let Some(slot) = self.points.get_mut(self.count) {
            *slot = point;
            self.count += 1;
        }
    }

    /// Its points, in order.
    pub fn points(&self) -> impl Iterator<Item = &Meeting> {
        self.points.iter().take(self.count)
    }

    /// Each point and the one after it. Two points are the ends of a segment, which is walked one
    /// way only: its second end has none after it.
    fn steps(&self) -> impl Iterator<Item = (&Meeting, Option<&Meeting>)> {
        let closed = self.count > 2;
        let first = self.points().next().filter(|_| closed);
        let next = self.points().skip(1).map(Some).chain([first]);
        self.points().zip(next)
    }

    /// What is left on the near side of `side`.
    #[must_use]
    pub fn cut(&self, side: &Side) -> Self {
        let beyond = |point: &Meeting| (point.at_m - side.at_m).dot(side.outward);
        let mut kept = Self::new([].into_iter());
        for (point, next) in self.steps() {
            let here = beyond(point);
            if here <= BESIDE_M {
                kept.push(*point);
            }
            let Some(after) = next else {
                continue;
            };
            let there = beyond(after);
            if (here <= BESIDE_M) == (there <= BESIDE_M) {
                continue;
            }
            let share = (here / (here - there)).clamp(0.0, 1.0);
            let [_, along] = point.lines;
            let edge = Line::Side(side.from);
            let leaves = here <= BESIDE_M;
            kept.push(Meeting {
                at_m: point.at_m + (after.at_m - point.at_m) * share,
                lines: if leaves { [along, edge] } else { [edge, along] },
            });
        }
        kept
    }
}
