//! The points where two shapes touch ([#55](https://github.com/MatthewK84/MJKPhysics/issues/55)),
//! Eqs. (COL-8) to (COL-10).
//!
//! Where a flat face lies against a shape, one point is not enough to hold it: the solver would
//! let the shape rock about it. So the other shape's face, or a capsule's axis, is clipped to the
//! first one's, and up to four of the points that are left stand for the whole.

use mjk_math::{Vec3, World, larger};

pub use crate::clip::Line;
use crate::clip::{Meeting, Outline, Side};
use crate::distance::{Placed, Separation, distance};
use crate::hull::{ConvexHull, Face};
use crate::shape::{Round, Shape};

/// The most points of a manifold.
pub const MAX_CONTACTS: usize = 4;

/// The least cosine between a face's normal and the line of the separation for the shapes to touch
/// along the face, rather than at a corner or across two edges.
const ALIGNED: f64 = 1.0 - 1e-6;

/// What touches at a point: the same from step to step as long as the shapes touch in the same way,
/// so that the solver can start from the last step's impulses.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct Feature {
    /// True if the face is the second shape's and the lines are the first's.
    pub on_second: bool,
    /// The lines that meet at the point.
    pub lines: [Line; 2],
}

/// A point where two shapes touch or nearly do.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Contact {
    /// Midway between the two surfaces, m.
    pub position_m: Vec3<World>,
    /// The distance between the surfaces there along the normal, m; negative if they overlap.
    pub distance_m: f64,
    /// What touches.
    pub feature: Feature,
}

/// The points where two shapes touch, and the line along which they push each other.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Manifold {
    /// The unit vector from the first shape to the second.
    pub normal: Vec3<World>,
    contacts: [Option<Contact>; MAX_CONTACTS],
}

impl Manifold {
    /// The points.
    pub fn contacts(&self) -> impl Iterator<Item = &Contact> {
        self.contacts.iter().flatten()
    }

    /// The same with the shapes' roles changed.
    #[must_use]
    pub fn flipped(&self) -> Self {
        let turned = |contact: Contact| Contact {
            feature: Feature {
                on_second: !contact.feature.on_second,
                ..contact.feature
            },
            ..contact
        };
        Self {
            normal: -self.normal,
            contacts: self.contacts.map(|contact| contact.map(turned)),
        }
    }

    /// The one point of a corner or of two edges.
    fn single(found: &Separation) -> Self {
        let contact = Contact {
            position_m: (found.on_a_m + found.on_b_m) * 0.5,
            distance_m: found.distance_m,
            feature: Feature::default(),
        };
        Self {
            normal: found.normal,
            contacts: [Some(contact), None, None, None],
        }
    }
}

/// A flat face in the world: a hull's, or all of a half-space's.
#[derive(Clone, Copy)]
struct Flat<'a> {
    placed: &'a Placed<'a>,
    outline: Option<(&'a ConvexHull, &'a Face)>,
    normal: Vec3<World>,
}

impl<'a> Flat<'a> {
    /// The face of `placed` that looks most along `direction`, if it has any.
    fn along(placed: &'a Placed<'a>, direction: Vec3<World>) -> Option<Self> {
        let own = placed.q_wp.inverse().rotate(direction);
        let (outline, normal) = match placed.shape {
            Shape::Hull(hull) => {
                let face = hull.face_along(own)?;
                (Some((hull, face)), placed.q_wp.rotate(face.normal))
            }
            Shape::HalfSpace => (None, placed.up()),
            Shape::Round(_) => return None,
        };
        Some(Self {
            placed,
            outline,
            normal,
        })
    }

    /// A point of the face, m.
    fn at_m(&self) -> Vec3<World> {
        let corner = |(hull, face): (&ConvexHull, &Face)| {
            let first = face.corners.first()?;
            hull.corners_m().get(*first).copied()
        };
        let own = self.outline.and_then(corner).unwrap_or_default();
        self.placed.position_m + self.placed.q_wp.rotate(own)
    }

    /// The sides of the face; none for a half-space.
    fn sides(&self) -> impl Iterator<Item = Side> {
        let corners = self.outline.into_iter().flat_map(|(hull, face)| {
            let next = face.corners.iter().cycle().skip(1);
            let ends = face.corners.iter().zip(next);
            ends.map(|(from, to)| {
                (
                    *from,
                    [*from, *to].map(|index| corner_m(self.placed, hull, index)),
                )
            })
        });
        corners.filter_map(|(from, [start, end])| {
            Some(Side {
                from,
                at_m: start,
                outward: (end - start).cross(self.normal).normalized()?,
            })
        })
    }

    /// The points of `other` over this face, no farther from it than `margin_m`, Eq. (COL-9).
    fn meet(&self, other: &Placed<'_>, margin_m: f64) -> Outline {
        let whole = outline(other, self.normal);
        let over = self.sides().fold(whole, |left, side| left.cut(&side));
        let near = over
            .points()
            .filter(|point| self.height_m(point) <= margin_m);
        Outline::new(near.copied())
    }

    /// The height of a point over the face, m.
    fn height_m(&self, point: &Meeting) -> f64 {
        (point.at_m - self.at_m()).dot(self.normal)
    }

    /// The manifold of this face with `other`, its normal away from the face; none if nothing of
    /// `other` is near.
    fn manifold(&self, other: &Placed<'_>, margin_m: f64) -> Option<Manifold> {
        let near = self.meet(other, margin_m);
        let contact = |point: &Meeting| {
            let distance_m = self.height_m(point);
            Contact {
                position_m: point.at_m - self.normal * (0.5 * distance_m),
                distance_m,
                feature: Feature {
                    on_second: false,
                    lines: point.lines,
                },
            }
        };
        let contacts = few(&near, contact, self.normal);
        contacts.iter().any(Option::is_some).then_some(Manifold {
            normal: self.normal,
            contacts,
        })
    }
}

/// A hull's corner in the world, m.
fn corner_m(placed: &Placed<'_>, hull: &ConvexHull, index: usize) -> Vec3<World> {
    let own = hull.corners_m().get(index).copied().unwrap_or_default();
    placed.position_m + placed.q_wp.rotate(own)
}

/// The part of `placed` that lies against a face with the normal `up`: the hull's face at its
/// lowest corner, or a round shape's lowest points.
fn outline(placed: &Placed<'_>, up: Vec3<World>) -> Outline {
    match placed.shape {
        Shape::Hull(hull) => {
            let down = placed.q_wp.inverse().rotate(-up);
            let corners = hull
                .face_at_support(down)
                .map_or(&[][..], |face| &face.corners);
            let before = corners.iter().cycle().skip(corners.len().saturating_sub(1));
            Outline::new(corners.iter().zip(before).map(|(own, last)| Meeting {
                at_m: corner_m(placed, hull, *own),
                lines: [Line::Own(*last), Line::Own(*own)],
            }))
        }
        Shape::Round(round) => ends(placed, round, up),
        Shape::HalfSpace => Outline::new([].into_iter()),
    }
}

/// The lowest points of a round shape: below each end of its segment, or below its center.
fn ends(placed: &Placed<'_>, round: &Round, up: Vec3<World>) -> Outline {
    let end = |(number, half_m): (usize, f64)| {
        let core = placed.q_wp.rotate(Vec3::new(0.0, 0.0, half_m));
        Meeting {
            at_m: placed.position_m + core - up * round.radius_m(),
            lines: [Line::Own(number); 2],
        }
    };
    let count = if round.half_m() > 0.0 { 2 } else { 1 };
    let halves = [-round.half_m(), round.half_m()];
    Outline::new(halves.into_iter().enumerate().take(count).map(end))
}

/// The contact of `near` with the most `worth` by its position.
fn most(
    near: &Outline,
    contact: impl Fn(&Meeting) -> Contact,
    worth: impl Fn(Vec3<World>) -> f64,
) -> Contact {
    let value = |found: &Contact| worth(found.position_m);
    let contacts = near.points().map(contact);
    contacts
        .max_by(|one, other| value(one).total_cmp(&value(other)))
        .unwrap_or_default()
}

/// Up to four contacts that stand for all those of `near`, Eq. (COL-10): the deepest, the one
/// farthest from it, the one farthest from the line of both, and the one farthest outside the
/// triangle of the three.
fn few(
    near: &Outline,
    contact: impl Fn(&Meeting) -> Contact,
    normal: Vec3<World>,
) -> [Option<Contact>; MAX_CONTACTS] {
    let mut kept = [None; MAX_CONTACTS];
    if near.points().count() <= MAX_CONTACTS {
        for (slot, point) in kept.iter_mut().zip(near.points()) {
            *slot = Some(contact(point));
        }
        return kept;
    }
    // Twice the area of the triangle from `from` over `to` to `at`, counterclockwise.
    let area =
        |[from, to]: [Vec3<World>; 2], at: Vec3<World>| normal.dot((to - from).cross(at - from));
    let deepest = near
        .points()
        .map(&contact)
        .min_by(|one, other| one.distance_m.total_cmp(&other.distance_m))
        .unwrap_or_default();
    let a = deepest.position_m;
    let far = most(near, &contact, |at| (at - a).norm());
    let b = far.position_m;
    let wide = most(near, &contact, |at| area([a, b], at).abs());
    // The three in the order that turns counterclockwise: outside is to the right of each side.
    let (b, c) = if area([a, b], wide.position_m).is_sign_positive() {
        (b, wide.position_m)
    } else {
        (wide.position_m, b)
    };
    let last = most(near, &contact, |at| {
        let sides = [[a, b], [b, c], [c, a]].map(|side| -area(side, at));
        sides.into_iter().fold(0.0, larger)
    });
    [deepest, far, wide, last].map(Some)
}

/// The points where `a` and `b` touch, or are no farther apart than `margin_m`; none if they are
/// farther, Eq. (COL-8).
///
/// Two capsules, and shapes that meet at a corner or across two edges, have one point.
#[must_use]
pub fn manifold(a: &Placed<'_>, b: &Placed<'_>, margin_m: f64) -> Option<Manifold> {
    touching(a, b, &distance(a, b), margin_m)
}

/// The points where `a` and `b` touch, `found` apart.
#[must_use]
pub fn touching(
    a: &Placed<'_>,
    b: &Placed<'_>,
    found: &Separation,
    margin_m: f64,
) -> Option<Manifold> {
    if found.distance_m.is_nan() || found.distance_m > margin_m {
        return None;
    }
    let one = Flat::along(a, found.normal).map(|flat| (flat, b));
    let other = Flat::along(b, -found.normal).map(|flat| (flat, a));
    let aligned = |flat: &Flat<'_>, along: Vec3<World>| flat.normal.dot(along) >= ALIGNED;
    let on_first = one.filter(|(flat, _)| aligned(flat, found.normal));
    let on_second = other.filter(|(flat, _)| aligned(flat, -found.normal));
    let first = || on_first.and_then(|(flat, meets)| flat.manifold(meets, margin_m));
    let second = || {
        let (flat, meets) = on_second?;
        flat.manifold(meets, margin_m).map(|met| met.flipped())
    };
    Some(
        first()
            .or_else(second)
            .unwrap_or_else(|| Manifold::single(found)),
    )
}

/// The points of `other` over the face of `placed` that looks most along `up`, whatever lies
/// beside it.
#[must_use]
pub fn over_face(
    placed: &Placed<'_>,
    up: Vec3<World>,
    other: &Placed<'_>,
    margin_m: f64,
) -> Option<Manifold> {
    Flat::along(placed, up)?.manifold(other, margin_m)
}
