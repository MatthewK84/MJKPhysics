//! Routes for an aircraft that cannot stop, Eqs. (FWC-17) to (FWC-20): straight legs joined by
//! arcs and circles, each touching the next without a corner.

use core::f64::consts::{PI, TAU};

use libm::{atan2, cos, fmod, hypot, sin, sqrt, tan};
use mjk_math::{Vec3, World};

/// A place on the map: north and east, m.
type Place = [f64; 2];

/// The sharpest change of course at a waypoint, rad: 160°.
pub const MAX_TURN_RAD: f64 = 2.792_526_803_190_927;

/// A change of course too small to need an arc, rad.
const STRAIGHT_RAD: f64 = 1e-6;

/// A step of a route.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RouteStep {
    /// Fly past a point, cutting its corner with an arc.
    Waypoint {
        /// The point, world axes, m.
        position_m: Vec3<World>,
        /// The airspeed from the step before on, m/s; that step's if absent.
        airspeed_m_s: Option<f64>,
    },
    /// Circle a center at its height.
    Loiter {
        /// The center, world axes, m.
        center_m: Vec3<World>,
        /// The radius, m.
        radius_m: f64,
        /// At least this many turns, then on; for good if absent.
        turns: Option<f64>,
        /// True for clockwise from above.
        clockwise: bool,
        /// The airspeed from the step before on, m/s; that step's if absent.
        airspeed_m_s: Option<f64>,
    },
}

/// Why a route could not be planned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RouteError {
    /// The step, counted from 0.
    pub index: usize,
    /// What is wrong with it.
    pub reason: &'static str,
}

impl core::fmt::Display for RouteError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "step {}: {}", self.index, self.reason)
    }
}

impl std::error::Error for RouteError {}

/// How sharply a route may turn.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnLimits {
    /// The bank of the arcs at waypoints, rad.
    pub arc_bank_rad: f64,
    /// The steepest bank a circle may need, rad.
    pub max_bank_rad: f64,
    /// Gravity, m/s².
    pub gravity_m_s2: f64,
}

/// The shape of a leg on the map.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Shape {
    /// Straight on `course_rad`.
    Line { from: Place, course_rad: f64 },
    /// Around a center, `turning` +1 for clockwise and −1 for the other way, from the point at
    /// bearing `start_rad` from the center.
    Arc {
        center: Place,
        radius_m: f64,
        turning: f64,
        start_rad: f64,
    },
}

/// A leg of a route.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Leg {
    shape: Shape,
    /// Its length, m; infinite for a circle flown for good.
    length_m: f64,
    from_height_m: f64,
    /// Meters climbed per meter flown.
    slope: f64,
    airspeed_m_s: f64,
}

/// Where an aircraft is beside a leg.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Beside {
    /// How far along it, m; on an arc from half a turn before its start to half a turn after.
    pub along_m: f64,
    /// How far to the right of it, m.
    pub right_m: f64,
}

/// `angle` as one from −π to π.
fn wrapped(angle_rad: f64) -> f64 {
    atan2(sin(angle_rad), cos(angle_rad))
}

/// `from` moved by `along` on `course` and by `right` to the right of it.
fn moved(from: Place, course_rad: f64, along: f64, right: f64) -> Place {
    let (sin, cos) = (sin(course_rad), cos(course_rad));
    let [north, east] = from;
    [
        north + along * cos - right * sin,
        east + along * sin + right * cos,
    ]
}

/// The distance and bearing from one place to another.
fn toward(from: Place, to: Place) -> (f64, f64) {
    let (north, east) = (to[0] - from[0], to[1] - from[1]);
    (hypot(north, east), atan2(east, north))
}

impl Leg {
    /// Its length, m.
    #[must_use]
    pub const fn length_m(&self) -> f64 {
        self.length_m
    }

    /// The airspeed on it, m/s.
    #[must_use]
    pub const fn airspeed_m_s(&self) -> f64 {
        self.airspeed_m_s
    }

    /// The climb along it, m per m.
    #[must_use]
    pub const fn slope(&self) -> f64 {
        self.slope
    }

    /// The length of a whole turn on an arc, m.
    #[must_use]
    pub fn lap_m(&self) -> Option<f64> {
        match self.shape {
            Shape::Line { .. } => None,
            Shape::Arc { radius_m, .. } => Some(TAU * radius_m),
        }
    }

    /// The height `along_m` from its start, m.
    #[must_use]
    pub fn height_m(&self, along_m: f64) -> f64 {
        let along = along_m.max(0.0).min(self.length_m);
        self.from_height_m + self.slope * along
    }

    /// Where `position` is beside the leg.
    #[must_use]
    pub fn beside(&self, position: Vec3<World>) -> Beside {
        let place = [position.x, position.y];
        match self.shape {
            Shape::Line { from, course_rad } => {
                let (distance, bearing) = toward(from, place);
                Beside {
                    along_m: distance * cos(bearing - course_rad),
                    right_m: distance * sin(bearing - course_rad),
                }
            }
            Shape::Arc {
                center,
                radius_m,
                turning,
                start_rad,
            } => {
                let (distance, bearing) = toward(center, place);
                Beside {
                    along_m: radius_m * wrapped(turning * (bearing - start_rad)),
                    right_m: turning * (radius_m - distance),
                }
            }
        }
    }

    /// The point of the leg `lead_m` ahead of `position`, in a straight line, Eq. (FWC-19); the
    /// nearest one if the leg is farther than that.
    #[must_use]
    pub fn aim(&self, position: Vec3<World>, lead_m: f64) -> [f64; 2] {
        let beside = self.beside(position);
        match self.shape {
            Shape::Line { from, course_rad } => {
                let ahead = lead_m * lead_m - beside.right_m * beside.right_m;
                moved(from, course_rad, beside.along_m + sqrt(ahead.max(0.0)), 0.0)
            }
            Shape::Arc {
                center,
                radius_m,
                turning,
                ..
            } => {
                let (distance, bearing) = toward(center, [position.x, position.y]);
                let square = distance * distance + radius_m * radius_m - lead_m * lead_m;
                let cosine = square / (2.0 * distance.max(1.0) * radius_m);
                let ahead = libm::acos(cosine.clamp(-1.0, 1.0));
                moved(center, bearing + turning * ahead, radius_m, 0.0)
            }
        }
    }

    /// The course at the leg's start, rad.
    #[must_use]
    pub fn start_course_rad(&self) -> f64 {
        match self.shape {
            Shape::Line { course_rad, .. } => course_rad,
            Shape::Arc {
                turning, start_rad, ..
            } => wrapped(start_rad + turning * 0.5 * PI),
        }
    }
}

/// A place the route goes around: a circle, or a point as a circle without a radius.
#[derive(Clone, Copy, Debug)]
struct Node {
    center: Place,
    height_m: f64,
    /// The radius, positive for clockwise; zero for a point.
    turning_m: f64,
    turns: Option<f64>,
    airspeed_m_s: f64,
}

/// The straight line that leaves one node and joins the next.
#[derive(Clone, Copy, Debug)]
struct Link {
    from: Place,
    course_rad: f64,
    length_m: f64,
}

/// A planned route.
#[derive(Clone, Debug, PartialEq)]
pub struct Route {
    legs: Vec<Leg>,
}

/// The line that touches both nodes, each on the side it is passed on, Eq. (FWC-17).
fn link(one: &Node, two: &Node, index: usize) -> Result<Link, RouteError> {
    let (distance, bearing) = toward(one.center, two.center);
    let across = two.turning_m - one.turning_m;
    let square = distance * distance - across * across;
    if square.is_nan() || square <= 1.0 {
        let reason = "must be outside the circle before it and more than a meter away";
        return Err(RouteError { index, reason });
    }
    let length_m = sqrt(square);
    let course_rad = bearing - atan2(across, length_m);
    Ok(Link {
        from: moved(one.center, course_rad, 0.0, -one.turning_m),
        course_rad,
        length_m,
    })
}

/// The arc from the end of `before` to the start of `after` around `node`, with what it takes off
/// both lines, Eqs. (FWC-17) and (FWC-18); none if they are in line.
fn turn(node: &Node, before: &Link, after: &Link, arc_m: f64) -> Option<(Leg, f64)> {
    let change = wrapped(after.course_rad - before.course_rad);
    let (radius, sweep, cut) = if node.turning_m.abs() > 0.0 {
        let turning = 1.0_f64.copysign(node.turning_m);
        let least = TAU * node.turns.unwrap_or(0.0);
        let rest = fmod(turning * change - least, TAU);
        let on = if rest < 0.0 { rest + TAU } else { rest };
        (node.turning_m.abs(), turning * (least + on), 0.0)
    } else if change.abs() > STRAIGHT_RAD {
        (arc_m, change, arc_m * tan(0.5 * change.abs()))
    } else {
        return None;
    };
    let turning = 1.0_f64.copysign(sweep);
    let start = moved(before.from, before.course_rad, before.length_m - cut, 0.0);
    let arc = Leg {
        shape: Shape::Arc {
            center: moved(start, before.course_rad, 0.0, turning * radius),
            radius_m: radius,
            turning,
            start_rad: before.course_rad - turning * 0.5 * PI,
        },
        length_m: radius * sweep.abs(),
        from_height_m: node.height_m,
        slope: 0.0,
        airspeed_m_s: node.airspeed_m_s,
    };
    Some((arc, cut))
}

/// The circle `node` flown for good from the end of `before`.
fn for_good(node: &Node, before: &Link) -> Leg {
    let turning = 1.0_f64.copysign(node.turning_m);
    Leg {
        shape: Shape::Arc {
            center: node.center,
            radius_m: node.turning_m.abs(),
            turning,
            start_rad: before.course_rad - turning * 0.5 * PI,
        },
        length_m: f64::INFINITY,
        from_height_m: node.height_m,
        slope: 0.0,
        airspeed_m_s: node.airspeed_m_s,
    }
}

/// `step` as a node, flown to at `airspeed_m_s` unless it names its own.
fn node(
    step: &RouteStep,
    airspeed_m_s: f64,
    limits: &TurnLimits,
    index: usize,
) -> Result<Node, RouteError> {
    let refused = |reason| Err(RouteError { index, reason });
    let (at, radius, turns, clockwise, own) = match *step {
        RouteStep::Waypoint {
            position_m,
            airspeed_m_s: own,
        } => (position_m, None, None, true, own),
        RouteStep::Loiter {
            center_m,
            radius_m,
            turns,
            clockwise,
            airspeed_m_s: own,
        } => (center_m, Some(radius_m), turns, clockwise, own),
    };
    let speed = own.unwrap_or(airspeed_m_s);
    if !at.is_finite() || !speed.is_finite() || speed <= 0.0 {
        return refused("its place must be finite and its airspeed positive");
    }
    let least = speed * speed / (limits.gravity_m_s2 * tan(limits.max_bank_rad));
    if radius.is_some_and(|found| !found.is_finite() || found < least) {
        return refused("its circle is too small for the airspeed");
    }
    if turns.is_some_and(|found| !found.is_finite() || found < 0.0) {
        return refused("its turns must be finite and not negative");
    }
    let side = if clockwise { 1.0 } else { -1.0 };
    Ok(Node {
        center: [at.x, at.y],
        height_m: -at.z,
        turning_m: side * radius.unwrap_or(0.0),
        turns,
        airspeed_m_s: speed,
    })
}

/// The nodes of `steps` after one at `start_m`.
fn nodes(
    start_m: Vec3<World>,
    steps: &[RouteStep],
    airspeed_m_s: f64,
    limits: &TurnLimits,
) -> Result<Vec<Node>, RouteError> {
    let start = RouteStep::Waypoint {
        position_m: start_m,
        airspeed_m_s: None,
    };
    let mut found = vec![node(&start, airspeed_m_s, limits, 0)?];
    let mut speed = airspeed_m_s;
    for (index, step) in steps.iter().enumerate() {
        let next = node(step, speed, limits, index)?;
        speed = next.airspeed_m_s;
        found.push(next);
    }
    Ok(found)
}

impl Route {
    /// The route from `start_m` at `airspeed_m_s` through `steps`, the last of which must be a
    /// circle flown for good.
    ///
    /// # Errors
    ///
    /// A [`RouteError`] for a step that is not finite, is inside the circle before it, turns more
    /// than [`MAX_TURN_RAD`], leaves no room for its arcs, or circles more tightly than `limits`
    /// allow, and for a route that ends.
    pub fn plan(
        start_m: Vec3<World>,
        steps: &[RouteStep],
        airspeed_m_s: f64,
        limits: &TurnLimits,
    ) -> Result<Self, RouteError> {
        let nodes = nodes(start_m, steps, airspeed_m_s, limits)?;
        let last = steps.len().saturating_sub(1);
        let endless = |step: &RouteStep| matches!(step, RouteStep::Loiter { turns: None, .. });
        if !steps.last().is_some_and(endless) {
            let reason = "the last step must be a loiter without turns or a return to launch";
            return Err(RouteError {
                index: last,
                reason,
            });
        }
        if let Some(index) = steps.iter().take(last).position(endless) {
            let reason = "a loiter that is not the last step needs turns";
            return Err(RouteError { index, reason });
        }
        let links = nodes
            .iter()
            .zip(nodes.iter().skip(1))
            .enumerate()
            .map(|(index, (one, two))| link(one, two, index))
            .collect::<Result<Vec<Link>, RouteError>>()?;
        legs(&nodes, &links, limits).map(|legs| Self { legs })
    }

    /// A circle about `center_m` at its height, flown for good from wherever the aircraft is.
    ///
    /// # Errors
    ///
    /// A [`RouteError`] for a circle more tightly flown than `limits` allow, or not finite.
    pub fn circle(
        center_m: Vec3<World>,
        radius_m: f64,
        clockwise: bool,
        airspeed_m_s: f64,
        limits: &TurnLimits,
    ) -> Result<Self, RouteError> {
        let step = RouteStep::Loiter {
            center_m,
            radius_m,
            turns: None,
            clockwise,
            airspeed_m_s: None,
        };
        let around = node(&step, airspeed_m_s, limits, 0)?;
        let north = Link {
            from: around.center,
            course_rad: 0.0,
            length_m: 0.0,
        };
        Ok(Self {
            legs: vec![for_good(&around, &north)],
        })
    }

    /// Its legs, in order.
    #[must_use]
    pub fn legs(&self) -> &[Leg] {
        &self.legs
    }
}

/// The lines between `nodes`, shortened for the arcs between them, and those arcs.
fn legs(nodes: &[Node], links: &[Link], limits: &TurnLimits) -> Result<Vec<Leg>, RouteError> {
    let mut found = Vec::with_capacity(2 * links.len());
    let mut taken = 0.0;
    let mut height_m = nodes.first().map_or(0.0, |start| start.height_m);
    for (index, (before, node)) in links.iter().zip(nodes.iter().skip(1)).enumerate() {
        let after = links.get(index + 1);
        let fastest = nodes.get(index + 2).map_or(node.airspeed_m_s, |next| {
            next.airspeed_m_s.max(node.airspeed_m_s)
        });
        let arc_m = fastest * fastest / (limits.gravity_m_s2 * tan(limits.arc_bank_rad));
        let change = after.map_or(0.0, |next| wrapped(next.course_rad - before.course_rad));
        if node.turning_m.abs() <= 0.0 && change.abs() > MAX_TURN_RAD {
            let reason = "the course turns back on itself there; use a loiter";
            return Err(RouteError { index, reason });
        }
        let bend = after.and_then(|next| turn(node, before, next, arc_m));
        let cut = bend.map_or(0.0, |(_, cut)| cut);
        let length_m = before.length_m - taken - cut;
        if length_m <= 0.0 {
            let reason = "the leg to it is too short for the turns at its ends";
            return Err(RouteError { index, reason });
        }
        found.push(Leg {
            shape: Shape::Line {
                from: moved(before.from, before.course_rad, taken, 0.0),
                course_rad: before.course_rad,
            },
            length_m,
            from_height_m: height_m,
            slope: (node.height_m - height_m) / length_m,
            airspeed_m_s: node.airspeed_m_s,
        });
        found.extend(match after {
            Some(_) => bend.map(|(arc, _)| arc),
            None => Some(for_good(node, before)),
        });
        (taken, height_m) = (cut, node.height_m);
    }
    Ok(found)
}
