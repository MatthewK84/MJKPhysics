//! Routes for an aircraft that cannot stop, Eqs. (FWC-17) to (FWC-20): straight legs joined by
//! arcs and circles, each touching the next without a corner.

use core::f64::consts::{PI, TAU};

use libm::{atan2, cos, hypot, sin, sqrt, tan};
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
pub enum RouteError {
    /// The start's place is not finite.
    Start,
    /// The start's airspeed is not positive and finite.
    Airspeed,
    /// There are no steps.
    Empty,
    /// A step cannot be flown.
    Step {
        /// The step, counted from 0.
        index: usize,
        /// What is wrong with it.
        reason: &'static str,
    },
}

impl RouteError {
    /// What is wrong.
    #[must_use]
    pub const fn reason(&self) -> &'static str {
        match self {
            Self::Start => "must be finite",
            Self::Airspeed => "must be positive and finite",
            Self::Empty => "a route needs a step",
            Self::Step { reason, .. } => reason,
        }
    }
}

impl core::fmt::Display for RouteError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Start => write!(f, "the start {}", self.reason()),
            Self::Airspeed => write!(f, "the airspeed {}", self.reason()),
            Self::Empty => write!(f, "{}", self.reason()),
            Self::Step { index, reason } => write!(f, "step {index}: {reason}"),
        }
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
    /// The radius; none for a point.
    radius_m: Option<f64>,
    /// +1 for clockwise, −1 for the other way.
    turning: f64,
    turns: Option<f64>,
    airspeed_m_s: f64,
}

impl Node {
    /// How far to the right of the aircraft that passes it the center is, m.
    fn side_m(&self) -> f64 {
        self.turning * self.radius_m.unwrap_or(0.0)
    }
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
    let across = two.side_m() - one.side_m();
    let square = distance * distance - across * across;
    if square.is_nan() || square <= 1.0 {
        let reason = "must be outside the circle before it and more than a meter away";
        return Err(RouteError::Step { index, reason });
    }
    let length_m = sqrt(square);
    let course_rad = bearing - atan2(across, length_m);
    Ok(Link {
        from: moved(one.center, course_rad, 0.0, -one.side_m()),
        course_rad,
        length_m,
    })
}

/// The arc from the end of `before` to the start of `after` around `node`, with what it takes off
/// both lines, Eqs. (FWC-17) and (FWC-18); none if they are in line.
fn turn(node: &Node, before: &Link, after: &Link, arc_m: f64) -> Option<(Leg, f64)> {
    let change = wrapped(after.course_rad - before.course_rad);
    let (radius, sweep, cut) = if let Some(radius) = node.radius_m {
        let turning = node.turning;
        let least = TAU * node.turns.unwrap_or(0.0);
        let on = (turning * change - least).rem_euclid(TAU);
        (radius, turning * (least + on), 0.0)
    } else if (-STRAIGHT_RAD..=STRAIGHT_RAD).contains(&change) {
        return None;
    } else {
        (arc_m, change, arc_m * tan(0.5 * change.abs()))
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
    Leg {
        shape: Shape::Arc {
            center: node.center,
            radius_m: node.radius_m.unwrap_or(0.0),
            turning: node.turning,
            start_rad: before.course_rad - node.turning * 0.5 * PI,
        },
        length_m: f64::INFINITY,
        from_height_m: node.height_m,
        slope: 0.0,
        airspeed_m_s: node.airspeed_m_s,
    }
}

/// Why a step is refused whatever comes before it.
fn refusal(node: &Node, limits: &TurnLimits) -> Option<&'static str> {
    let place = [node.center[0], node.center[1], node.height_m];
    let speed = node.airspeed_m_s;
    let least = speed * speed / (limits.gravity_m_s2 * tan(limits.max_bank_rad));
    let radius = node.radius_m.unwrap_or(least);
    let turns = node.turns.unwrap_or(0.0);
    if !place.iter().all(|part| part.is_finite()) {
        Some("its place must be finite")
    } else if !(speed.is_finite() && speed > 0.0) {
        Some("its airspeed must be positive and finite")
    } else if !(radius.is_finite() && radius >= least) {
        Some("its circle is too small for the airspeed")
    } else if !(turns.is_finite() && turns >= 0.0) {
        Some("its turns must be finite and not negative")
    } else {
        None
    }
}

/// `step` as a node, flown to at `airspeed_m_s` unless it names its own.
fn node(step: &RouteStep, airspeed_m_s: f64) -> Node {
    match *step {
        RouteStep::Waypoint {
            position_m: at,
            airspeed_m_s: own,
        } => Node {
            center: [at.x, at.y],
            height_m: -at.z,
            radius_m: None,
            turning: 1.0,
            turns: None,
            airspeed_m_s: own.unwrap_or(airspeed_m_s),
        },
        RouteStep::Loiter {
            center_m: at,
            radius_m,
            turns,
            clockwise,
            airspeed_m_s: own,
        } => Node {
            center: [at.x, at.y],
            height_m: -at.z,
            radius_m: Some(radius_m),
            turning: if clockwise { 1.0 } else { -1.0 },
            turns,
            airspeed_m_s: own.unwrap_or(airspeed_m_s),
        },
    }
}

/// The nodes of `steps` after one at `start_m`.
fn nodes(
    start_m: Vec3<World>,
    steps: &[RouteStep],
    airspeed_m_s: f64,
    limits: &TurnLimits,
) -> Result<Vec<Node>, RouteError> {
    if !start_m.is_finite() {
        return Err(RouteError::Start);
    }
    if !(airspeed_m_s.is_finite() && airspeed_m_s > 0.0) {
        return Err(RouteError::Airspeed);
    }
    let start = RouteStep::Waypoint {
        position_m: start_m,
        airspeed_m_s: None,
    };
    let mut found = vec![node(&start, airspeed_m_s)];
    let mut speed = airspeed_m_s;
    for (index, step) in steps.iter().enumerate() {
        let next = node(step, speed);
        if let Some(reason) = refusal(&next, limits) {
            return Err(RouteError::Step { index, reason });
        }
        speed = next.airspeed_m_s;
        found.push(next);
    }
    Ok(found)
}

/// Refuses `steps` that end, or that stay somewhere before their end.
fn check_end(steps: &[RouteStep]) -> Result<(), RouteError> {
    let endless = |step: &RouteStep| matches!(step, RouteStep::Loiter { turns: None, .. });
    let last = steps.len().checked_sub(1).ok_or(RouteError::Empty)?;
    match steps.iter().position(endless) {
        Some(index) if index == last => Ok(()),
        Some(index) => Err(RouteError::Step {
            index,
            reason: "a loiter that is not the last step needs turns",
        }),
        None => Err(RouteError::Step {
            index: last,
            reason: "the last step must be a loiter without turns or a return to launch",
        }),
    }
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
        check_end(steps)?;
        let nodes = nodes(start_m, steps, airspeed_m_s, limits)?;
        let links = nodes
            .iter()
            .zip(nodes.iter().skip(1))
            .enumerate()
            .map(|(index, (one, two))| link(one, two, index))
            .collect::<Result<Vec<Link>, RouteError>>()?;
        legs(&nodes, &links, limits).map(|legs| Self { legs })
    }

    /// The route straight from `start_m` to a circle flown for good: onto the line that touches it,
    /// or onto the circle itself from inside it.
    ///
    /// # Errors
    ///
    /// As [`Route::plan`].
    pub fn loiter(
        start_m: Vec3<World>,
        step: RouteStep,
        airspeed_m_s: f64,
        limits: &TurnLimits,
    ) -> Result<Self, RouteError> {
        check_end(&[step])?;
        let nodes = nodes(start_m, &[step], airspeed_m_s, limits)?;
        let legs = nodes
            .iter()
            .zip(nodes.iter().skip(1))
            .flat_map(|(from, circle)| {
                let there = Link {
                    from: circle.center,
                    course_rad: toward(from.center, circle.center).1,
                    length_m: 0.0,
                };
                match link(from, circle, 0) {
                    Ok(line) => vec![
                        straight(from.height_m, &line, circle, (0.0, 0.0)),
                        for_good(circle, &line),
                    ],
                    Err(_) => vec![for_good(circle, &there)],
                }
            });
        Ok(Self {
            legs: legs.collect(),
        })
    }

    /// Its legs, in order.
    #[must_use]
    pub fn legs(&self) -> &[Leg] {
        &self.legs
    }
}

/// The line `along` to `node` from `height_m`, without what the arcs at its ends take off it.
fn straight(height_m: f64, along: &Link, node: &Node, (taken, cut): (f64, f64)) -> Leg {
    let length_m = along.length_m - taken - cut;
    Leg {
        shape: Shape::Line {
            from: moved(along.from, along.course_rad, taken, 0.0),
            course_rad: along.course_rad,
        },
        length_m,
        from_height_m: height_m,
        slope: (node.height_m - height_m) / length_m,
        airspeed_m_s: node.airspeed_m_s,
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
        let turns_back = !(-MAX_TURN_RAD..=MAX_TURN_RAD).contains(&change);
        if node.radius_m.is_none() && turns_back {
            let reason = "the course turns back on itself there; use a loiter";
            return Err(RouteError::Step { index, reason });
        }
        let bend = after.and_then(|next| turn(node, before, next, arc_m));
        let cut = bend.map_or(0.0, |(_, cut)| cut);
        if before.length_m <= taken + cut {
            let reason = "the leg to it is too short for the turns at its ends";
            return Err(RouteError::Step { index, reason });
        }
        found.push(straight(height_m, before, node, (taken, cut)));
        found.extend(match after {
            Some(_) => bend.map(|(arc, _)| arc),
            None => Some(for_good(node, before)),
        });
        (taken, height_m) = (cut, node.height_m);
    }
    Ok(found)
}
