//! A joint while the impulses of a step are sought, Eqs. (JNT-1) to (JNT-8).
//!
//! It acts twice in each step, as the RATTLE method does: first so that the ends are together where
//! the step ends, then so that they do not move apart there. That leaves no drift to correct, and
//! hardly changes the energy.

use mjk_math::{Body, Mat3, Rotation, StateHash, StateHasher, Vec3, World, larger, smaller};

use crate::body::{Mover, Pair, pair};
use crate::joint::Joint;

/// The two times that a joint acts in a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Phase {
    /// Before the bodies move for so many seconds: the ends must meet where the step ends.
    Reach(f64),
    /// After they have moved: the ends must not part.
    Settle,
}

/// The impulses of one phase, on the second body.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Load {
    /// N·s.
    push: Vec3<World>,
    /// Across a hinge's axis, N·m·s.
    turn: Vec3<World>,
    /// At a hinge's lower and upper limit, N·m·s, toward the angles between.
    stops: [f64; 2],
}

/// What does not change while the impulses of a phase are sought.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Lever {
    /// The ends from the bodies' centers of mass, world axes, m.
    arms_m: [Vec3<World>; 2],
    /// Along the rope from the first end to the second, or along the hinge.
    along: Vec3<World>,
    /// The mass that an impulse along the rope moves, kg.
    mass_kg: f64,
    /// The impulse for each m/s at which the ends part, Eq. (JNT-3), kg.
    masses_kg: Mat3<World>,
    /// The impulse that keeps the ends together while a turning impulse acts, for each N·m·s of it,
    /// Eq. (JNT-6), 1/m.
    follow_1_m: Mat3<World>,
    /// The turning impulse across the hinge for each rad/s, Eq. (JNT-7), kg·m².
    inertias_kg_m2: Mat3<World>,
    /// That about the hinge, kg·m².
    inertia_kg_m2: f64,
}

/// A joint in a scene.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Link {
    /// The numbers of its bodies.
    pub bodies: [usize; 2],
    ends_m: [Vec3<Body>; 2],
    joint: Joint,
    /// The impulses of the two phases.
    reach: Load,
    settle: Load,
    lever: Lever,
}

impl Default for Lever {
    fn default() -> Self {
        Self {
            arms_m: [Vec3::zero(); 2],
            along: Vec3::zero(),
            mass_kg: 0.0,
            masses_kg: Mat3::zero(),
            follow_1_m: Mat3::zero(),
            inertias_kg_m2: Mat3::zero(),
            inertia_kg_m2: 0.0,
        }
    }
}

impl StateHash for Link {
    /// What it keeps from step to step: its impulses.
    fn hash_state(&self, hasher: &mut StateHasher) {
        for load in [&self.reach, &self.settle] {
            load.push.hash_state(hasher);
            load.turn.hash_state(hasher);
            load.stops.hash_state(hasher);
        }
    }
}

/// Where two bodies are: their centers of mass, m, and their axes.
type Places = [(Vec3<World>, Rotation<World, Body>); 2];

/// Where the bodies are, or will be, when the phase's condition has to hold.
fn places([one, other]: [&Mover; 2], phase: Phase) -> Places {
    match phase {
        Phase::Reach(dt_s) => [one.ahead(dt_s), other.ahead(dt_s)],
        Phase::Settle => [one.moved(), other.moved()],
    }
}

/// The angle of a hinge about `axis`, rad, Eq. (JNT-8).
fn angle_rad(places: &Places, axis: Vec3<Body>, q_rest: Rotation<Body, Body>) -> f64 {
    let [(_, q_one), (_, q_other)] = *places;
    let turned = q_one.inverse() * q_other * q_rest.inverse();
    turned.log().dot(axis)
}

/// The impulse for each unit of speed across a unit vector alone: the inverse of `yielding` within
/// the plane across `along`.
fn across(yielding: Mat3<World>, along: Vec3<World>) -> Mat3<World> {
    let line = Mat3::outer(along, along);
    let plane = Mat3::identity() - line;
    let within = plane * yielding * plane;
    (within + line)
        .inverse()
        .map_or_else(Mat3::zero, |own| plane * own)
}

impl Lever {
    fn new(link: &Link, [one, other]: [&Mover; 2], places: &Places) -> Self {
        let [(place_one, q_one), (place_other, q_other)] = *places;
        let [end_one, end_other] = link.ends_m;
        let arms_m = [q_one.rotate(end_one), q_other.rotate(end_other)];
        let [arm_one, arm_other] = arms_m;
        let apart = place_other + arm_other - place_one - arm_one;
        let blank = Self {
            arms_m,
            ..Self::default()
        };
        let yielding = one.yielding_at(arm_one) + other.yielding_at(arm_other);
        let masses_kg = yielding.inverse().unwrap_or_else(Mat3::zero);
        match link.joint {
            Joint::Rope { .. } => {
                let along = apart.normalized().unwrap_or_else(Vec3::zero);
                Self {
                    along,
                    mass_kg: 1.0 / along.dot(yielding * along),
                    ..blank
                }
            }
            Joint::Ball => Self { masses_kg, ..blank },
            Joint::Hinge { axis, .. } => {
                let along = q_one.rotate(axis);
                // How fast each turning impulse makes the ends part.
                let parting =
                    Mat3::skew(arm_one) * one.turning() + Mat3::skew(arm_other) * other.turning();
                let follow_1_m = masses_kg * parting;
                let turning = one.turning() + other.turning() - parting.transpose() * follow_1_m;
                Self {
                    along,
                    masses_kg,
                    follow_1_m,
                    inertias_kg_m2: across(turning, along),
                    inertia_kg_m2: 1.0 / along.dot(turning * along),
                    ..blank
                }
            }
        }
    }
}

impl Link {
    pub fn new(bodies: [usize; 2], ends_m: [Vec3<Body>; 2], joint: Joint) -> Self {
        Self {
            bodies,
            ends_m,
            joint,
            reach: Load::default(),
            settle: Load::default(),
            lever: Lever::default(),
        }
    }

    /// Measures the end on `body` from a center of mass that has moved by `by_m`.
    pub fn recenter(&mut self, body: usize, by_m: Vec3<Body>) {
        for (own, end_m) in self.bodies.iter().zip(&mut self.ends_m) {
            if *own == body {
                *end_m -= by_m;
            }
        }
    }

    /// True if the bodies touch at the joint for good.
    pub const fn is_tight(&self) -> bool {
        matches!(self.joint, Joint::Ball | Joint::Hinge { .. })
    }

    /// True if one of its bodies holds the other: a rope does so once the step would stretch it.
    pub fn is_holding(&self, movers: &[Mover]) -> bool {
        let Joint::Rope { length_m } = self.joint else {
            return true;
        };
        let ends = self.bodies.iter().zip(self.ends_m).map(|(body, end_m)| {
            let free = movers.get(*body).map(|mover| mover.free);
            free.map(|state| state.position_m + state.q_wb.rotate(end_m))
        });
        let apart = ends
            .flatten()
            .reduce(|one, other| other - one)
            .unwrap_or_else(Vec3::zero);
        apart.norm().total_cmp(&length_m).is_gt()
    }

    /// True if it acts on its bodies in this step.
    pub fn is_acting(&self) -> bool {
        self.is_tight() || self.reach.push != Vec3::zero()
    }

    /// The impulse on the second body in the last step, N·s, and the turning impulse, N·m·s.
    pub fn impulses(&self) -> [Vec3<World>; 2] {
        let sum = |load: &Load| {
            let [low, high] = load.stops;
            load.turn + self.lever.along * (low - high)
        };
        [
            self.reach.push + self.settle.push,
            sum(&self.reach) + sum(&self.settle),
        ]
    }

    const fn load(&mut self, phase: Phase) -> &mut Load {
        match phase {
            Phase::Reach(_) => &mut self.reach,
            Phase::Settle => &mut self.settle,
        }
    }

    /// Begins a phase from the impulses it had in the last step, Eq. (CON-8).
    pub fn begin(&mut self, movers: &mut [Mover], phase: Phase) {
        let Some([one, other]) = pair(movers, self.bodies) else {
            return;
        };
        // The first phase pushes along the joint as it was at the start of the step.
        let now = match phase {
            Phase::Reach(_) => [one.at_start(), other.at_start()],
            Phase::Settle => [one.moved(), other.moved()],
        };
        self.lever = Lever::new(self, [one, other], &now);
        let along = self.lever.along;
        let last = *self.load(phase);
        let load = self.warm(last, phase == Phase::Settle);
        *self.load(phase) = load;
        let [low, high] = load.stops;
        let turn = load.turn + along * (low - high);
        self.push([one, other], load.push, turn);
    }

    /// What to start a phase from, given its impulses in the last step. In the second phase a rope that
    /// did not act in the first has nothing to do, and a stop starts from nothing.
    fn warm(&self, last: Load, is_second: bool) -> Load {
        let along = self.lever.along;
        if !self.is_tight() {
            let pull = smaller(last.push.dot(along), 0.0);
            let is_slack = is_second && !self.is_acting();
            return Load {
                push: if is_slack { Vec3::zero() } else { along * pull },
                ..Load::default()
            };
        }
        Load {
            push: last.push,
            turn: last.turn - along * last.turn.dot(along),
            stops: if is_second { [0.0; 2] } else { last.stops },
        }
    }

    /// Pushes and turns the first body back and the second forward.
    fn push(&self, [one, other]: Pair<'_>, push_n_s: Vec3<World>, turn_n_m_s: Vec3<World>) {
        let [arm_one, arm_other] = self.lever.arms_m;
        one.push(-push_n_s, -one.spin(arm_one.cross(push_n_s) + turn_n_m_s));
        other.push(push_n_s, other.spin(arm_other.cross(push_n_s) + turn_n_m_s));
    }

    /// Turns the second body forward and the first back, and keeps their ends together.
    fn twist(&mut self, both: Pair<'_>, turn_n_m_s: Vec3<World>, phase: Phase) {
        let push_n_s = self.lever.follow_1_m * turn_n_m_s;
        self.load(phase).push += push_n_s;
        self.push(both, push_n_s, turn_n_m_s);
    }

    /// One pass over the joint. Gives the largest change of the speeds at which the ends part, m/s,
    /// and turn, rad/s.
    pub fn solve(&mut self, movers: &mut [Mover], phase: Phase) -> f64 {
        let Some([one, other]) = pair(movers, self.bodies) else {
            return 0.0;
        };
        match self.joint {
            Joint::Rope { length_m } => self.pull([one, other], length_m, phase),
            Joint::Ball => self.join([one, other], phase),
            Joint::Hinge {
                axis,
                q_rest,
                limits_rad,
            } => {
                let on = (axis, q_rest);
                let joined = self.join([&mut *one, &mut *other], phase);
                let turned = self.align([&mut *one, &mut *other], on, phase);
                let limits = limits_rad.unwrap_or([f64::NEG_INFINITY, f64::INFINITY]);
                let stopped = self.stop([one, other], on, (limits, phase));
                larger(larger(joined, turned), stopped)
            }
        }
    }

    /// The way from the first end to the second at the end of the step, m, Eq. (JNT-1).
    fn apart_m(&self, places: &Places) -> Vec3<World> {
        let [(place_one, q_one), (place_other, q_other)] = *places;
        let [end_one, end_other] = self.ends_m;
        place_other + q_other.rotate(end_other) - place_one - q_one.rotate(end_one)
    }

    /// The speed at which the ends part, m/s.
    fn parting_m_s(&self, [one, other]: [&Mover; 2]) -> Vec3<World> {
        let [arm_one, arm_other] = self.lever.arms_m;
        other.velocity_at(arm_other) - one.velocity_at(arm_one)
    }

    /// The rope: it pulls so that it is no longer than it is, Eqs. (JNT-2) and (JNT-5).
    fn pull(&mut self, [one, other]: Pair<'_>, length_m: f64, phase: Phase) -> f64 {
        let Lever { along, mass_kg, .. } = self.lever;
        let too_fast_m_s = match phase {
            Phase::Reach(dt_s) => {
                let apart_m = self.apart_m(&places([one, other], phase)).norm();
                (apart_m - length_m) / dt_s
            }
            Phase::Settle if self.is_acting() => self.parting_m_s([one, other]).dot(along),
            Phase::Settle => return 0.0,
        };
        let load = self.load(phase);
        let before = load.push.dot(along);
        let now = smaller(before - too_fast_m_s * mass_kg, 0.0);
        load.push = along * now;
        self.push([one, other], along * (now - before), Vec3::zero());
        (now - before).abs() / mass_kg
    }

    /// The ends stay together, Eqs. (JNT-3) and (JNT-5).
    fn join(&mut self, [one, other]: Pair<'_>, phase: Phase) -> f64 {
        let parting_m_s = match phase {
            Phase::Reach(dt_s) => self.apart_m(&places([one, other], phase)) / dt_s,
            Phase::Settle => self.parting_m_s([one, other]),
        };
        let change = self.lever.masses_kg * -parting_m_s;
        self.load(phase).push += change;
        self.push([one, other], change, Vec3::zero());
        parting_m_s.norm()
    }

    /// The hinge's axes on both bodies stay parallel, Eq. (JNT-7).
    fn align(
        &mut self,
        [one, other]: Pair<'_>,
        (axis, q_rest): (Vec3<Body>, Rotation<Body, Body>),
        phase: Phase,
    ) -> f64 {
        let turning_rad_s = match phase {
            Phase::Reach(dt_s) => {
                let [(_, q_one), (_, q_other)] = places([one, other], phase);
                let own = q_other.rotate(q_rest.inverse().rotate(axis));
                q_one.rotate(axis).cross(own) / dt_s
            }
            Phase::Settle => other.omega_rad_s - one.omega_rad_s,
        };
        let change = self.lever.inertias_kg_m2 * -turning_rad_s;
        self.load(phase).turn += change;
        self.twist([one, other], change, phase);
        let along = self.lever.along;
        (turning_rad_s - along * turning_rad_s.dot(along)).norm()
    }

    /// The hinge's angle stays within its limits, Eq. (JNT-8).
    fn stop(
        &mut self,
        [one, other]: Pair<'_>,
        (axis, q_rest): (Vec3<Body>, Rotation<Body, Body>),
        (range_rad, phase): ([f64; 2], Phase),
    ) -> f64 {
        let Lever {
            along,
            inertia_kg_m2,
            ..
        } = self.lever;
        let mut changed = 0.0_f64;
        for (side, toward) in [(0, along), (1, -along)] {
            let reached = self.reach.stops.get(side).copied();
            let limit_rad = range_rad.get(side).copied().unwrap_or_default();
            let short_rad = |angle: f64| match side {
                0 => limit_rad - angle,
                _ => angle - limit_rad,
            };
            let closing_rad_s = match phase {
                Phase::Reach(dt_s) => {
                    let angle = angle_rad(&places([&*one, &*other], phase), axis, q_rest);
                    short_rad(angle) / dt_s
                }
                Phase::Settle if reached.is_some_and(|own| own > 0.0) => {
                    (one.omega_rad_s - other.omega_rad_s).dot(toward)
                }
                Phase::Settle => continue,
            };
            let Some(stop) = self.load(phase).stops.get_mut(side) else {
                continue;
            };
            let now = larger(*stop + closing_rad_s * inertia_kg_m2, 0.0);
            let change = now - *stop;
            *stop = now;
            self.twist([&mut *one, &mut *other], toward * change, phase);
            changed = larger(changed, change.abs() / inertia_kg_m2);
        }
        changed
    }
}
