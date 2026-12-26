//! Sleep: bodies that have come to rest on the ground are held still until something changes,
//! Eq. (CON-10).

use mjk_dynamics::RigidBodyState;
use mjk_math::{StateHash, StateHasher, Vec3, World};

use crate::body::Mover;
use crate::point::Point;

/// The speed below which a body counts as still, m/s.
const STILL_M_S: f64 = 2e-3;

/// How long a body must be still before it sleeps, s.
const SETTLE_S: f64 = 0.5;

/// The change of a sleeping body's acceleration that wakes it, m/s².
const WAKE_M_S2: f64 = 0.05;

/// What a body's rest is judged by.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rest {
    /// How long it has been still, s.
    still_s: f64,
    /// What drove it when it fell asleep: the change of its velocities by a step without contacts.
    asleep: Option<[Vec3<World>; 2]>,
}

/// The velocities of a body in `state`, m/s: of its center of mass, and of its turning at its
/// farthest point.
fn speeds(state: &RigidBodyState, reach_m: f64) -> [Vec3<World>; 2] {
    [
        state.velocity_m_s,
        state.q_wb.rotate(state.omega_rad_s) * reach_m,
    ]
}

/// How much a step without contacts changes the two velocities, m/s.
fn drive(mover: &Mover, reach_m: f64) -> [Vec3<World>; 2] {
    let [before, turning_before] = speeds(&mover.start, reach_m);
    let [after, turning_after] = speeds(&mover.free, reach_m);
    [after - before, turning_after - turning_before]
}

impl Rest {
    pub const fn is_asleep(&self) -> bool {
        self.asleep.is_some()
    }

    /// Wakes the body if what drives it has changed since it fell asleep.
    fn watch(&mut self, mover: &Mover, reach_m: f64, dt_s: f64) {
        // It is held at rest, so a velocity it starts with is a push too.
        let now = speeds(&mover.free, reach_m);
        let holds = |then: &[Vec3<World>; 2]| {
            let mut changes = then.iter().zip(now).map(|(old, new)| (new - *old).norm());
            changes.all(|change| change <= WAKE_M_S2 * dt_s)
        };
        if !self.asleep.as_ref().is_none_or(holds) {
            *self = Self::default();
        }
    }

    /// Counts how long the body has been still.
    fn count(&mut self, mover: &Mover, reach_m: f64, dt_s: f64) {
        let fastest = mover.velocity_m_s.norm() + mover.omega_rad_s.norm() * reach_m;
        self.still_s = if fastest.total_cmp(&STILL_M_S).is_lt() {
            self.still_s + dt_s
        } else {
            0.0
        };
    }
}

impl StateHash for Rest {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.still_s.hash_state(hasher);
        u32::from(self.is_asleep()).hash_state(hasher);
        for velocity in self.asleep.iter().flatten() {
            velocity.hash_state(hasher);
        }
    }
}

/// The bodies that hold each other up: for each its group's number, the least of the group's
/// bodies. The world, body zero, holds everything without joining it.
fn groups(
    bodies: usize,
    touching: &(impl Iterator<Item = [usize; 2]> + Clone),
    group: &mut Vec<usize>,
) {
    group.clear();
    group.extend(0..bodies);
    // Each pass carries the least number at least one body further.
    for _ in 0..bodies {
        let mut changed = false;
        for both in touching.clone().filter(|both| !both.contains(&0)) {
            changed |= join(group, both);
        }
        if !changed {
            break;
        }
    }
}

/// Gives two bodies the lesser of their groups' numbers. True if that changed one.
fn join(group: &mut [usize], bodies: [usize; 2]) -> bool {
    let numbers = bodies.map(|body| group.get(body).copied());
    let least = numbers.into_iter().flatten().min().unwrap_or_default();
    for body in bodies {
        if let Some(number) = group.get_mut(body) {
            *number = least;
        }
    }
    numbers.into_iter().flatten().any(|number| number != least)
}

/// The state of rest of all bodies.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Rests {
    rests: Vec<Rest>,
    group: Vec<usize>,
}

impl StateHash for Rests {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.rests.hash_state(hasher);
    }
}

impl Rests {
    pub fn add(&mut self) {
        self.rests.push(Rest::default());
        self.group.push(0);
    }

    pub fn is_asleep(&self, body: usize) -> bool {
        self.rests.get(body).is_some_and(Rest::is_asleep)
    }

    /// The number of sleeping bodies.
    pub fn asleep(&self) -> usize {
        self.rests.iter().filter(|rest| rest.is_asleep()).count()
    }

    /// True if every body of the group `number` passes `test`.
    fn all(&self, number: usize, test: impl Fn(&Rest) -> bool) -> bool {
        let mut members = self.group.iter().zip(&self.rests);
        members.all(|(own, rest)| *own != number || test(rest))
    }

    /// Before the impulses act: wakes each group one of whose bodies is awake or driven otherwise
    /// than when it fell asleep.
    pub fn wake(
        &mut self,
        movers: &[Mover],
        reaches_m: &[f64],
        touching: &(impl Iterator<Item = [usize; 2]> + Clone),
        dt_s: f64,
    ) {
        for ((rest, mover), reach_m) in self.rests.iter_mut().zip(movers).zip(reaches_m) {
            rest.watch(mover, *reach_m, dt_s);
        }
        groups(movers.len(), touching, &mut self.group);
        for body in 1..self.rests.len() {
            let number = self.group.get(body).copied().unwrap_or_default();
            let is_disturbed = !self.all(number, Rest::is_asleep);
            let rest = self.rests.get_mut(body).filter(|rest| rest.is_asleep());
            // It has to come to rest anew.
            if let Some(sleeper) = rest.filter(|_| is_disturbed) {
                *sleeper = Rest::default();
            }
        }
    }

    /// After the impulses have acted: lets each group sleep whose bodies have all been still for
    /// long enough, one of them on the world.
    pub fn settle(&mut self, movers: &[Mover], reaches_m: &[f64], points: &[Point], dt_s: f64) {
        for ((rest, mover), reach_m) in self.rests.iter_mut().zip(movers).zip(reaches_m) {
            rest.count(mover, *reach_m, dt_s);
        }
        for body in 1..self.rests.len() {
            let number = self.group.get(body).copied().unwrap_or_default();
            let is_held = points.iter().any(|point| {
                let holds = |own: &usize| *own != 0 && self.group.get(*own) == Some(&number);
                point.bodies.contains(&0) && point.is_pushing() && point.bodies.iter().any(holds)
            });
            let is_still = self.all(number, |rest| rest.still_s >= SETTLE_S);
            let state = movers.get(body).zip(reaches_m.get(body));
            let drives = state.map(|(mover, reach_m)| drive(mover, *reach_m));
            if let Some(rest) = self.rests.get_mut(body).filter(|_| is_held && is_still) {
                rest.asleep = rest.asleep.or(drives);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Rest, Rests, drive, groups, join};
    use crate::body::Mover;
    use crate::point::tests::{ball, below};
    use mjk_dynamics::RigidBodyState;
    use mjk_math::{StateHash, StateHasher, Vec3, World};

    const DT_S: f64 = 1e-3;

    fn hash(own: &impl StateHash) -> u64 {
        let mut hasher = StateHasher::new();
        own.hash_state(&mut hasher);
        hasher.finish()
    }

    /// The fingerprint counts how long a body has been still, and what it fell asleep under.
    #[test]
    fn a_rest_has_its_fingerprint() {
        let drive = |down: f64| Some([Vec3::new(0.0, 0.0, down), Vec3::zero()]);
        let rests = [
            (0.0, None),
            (0.1, None),
            (0.1, drive(0.0)),
            (0.1, drive(0.1)),
        ];
        let hashes = rests.map(|(still_s, asleep)| {
            let rest = Rest { still_s, asleep };
            let both = Rests {
                rests: vec![Rest::default(), rest],
                group: vec![0; 2],
            };
            assert_ne!(hash(&rest), hash(&both));
            hash(&both)
        });
        let [awake, still, asleep, driven] = hashes;
        assert!(awake != still && still != asleep && asleep != driven);
    }

    /// A mover that starts at the velocities `before` and would end the step at `after`.
    fn driven(before: [Vec3<World>; 2], after: [Vec3<World>; 2]) -> Mover {
        let mut mover = ball(Vec3::zero());
        let still = mover.start;
        let [start, free] = [before, after].map(|[velocity_m_s, turning]| RigidBodyState {
            velocity_m_s,
            omega_rad_s: Vec3::from_array(turning.to_array()),
            ..still
        });
        mover.begin(&start, &free);
        mover
    }

    #[test]
    fn what_drives_a_body_is_the_change_of_its_velocities() {
        let before = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 2.0, 0.0)];
        let after = [Vec3::new(4.0, 0.0, 0.0), Vec3::new(0.0, 7.0, 0.0)];
        let [moved, turned] = drive(&driven(before, after), 0.5);
        assert!((moved - Vec3::new(3.0, 0.0, 0.0)).norm() < 1e-15);
        assert!((turned - Vec3::new(0.0, 2.5, 0.0)).norm() < 1e-15);
    }

    /// Both ways of moving count: 1.2 mm/s of travel, and 1.2 mm/s of turning 0.1 m out.
    #[test]
    fn a_body_is_still_while_no_point_of_it_is_fast() {
        let (along, about) = (Vec3::new(1.2e-3, 0.0, 0.0), Vec3::new(0.0, 0.012, 0.0));
        let mut rest = Rest::default();
        for velocities in [[along, Vec3::zero()], [Vec3::zero(), about]] {
            rest.count(&driven(velocities, velocities), 0.1, DT_S);
        }
        assert!((rest.still_s - 2.0 * DT_S).abs() < 1e-15);
        rest.count(&driven([along, about], [along, about]), 0.1, DT_S);
        assert!(rest.still_s.abs() < 1e-15);
    }

    #[test]
    fn a_group_reaches_through_all_that_touch() {
        let movers = [ball(Vec3::zero()); 2];
        let touching = |bodies: [usize; 2]| below(&movers, bodies, 0.0);
        // In this order one pass carries the least number only one body on.
        let points = [[3, 4], [2, 3], [1, 2], [0, 5], [0, 1]].map(touching);
        let mut group = Vec::new();
        groups(7, &points.iter().map(|point| point.bodies), &mut group);
        assert_eq!(group, [0, 1, 1, 1, 1, 5, 6]);
        assert!(!join(&mut group, [1, 4]));
        assert!(join(&mut group, [5, 6]));
        assert_eq!(group, [0, 1, 1, 1, 1, 5, 5]);
    }

    /// Of four still bodies, one stands on the world, two push only each other and one is alone.
    #[test]
    fn only_what_stands_on_the_world_falls_asleep() {
        let still = ball(Vec3::zero());
        let movers = [Mover::world(), still, still, still, still];
        let mut rests = Rests::default();
        for _ in &movers {
            rests.add();
        }
        let falling = ball(Vec3::new(0.0, 0.0, 1.0));
        let points = [[0, 1], [2, 3]].map(|bodies| {
            let mut pair = [Mover::world(), falling];
            let mut point = below(&pair, [0, 1], 0.0);
            point.solve(&mut pair, None, DT_S);
            point.bodies = bodies;
            point
        });
        assert!(points.iter().all(super::Point::is_pushing));
        let reaches_m = [0.1; 5];
        for _ in 0..600 {
            let touching = points.iter().map(|point| point.bodies);
            rests.wake(&movers, &reaches_m, &touching, DT_S);
            rests.settle(&movers, &reaches_m, &points, DT_S);
        }
        let asleep = [0, 1, 2, 3, 4].map(|body| rests.is_asleep(body));
        assert_eq!(asleep, [false, true, false, false, false]);
    }
}
