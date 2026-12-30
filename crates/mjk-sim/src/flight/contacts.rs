//! What an aircraft touches: the ground under it
//! ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)), and what hangs from it
//! ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)), and what stands in its way
//! ([#60](https://github.com/MatthewK84/MJKPhysics/issues/60)).
//!
//! The integrator takes each step as if there were neither. Then the [`ContactWorld`] corrects its
//! end, Eqs. (CON-1) to (CON-10): a stage of its own after the step, by operator splitting. So flight
//! clear of the ground is the same to the last bit with it as without it.

use std::fmt;

use mjk_contact::{
    BodyId, ContactWorld, Fixture, Material, Placed, Ray, SceneError, Shape, SolveReport, Touch,
    distance,
};
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState};
use mjk_math::{Body, StateHash, StateHasher, Vec3, World};

use super::breakage::{Breakage, Hit, swept};
use super::crash::{CrashKind, CrashLog, Push};
use super::slung::Slung;
use crate::config::{Airframe, Collision, Ground, Obstacle, Payload, turned_inertia};
use crate::log::Channel;

/// What is logged of each step in which the ground was near.
pub const CONTACT_CHANNELS: [Channel; 6] = [
    Channel {
        name: "time",
        unit: "s",
    },
    Channel {
        name: "points",
        unit: "1",
    },
    Channel {
        name: "iterations",
        unit: "1",
    },
    Channel {
        name: "residual",
        unit: "m/s",
    },
    Channel {
        name: "impulse",
        unit: "N·s",
    },
    Channel {
        name: "approach",
        unit: "m/s",
    },
];

/// Why an airframe cannot touch the ground.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactsError {
    /// It has no `[collision]` table.
    NoShapes,
    /// The scene refuses it.
    Scene(SceneError),
}

impl fmt::Display for ContactsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoShapes => f.write_str("the airframe has no [collision] table"),
            Self::Scene(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for ContactsError {}

/// What stands around an aircraft.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Surroundings<'a> {
    /// The ground, if there is any.
    pub ground: Option<&'a Ground>,
    /// What stands on it.
    pub obstacles: &'a [Obstacle],
    /// True if propellers strike and parts come off.
    pub breakable: bool,
}

/// What is kept of an aircraft's crashes.
#[derive(Clone, Debug, PartialEq)]
struct Crashes {
    log: CrashLog,
    /// For each fixed shape, the number of what it belongs to in the log.
    others: Vec<usize>,
    /// The number of the first propeller among the aircraft's shapes.
    first: usize,
    breakage: Option<Breakage>,
}

/// An aircraft with what it can touch and what hangs from it.
#[derive(Clone, Debug, PartialEq)]
pub struct Contacts {
    world: ContactWorld,
    aircraft: BodyId,
    /// Its center of mass, airframe axes, m.
    cg_m: Vec3<Body>,
    /// What the ground is made of, if there is any.
    ground: Option<Material>,
    load: Option<Slung>,
    crashes: Option<Crashes>,
    /// Where the step would have ended without contacts.
    free: Option<RigidBodyState>,
    /// Where the step began.
    start: Option<RigidBodyState>,
    report: SolveReport,
}

/// The shapes of `collision`, their places from the center of mass.
fn shapes(airframe: &Airframe, collision: &Collision) -> Vec<(Fixture, Material)> {
    let cg_m = airframe.mass.cg_m();
    let shifted = collision.parts.iter().map(|part| Fixture {
        position_m: part.fixture.position_m - cg_m,
        ..part.fixture.clone()
    });
    let springs = collision.parts.iter().map(|part| part.spring);
    shifted
        .zip(springs)
        .map(|(fixture, spring)| {
            let material = Material {
                spring,
                ..collision.material
            };
            (fixture, material)
        })
        .collect()
}

/// Puts the ground and the obstacles into `world`. Gives, for each of its fixed shapes, the number of
/// what it belongs to, and the names of those, a load's last.
fn furnish(world: &mut ContactWorld, around: &Surroundings<'_>) -> (Vec<usize>, Vec<String>) {
    let mut others = Vec::new();
    let mut names = Vec::new();
    if let Some(own) = around.ground {
        if let Some(field) = &own.terrain {
            world.add_ground(field.clone(), own.material);
        } else {
            let place = (Vec3::zero(), own.attitude());
            world.add_fixed(Shape::HalfSpace, place, own.material);
        }
        others.push(names.len());
        names.push("the ground".to_owned());
    }
    for obstacle in around.obstacles {
        for part in &obstacle.parts {
            let place = (part.position_m, part.q_wp);
            world.add_fixed(part.shape.clone(), place, obstacle.kind.material());
            others.push(names.len());
        }
        names.push(obstacle.name.clone());
    }
    names.push("the load".to_owned());
    (others, names)
}

/// The names of the parts of `airframe`: its shapes', then its propellers', then its battery's.
fn part_names(airframe: &Airframe) -> Vec<String> {
    let shapes = airframe.collision.iter().flat_map(|own| &own.parts);
    let propellers = airframe.rotors.iter().map(|rotor| {
        let name = rotor.name.as_str();
        format!("propeller {name}")
    });
    let names = shapes.map(|part| part.name.clone()).chain(propellers);
    names.chain(["battery".to_owned()]).collect()
}

/// What `touch` does to `aircraft`, if it is one of the two. `others` are the numbers of what the fixed
/// shapes belong to; that of the load comes last.
fn hit(aircraft: BodyId, (others, load): (&[usize], Option<BodyId>), touch: &Touch) -> Option<Hit> {
    let [first_shape, second_shape] = touch.shapes;
    let (part, against, impulse_n_s) = if touch.second == Some(aircraft) {
        let is_fixed = touch.first.is_none();
        let other = others.get(first_shape).filter(|_| is_fixed)?;
        (second_shape, *other, touch.impulse_n_s)
    } else {
        let last = others.iter().max().map_or(0, |most| most + 1);
        let is_load = touch.first == Some(aircraft) && touch.second == load;
        (first_shape, is_load.then_some(last)?, -touch.impulse_n_s)
    };
    Some(Hit {
        push: Push {
            part,
            against,
            impulse_n_s,
            energy_j: touch.taken_j,
        },
        at_m: touch.position_m,
        approach_m_s: touch.approach_m_s,
    })
}

/// Where an aircraft of `airframe` stands on `ground` heading north, its center of mass above the
/// point `at_m` of it: the lowest of its shapes just touches.
///
/// # Errors
///
/// [`ContactsError::NoShapes`] if the airframe does not say what of it touches the ground.
pub fn standing(
    airframe: &Airframe,
    ground: &Ground,
    at_m: Vec3<World>,
) -> Result<RigidBodyState, ContactsError> {
    let collision = airframe.collision.as_ref().ok_or(ContactsError::NoShapes)?;
    let sunk = RigidBodyState::at_rest(at_m, ground.attitude());
    let surface = Placed {
        shape: &Shape::HalfSpace,
        position_m: at_m,
        q_wp: ground.attitude(),
    };
    let lowest_m = shapes(airframe, collision)
        .iter()
        .map(|(fixture, _)| distance(&surface, &fixture.placed(&sunk)).distance_m)
        .fold(0.0, f64::min);
    // Straight up takes it farther than along the ground's normal.
    let up = surface.q_wp.rotate(Vec3::new(0.0, 0.0, 1.0)).z;
    Ok(RigidBodyState {
        position_m: at_m + Vec3::new(0.0, 0.0, lowest_m / up),
        ..sunk
    })
}

impl Contacts {
    /// An aircraft of `airframe`, over `ground` if there is any.
    ///
    /// # Errors
    ///
    /// As [`Contacts::among`].
    pub fn new(airframe: &Airframe, ground: Option<&Ground>) -> Result<Self, ContactsError> {
        let around = Surroundings {
            ground,
            ..Surroundings::default()
        };
        Self::among(airframe, &around)
    }

    /// An aircraft of `airframe` among what is `around` it.
    ///
    /// # Errors
    ///
    /// [`ContactsError::NoShapes`] if there is something to touch and the airframe does not say what of
    /// it does.
    pub fn among(airframe: &Airframe, around: &Surroundings<'_>) -> Result<Self, ContactsError> {
        let mut world = ContactWorld::new();
        let (others, names) = furnish(&mut world, around);
        let mut parts = match &airframe.collision {
            Some(collision) => shapes(airframe, collision),
            None if others.is_empty() => Vec::new(),
            None => return Err(ContactsError::NoShapes),
        };
        let first = parts.len();
        let material = airframe.collision.as_ref().map(|own| own.material);
        let material = material.unwrap_or_default();
        if around.breakable {
            parts.extend(swept(airframe, material));
        }
        let aircraft = world
            .add_body(&airframe.mass, &parts)
            .map_err(ContactsError::Scene)?;
        let breakage = around.breakable.then(|| {
            let turned = |rotor| turned_inertia(airframe, rotor);
            let inertias: Vec<f64> = airframe.rotors.iter().map(turned).collect();
            let own = (aircraft, airframe);
            Breakage::new(&mut world, own, first, (&inertias, material))
        });
        let breakage = breakage.transpose().map_err(ContactsError::Scene)?;
        let is_logged = around.breakable || !around.obstacles.is_empty();
        let crashes = is_logged.then(|| Crashes {
            log: CrashLog::new(part_names(airframe), names),
            others,
            first,
            breakage,
        });
        Ok(Self {
            world,
            aircraft,
            cg_m: airframe.mass.cg_m(),
            ground: around.ground.map(|own| own.material),
            load: None,
            crashes,
            free: None,
            start: None,
            report: SolveReport::default(),
        })
    }

    /// Hangs `payload` under the aircraft, which hovers at `at`.
    ///
    /// # Errors
    ///
    /// [`ContactsError::Scene`] if there is no room for it.
    pub fn hang(&mut self, at: &RigidBodyState, payload: &Payload) -> Result<(), ContactsError> {
        let vehicle = (self.aircraft, at, self.cg_m);
        let material = self.ground.unwrap_or_default();
        let load = Slung::new(&mut self.world, vehicle, payload, material);
        self.load = Some(load.map_err(ContactsError::Scene)?);
        Ok(())
    }

    /// True if there is a ground.
    #[must_use]
    pub const fn has_ground(&self) -> bool {
        self.ground.is_some()
    }

    /// How far along `ray` the ground or an obstacle is, m; none if nothing is that near.
    #[must_use]
    pub fn distance_m(&self, ray: &Ray) -> Option<f64> {
        self.world.ray_cast(ray).map(|hit| hit.distance_m)
    }

    /// The load that hangs from the aircraft, if one does.
    #[must_use]
    pub const fn load(&self) -> Option<&Slung> {
        self.load.as_ref()
    }

    /// What the aircraft ran into, if that is kept.
    #[must_use]
    pub fn crash_log(&self) -> Option<&CrashLog> {
        self.crashes.as_ref().map(|own| &own.log)
    }

    /// What of the aircraft can break, and what has.
    #[must_use]
    pub fn breakage(&self) -> Option<&Breakage> {
        self.crashes.as_ref().and_then(|own| own.breakage.as_ref())
    }

    /// Lets the propeller of `rotor` come off in the next step, if it can.
    pub fn loosen(&mut self, rotor: usize) {
        let breakage = self.crashes.as_mut().and_then(|own| own.breakage.as_mut());
        if let Some(own) = breakage {
            own.loosen(rotor);
        }
    }

    /// Notes where a step begins.
    pub fn begin(&mut self, body: &RigidBodyCoordinates) {
        self.start = body.to_state();
    }

    /// Corrects the end of a step of `dt_s`. A state that is not finite stays as it is.
    pub fn finish(&mut self, body: &mut RigidBodyCoordinates, dt_s: f64) {
        let Some((start, free)) = self.start.zip(body.to_state()) else {
            return;
        };
        self.world.place(self.aircraft, &start, &free);
        self.free = Some(free);
        if let Some(load) = &self.load {
            load.place(&mut self.world, dt_s);
        }
        let mut breakage = self.crashes.as_mut().and_then(|own| own.breakage.as_mut());
        if let Some(own) = &mut breakage {
            own.place(&mut self.world, dt_s);
        }
        self.report = self.world.solve(dt_s);
        if let Some(load) = &mut self.load {
            load.follow(&self.world, dt_s);
        }
        if let Some(own) = &mut breakage {
            own.follow(&self.world);
        }
        let end = self.world.state(self.aircraft);
        if let Some(moved) = end.filter(|end| *end != free) {
            *body = RigidBodyCoordinates::from(moved);
        }
    }

    /// Notes what the aircraft ran into in the step of `dt_s` that ended at `time_s` in `body`, its
    /// rotors turning at `speeds_rad_s`; stops those that strike something, and lets go of what
    /// breaks off.
    pub fn crash(
        &mut self,
        (time_s, dt_s): (f64, f64),
        body: &mut RigidBodyCoordinates,
        speeds_rad_s: &mut [f64],
    ) {
        let ends = self.free.zip(body.to_state());
        let Some((own, (free, end))) = self.crashes.as_mut().zip(ends) else {
            return;
        };
        let load = self.load.as_ref().map(Slung::body);
        let named = (own.others.as_slice(), load);
        let touches = self.world.touches();
        let hits = touches.filter_map(|touch| hit(self.aircraft, named, &touch));
        let mut state = end;
        if let Some(breakage) = &mut own.breakage {
            let noted = (time_s, &mut own.log);
            breakage.strike(noted, hits.clone(), &mut state, speeds_rad_s);
        }
        for found in hits {
            let is_frame = found.push.part < own.first;
            let kind = if is_frame {
                CrashKind::Impact
            } else {
                CrashKind::Strike
            };
            own.log.note(time_s, &found.push, kind, found.approach_m_s);
        }
        if let Some(breakage) = &mut own.breakage {
            breakage.jolt(&free, &state, dt_s);
            breakage.shed((time_s, &mut own.log), &mut self.world, &mut state);
            let cg_m = breakage.props().cg_m();
            if let Some(slung) = &mut self.load {
                slung.recenter(cg_m - self.cg_m);
            }
            self.cg_m = cg_m;
        }
        if state != end {
            *body = RigidBodyCoordinates::from(state);
        }
    }

    /// How the last step's impulses were found.
    #[must_use]
    pub const fn report(&self) -> &SolveReport {
        &self.report
    }

    /// Where the ground pushed in the last step.
    pub fn touches(&self) -> impl Iterator<Item = Touch> + Clone {
        self.world.touches()
    }

    /// True if the ground pushed the aircraft itself in the last step.
    #[must_use]
    pub fn is_grounded(&self) -> bool {
        self.touches()
            .any(|touch| [touch.first, touch.second] == [None, Some(self.aircraft)])
    }

    /// The last step, at `time_s`, in the order of [`CONTACT_CHANNELS`]: its impulse is the sum of the
    /// points' normal ones, and its approach the fastest of theirs. None if nothing had to be solved.
    #[must_use]
    pub fn row(&self, time_s: f64) -> Option<[f64; CONTACT_CHANNELS.len()]> {
        if self.report.points == 0 || self.world.is_asleep(self.aircraft) {
            return None;
        }
        let points = u32::try_from(self.report.points).map_or(f64::INFINITY, f64::from);
        let normal = |touch: Touch| touch.normal.dot(touch.impulse_n_s);
        let speeds = self.touches().map(|touch| touch.approach_m_s);
        Some([
            time_s,
            points,
            f64::from(self.report.iterations),
            self.report.residual_m_s,
            self.touches().map(normal).fold(0.0, |sum, own| sum + own),
            speeds.fold(0.0, f64::max),
        ])
    }
}

impl StateHash for Contacts {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.world.hash_state(hasher);
        if let Some(load) = &self.load {
            load.hash_state(hasher);
        }
        if let Some(own) = &self.crashes {
            own.log.hash_state(hasher);
            if let Some(breakage) = &own.breakage {
                breakage.hash_state(hasher);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use mjk_contact::{BodyId, ContactWorld, Touch};
    use mjk_dynamics::mass::MassProperties;
    use mjk_math::{Mat3, Vec3};

    use super::hit;

    /// The aircraft, its load and a part that came off it.
    fn bodies() -> Option<[BodyId; 3]> {
        let mut world = ContactWorld::new();
        let props = MassProperties::new(1.0, Vec3::zero(), Mat3::identity()).ok()?;
        let mut add = || world.add_body(&props, &[]).ok();
        Some([add()?, add()?, add()?])
    }

    /// A touch of the third shape of `first` and the second of `second`, which it pushes north.
    fn touch(first: Option<BodyId>, second: BodyId) -> Touch {
        Touch {
            first,
            second: Some(second),
            position_m: Vec3::new(1.0, 2.0, 3.0),
            normal: Vec3::new(1.0, 0.0, 0.0),
            impulse_n_s: Vec3::new(5.0, 0.0, 0.0),
            approach_m_s: 0.5,
            taken_j: 0.25,
            shapes: [2, 1],
        }
    }

    /// Of all touches, only the aircraft's with something fixed and with its load are its own, and the
    /// impulse is the one on the aircraft.
    #[test]
    fn a_hit_is_the_aircrafts_own() {
        let [aircraft, load, part] = bodies().expect("three bodies");
        let of = |first, second| {
            let found = hit(aircraft, (&[0, 0, 1], Some(load)), &touch(first, second));
            found.map(|own| (own.push.part, own.push.against, own.push.impulse_n_s.x))
        };
        assert_eq!(of(None, aircraft), Some((1, 1, 5.0)));
        assert_eq!(of(Some(aircraft), load), Some((2, 2, -5.0)));
        assert_eq!(of(Some(aircraft), part), None);
        assert_eq!(of(Some(part), load), None);
        assert_eq!(of(None, load), None);
        let whole = hit(aircraft, (&[0, 0, 1], None), &touch(None, aircraft)).expect("a hit");
        assert_eq!(whole.at_m, Vec3::new(1.0, 2.0, 3.0));
        let numbers = [whole.push.energy_j, whole.approach_m_s].map(f64::to_bits);
        assert_eq!(numbers, [0.25_f64, 0.5].map(f64::to_bits));
    }
}
