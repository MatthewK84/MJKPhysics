//! What an aircraft touches: the ground under it
//! ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)), and what hangs from it
//! ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)).
//!
//! The integrator takes each step as if there were neither. Then the [`ContactWorld`] corrects its
//! end, Eqs. (CON-1) to (CON-10): a stage of its own after the step, by operator splitting. So flight
//! clear of the ground is the same to the last bit with it as without it.

use std::fmt;

use mjk_contact::{
    BodyId, ContactWorld, Fixture, Material, Placed, SceneError, Shape, SolveReport, Touch,
    distance,
};
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState};
use mjk_math::{Body, StateHash, StateHasher, Vec3, World};

use super::slung::Slung;
use crate::config::{Airframe, Collision, Ground, Payload};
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
    /// [`ContactsError::NoShapes`] if there is a ground and the airframe does not say what of it
    /// touches that.
    pub fn new(airframe: &Airframe, ground: Option<&Ground>) -> Result<Self, ContactsError> {
        let mut world = ContactWorld::new();
        if let Some(own) = ground {
            let place = (Vec3::zero(), own.attitude());
            world.add_fixed(Shape::HalfSpace, place, own.material);
        }
        let parts = match &airframe.collision {
            Some(collision) => shapes(airframe, collision),
            None if ground.is_some() => return Err(ContactsError::NoShapes),
            None => Vec::new(),
        };
        let aircraft = world
            .add_body(&airframe.mass, &parts)
            .map_err(ContactsError::Scene)?;
        Ok(Self {
            world,
            aircraft,
            cg_m: airframe.mass.cg_m(),
            ground: ground.map(|own| own.material),
            load: None,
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

    /// The load that hangs from the aircraft, if one does.
    #[must_use]
    pub const fn load(&self) -> Option<&Slung> {
        self.load.as_ref()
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
        if let Some(load) = &self.load {
            load.place(&mut self.world, dt_s);
        }
        self.report = self.world.solve(dt_s);
        if let Some(load) = &mut self.load {
            load.follow(&self.world, dt_s);
        }
        let end = self.world.state(self.aircraft);
        if let Some(moved) = end.filter(|end| *end != free) {
            *body = RigidBodyCoordinates::from(moved);
        }
    }

    /// How the last step's impulses were found.
    #[must_use]
    pub const fn report(&self) -> &SolveReport {
        &self.report
    }

    /// Where the ground pushed in the last step.
    pub fn touches(&self) -> impl Iterator<Item = Touch> {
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
        if self.report.points == 0 || self.report.asleep > 0 {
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
    }
}
