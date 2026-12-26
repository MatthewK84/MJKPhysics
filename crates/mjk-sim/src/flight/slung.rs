//! A load slung under a multirotor ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)): a body
//! of its own, with its weight, on the rope of a [`ContactWorld`].

use mjk_contact::{BodyId, ContactWorld, Fixture, Joint, JointEnd, JointId, Material, SceneError};
use mjk_control::multirotor::SlungLoad;
use mjk_dynamics::mass::MassProperties;
use mjk_dynamics::{
    Integrator, LoadModel, Loads, RigidBodyCoordinates, RigidBodyState, RigidBodySystem, Rkmk4,
};
use mjk_env::Gravity;
use mjk_math::{Body, Rotation, StateHash, StateHasher, Vec3, World};

use crate::config::Payload;
use crate::log::Channel;

/// What is logged of a slung load.
pub const LOAD_CHANNELS: [Channel; 10] = [
    channel("time", "s"),
    channel("north", "m"),
    channel("east", "m"),
    channel("down", "m"),
    channel("attitude_w", "1"),
    channel("attitude_x", "1"),
    channel("attitude_y", "1"),
    channel("attitude_z", "1"),
    channel("swing", "deg"),
    channel("tension", "N"),
];

const fn channel(name: &'static str, unit: &'static str) -> Channel {
    Channel { name, unit }
}

/// The weight of a body, and no air.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Weight;

impl LoadModel for Weight {
    fn loads(&self, _: f64, _: &RigidBodyState, props: &MassProperties) -> Loads {
        Loads {
            force_w: Gravity::Standard.acceleration_w(0.0) * props.mass_kg(),
            moment_b: Vec3::zero(),
        }
    }
}

/// A load on its rope.
#[derive(Clone, Debug, PartialEq)]
pub struct Slung {
    payload: Payload,
    /// The vehicle's end of the rope, from its center of mass, body axes, m.
    hook_m: Vec3<Body>,
    body: BodyId,
    rope: JointId,
    state: RigidBodyState,
    /// How hard the rope pulled in the last step, N; none if it was slack.
    tension_n: Option<f64>,
}

impl Slung {
    /// `payload` hanging still in `world` under the body `vehicle`, which hovers at `at`, with its center
    /// of mass at `cg_m` in airframe axes. It is made of what `material` says.
    ///
    /// # Errors
    ///
    /// [`SceneError`] if the world has no room for it.
    pub fn new(
        world: &mut ContactWorld,
        (vehicle, at, cg_m): (BodyId, &RigidBodyState, Vec3<Body>),
        payload: &Payload,
        material: Material,
    ) -> Result<Self, SceneError> {
        let shapes: Vec<(Fixture, Material)> = payload
            .shape
            .iter()
            .map(|shape| {
                let fixture = Fixture {
                    shape: shape.clone(),
                    position_m: Vec3::zero(),
                    q_bp: Rotation::identity(),
                };
                (fixture, material)
            })
            .collect();
        let body = world.add_body(&payload.props, &shapes)?;
        let hook_m = payload.hook_m.map_or_else(Vec3::zero, |hook| hook - cg_m);
        let ends = [
            JointEnd {
                body: Some(vehicle),
                at_m: hook_m,
            },
            JointEnd {
                body: Some(body),
                at_m: payload.eye_m,
            },
        ];
        let rope = Joint::Rope {
            length_m: payload.rope_m,
        };
        let below = Vec3::new(0.0, 0.0, payload.length_m());
        let place_m = at.position_m + at.q_wb.rotate(hook_m) + below;
        Ok(Self {
            payload: payload.clone(),
            hook_m,
            body,
            rope: world.add_joint(ends, rope)?,
            state: RigidBodyState::at_rest(place_m, Rotation::identity()),
            tension_n: Some(payload.props.mass_kg() * Gravity::Standard.acceleration_w(0.0).z),
        })
    }

    /// Where it is, and how it moves.
    #[must_use]
    pub const fn state(&self) -> &RigidBodyState {
        &self.state
    }

    /// How hard the rope pulled in the last step, N; 0 if it was slack.
    #[must_use]
    pub fn tension_n(&self) -> f64 {
        self.tension_n.unwrap_or(0.0)
    }

    /// The mass the vehicle carries: none while the rope is slack, kg.
    #[must_use]
    pub fn carried_kg(&self) -> f64 {
        self.tension_n.map_or(0.0, |_| self.payload.props.mass_kg())
    }

    /// The damping ratio asked for, and what the controller needs to know of the load under `vehicle`;
    /// none while the rope is slack.
    #[must_use]
    pub fn swinging(&self, vehicle: &RigidBodyState) -> Option<(f64, SlungLoad)> {
        self.tension_n?;
        let load = SlungLoad {
            offset_w: self.state.position_m - self.hook_w(vehicle),
            velocity_w: self.state.velocity_m_s,
            swinging_w: self.state.velocity_m_s - vehicle.velocity_m_s,
            length_m: self.payload.length_m(),
        };
        Some((self.payload.swing_damping, load))
    }

    /// The vehicle's end of the rope, world axes, m.
    fn hook_w(&self, vehicle: &RigidBodyState) -> Vec3<World> {
        vehicle.position_m + vehicle.q_wb.rotate(self.hook_m)
    }

    /// The rope from the vehicle's end to the load's, world axes, m.
    fn rope_w(&self, vehicle: &RigidBodyState) -> Vec3<World> {
        self.state.position_m + self.state.q_wb.rotate(self.payload.eye_m) - self.hook_w(vehicle)
    }

    /// The angle of the rope under `vehicle` from the vertical, degrees.
    #[must_use]
    pub fn swing_deg(&self, vehicle: &RigidBodyState) -> f64 {
        let rope = self.rope_w(vehicle);
        libm::atan2(libm::hypot(rope.x, rope.y), rope.z).to_degrees()
    }

    /// The load at `time_s` under `vehicle`, in the order of [`LOAD_CHANNELS`].
    #[must_use]
    pub fn row(&self, time_s: f64, vehicle: &RigidBodyState) -> [f64; LOAD_CHANNELS.len()] {
        let at = self.state.position_m;
        let q = self.state.q_wb.unit_quat().quat();
        let (swing, tension) = (self.swing_deg(vehicle), self.tension_n());
        [time_s, at.x, at.y, at.z, q.w, q.x, q.y, q.z, swing, tension]
    }

    /// Hands `world` the step of `dt_s` that it would take without its rope.
    pub fn place(&self, world: &mut ContactWorld, dt_s: f64) {
        let falling = RigidBodySystem {
            props: self.payload.props,
            loads: Weight,
        };
        let start = RigidBodyCoordinates::from(self.state);
        if let Some(free) = Rkmk4.step(&falling, 0.0, &start, dt_s).to_state() {
            world.place(self.body, &self.state, &free);
        }
    }

    /// Takes the end of the step of `dt_s` that `world` found.
    pub fn follow(&mut self, world: &ContactWorld, dt_s: f64) {
        if let Some(state) = world.state(self.body) {
            self.state = state;
        }
        let impulses = world.joint_impulses(self.rope);
        self.tension_n = impulses
            .map(|[reach, _]| reach.norm() / dt_s)
            .filter(|tension| *tension > 0.0);
    }
}

impl StateHash for Slung {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.state.hash_state(hasher);
        self.tension_n().hash_state(hasher);
    }
}
