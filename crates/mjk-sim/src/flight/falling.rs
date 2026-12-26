//! A body with its weight and no air around it: a slung load, or a part that came off.

use mjk_contact::{BodyId, ContactWorld};
use mjk_dynamics::mass::MassProperties;
use mjk_dynamics::{
    Integrator, LoadModel, Loads, RigidBodyCoordinates, RigidBodyState, RigidBodySystem, Rkmk4,
};
use mjk_env::Gravity;
use mjk_math::Vec3;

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

/// Hands `world` the step of `dt_s` that its body `name`, with the mass properties and the state given,
/// would take if it touched nothing.
pub fn place_falling(
    world: &mut ContactWorld,
    name: BodyId,
    (props, state): (&MassProperties, &RigidBodyState),
    dt_s: f64,
) {
    let falling = RigidBodySystem {
        props: *props,
        loads: Weight,
    };
    let start = RigidBodyCoordinates::from(*state);
    if let Some(free) = Rkmk4.step(&falling, 0.0, &start, dt_s).to_state() {
        world.place(name, state, &free);
    }
}
