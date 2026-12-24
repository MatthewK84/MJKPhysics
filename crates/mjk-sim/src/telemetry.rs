//! What a flight's instruments show, as a fixed row of numbers
//! ([#40](https://github.com/MatthewK84/MJKPhysics/issues/40)).
//!
//! A [`Snapshot`](crate::snapshot::Snapshot) is the state itself, checked on every tick. This is what
//! follows from it: the attitude as angles, what the controller asks for, and what each rotor gives
//! and draws. It takes the rotor models once more, so it is computed only when it is asked for.
//!
//! Some flights lack some of these: a rate-controlled vehicle has no attitude asked for, a motor of
//! the lag tier no current. Such a number is NaN, never 0.

use mjk_math::{Body, EulerAngles, Rotation, Vec3, World};

use crate::flight::plant::PlantState;
use crate::flight::vehicle::Flight;
use crate::log::Channel;
use crate::scenario::ROTORS;

/// A channel called `name` in `unit`.
const fn channel(name: &'static str, unit: &'static str) -> Channel {
    Channel { name, unit }
}

/// The numbers in a row of telemetry.
pub const TELEMETRY_LEN: usize = 19;

/// Each number's name and unit, in order.
pub const TELEMETRY_FIELDS: [Channel; TELEMETRY_LEN] = [
    channel("roll", "rad"),
    channel("pitch", "rad"),
    channel("yaw", "rad"),
    channel("roll_setpoint", "rad"),
    channel("pitch_setpoint", "rad"),
    channel("yaw_setpoint", "rad"),
    channel("roll_rate_setpoint", "rad/s"),
    channel("pitch_rate_setpoint", "rad/s"),
    channel("yaw_rate_setpoint", "rad/s"),
    channel("rotor_thrust_0", "N"),
    channel("rotor_thrust_1", "N"),
    channel("rotor_thrust_2", "N"),
    channel("rotor_thrust_3", "N"),
    channel("rotor_current_0", "A"),
    channel("rotor_current_1", "A"),
    channel("rotor_current_2", "A"),
    channel("rotor_current_3", "A"),
    channel("airspeed", "m/s"),
    channel("ground_speed", "m/s"),
];

/// One moment of a flight's telemetry, in the order of [`TELEMETRY_FIELDS`]. NaN where the flight has
/// no such quantity.
pub type Telemetry = [f64; TELEMETRY_LEN];

/// `attitude` as roll, pitch and yaw, rad; NaN without one.
fn angles(attitude: Option<Rotation<World, Body>>) -> [f64; 3] {
    let Some(rotation) = attitude else {
        return [f64::NAN; 3];
    };
    let EulerAngles {
        roll_rad,
        pitch_rad,
        yaw_rad,
    } = rotation.to_euler();
    [roll_rad, pitch_rad, yaw_rad]
}

/// The telemetry of `flight` in state `y`.
#[must_use]
pub fn telemetry(flight: &Flight<ROTORS>, y: &PlantState<ROTORS>) -> Telemetry {
    let controller = flight.controller();
    let plant = flight.plant();
    let velocity: Vec3<World> = y.body.velocity;
    let rates = controller.rate_setpoint();
    let speeds = [
        // The air does not move yet, so the vehicle's speed through it is its speed.
        velocity.norm(),
        Vec3::<World>::new(velocity.x, velocity.y, 0.0).norm(),
    ];
    let values = angles(y.body.to_state().map(|state| state.q_wb))
        .into_iter()
        .chain(angles(controller.attitude_setpoint()))
        .chain(rates.map_or([f64::NAN; 3], |wanted| [wanted.x, wanted.y, wanted.z]))
        .chain(plant.rotor_thrusts_n(y))
        .chain(
            plant
                .rotor_currents_a(y)
                .map(|current| current.unwrap_or(f64::NAN)),
        )
        .chain(speeds);
    let mut row = [f64::NAN; TELEMETRY_LEN];
    for (slot, value) in row.iter_mut().zip(values) {
        *slot = value;
    }
    row
}
