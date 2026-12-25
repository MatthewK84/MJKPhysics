//! The state of a flight as a fixed row of numbers
//! ([#32](https://github.com/MatthewK84/MJKPhysics/issues/32)).
//!
//! A front end that draws a flight reads it as one [`Snapshot`]: [`LEN`] numbers in the order
//! [`fields`] gives, starting with the state log's columns
//! ([`CHANNELS`]). The order is part of the interface
//! of the WebAssembly bindings: a reader finds a field by its name, never by a number of its own.

use mjk_aero::actuator::MAX_SURFACES;
use mjk_aero::propulsion::Bus;
use mjk_core::EngineError;
use mjk_dynamics::RigidBodyCoordinates;

use crate::log::Channel;
use crate::scenario::ROTORS;
use crate::validation::determinism::{CHANNELS, state_row};

/// What a snapshot holds beyond the state log: the rotors, their ESCs' commands, the battery, how
/// far each rotor has turned, and the control surfaces.
const VEHICLE_FIELDS: [Channel; 23] = [
    Channel {
        name: "rotor_speed_0",
        unit: "rad/s",
    },
    Channel {
        name: "rotor_speed_1",
        unit: "rad/s",
    },
    Channel {
        name: "rotor_speed_2",
        unit: "rad/s",
    },
    Channel {
        name: "rotor_speed_3",
        unit: "rad/s",
    },
    Channel {
        name: "command_0",
        unit: "1",
    },
    Channel {
        name: "command_1",
        unit: "1",
    },
    Channel {
        name: "command_2",
        unit: "1",
    },
    Channel {
        name: "command_3",
        unit: "1",
    },
    Channel {
        name: "bus_voltage",
        unit: "V",
    },
    Channel {
        name: "battery_current",
        unit: "A",
    },
    Channel {
        name: "charge_drawn",
        unit: "A·s",
    },
    Channel {
        name: "rotor_angle_0",
        unit: "rad",
    },
    Channel {
        name: "rotor_angle_1",
        unit: "rad",
    },
    Channel {
        name: "rotor_angle_2",
        unit: "rad",
    },
    Channel {
        name: "rotor_angle_3",
        unit: "rad",
    },
    Channel {
        name: "surface_angle_0",
        unit: "rad",
    },
    Channel {
        name: "surface_angle_1",
        unit: "rad",
    },
    Channel {
        name: "surface_angle_2",
        unit: "rad",
    },
    Channel {
        name: "surface_angle_3",
        unit: "rad",
    },
    Channel {
        name: "surface_angle_4",
        unit: "rad",
    },
    Channel {
        name: "surface_angle_5",
        unit: "rad",
    },
    Channel {
        name: "surface_angle_6",
        unit: "rad",
    },
    Channel {
        name: "surface_angle_7",
        unit: "rad",
    },
];

/// The numbers in a snapshot.
pub const LEN: usize = CHANNELS.len() + VEHICLE_FIELDS.len();

/// One moment of a flight, in the order of [`fields`].
pub type Snapshot = [f64; LEN];

/// Each field's name and unit, in order.
pub fn fields() -> impl Iterator<Item = Channel> {
    CHANNELS.into_iter().chain(VEHICLE_FIELDS)
}

/// What a snapshot shows of a vehicle. The numbers of a rotor or control surface it does not have
/// are 0.
#[derive(Clone, Copy, Debug)]
pub struct Moment<'a> {
    /// The time since the start, s.
    pub time_s: f64,
    /// Position, velocity, attitude and angular velocity.
    pub body: &'a RigidBodyCoordinates,
    /// Each rotor's speed, rad/s.
    pub rotor_speeds_rad_s: [f64; ROTORS],
    /// The ESCs' duty cycles, from 0 to 1.
    pub commands: [f64; ROTORS],
    /// The battery's voltage and current.
    pub bus: Bus,
    /// The charge drawn since full, A·s.
    pub charge_drawn_a_s: f64,
    /// How far each rotor has turned, in its own direction, rad.
    pub rotor_angles_rad: [f64; ROTORS],
    /// Each control surface's deflection, rad.
    pub surfaces_rad: [f64; MAX_SURFACES],
}

/// The snapshot of a vehicle at `now`.
#[must_use]
pub fn snapshot(now: &Moment<'_>) -> Snapshot {
    let battery = [now.bus.voltage_v, now.bus.current_a, now.charge_drawn_a_s];
    let values = state_row(now.time_s, now.body)
        .into_iter()
        .chain(now.rotor_speeds_rad_s)
        .chain(now.commands)
        .chain(battery)
        .chain(now.rotor_angles_rad)
        .chain(now.surfaces_rad);
    let mut row = [0.0; LEN];
    for (slot, value) in row.iter_mut().zip(values) {
        *slot = value;
    }
    row
}

/// The first field of `row` that is not finite, with its value.
#[must_use]
pub fn first_not_finite(row: &Snapshot) -> Option<(Channel, f64)> {
    fields()
        .zip(row.iter().copied())
        .find(|(_, value)| !value.is_finite())
}

/// An error naming the first field of `row` that is not finite.
///
/// # Errors
///
/// An [`EngineError::Numerical`] at the row's time.
pub fn check_finite(row: &Snapshot) -> Result<(), EngineError> {
    match first_not_finite(row) {
        None => Ok(()),
        Some((field, value)) => Err(EngineError::Numerical {
            sim_time_s: row.first().copied(),
            quantity: field.name,
            value,
        }),
    }
}

/// `angles_rad` after a tick of `tick_s`, over which the speeds changed from `before` to `after`
/// (the trapezoidal rule).
pub fn turn(
    angles_rad: &mut [f64; ROTORS],
    before: [f64; ROTORS],
    after: [f64; ROTORS],
    tick_s: f64,
) {
    for (angle, (first, last)) in angles_rad.iter_mut().zip(before.into_iter().zip(after)) {
        *angle += (first + last) * (0.5 * tick_s);
    }
}
