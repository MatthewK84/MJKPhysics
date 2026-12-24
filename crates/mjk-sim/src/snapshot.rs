//! The state of a flight as a fixed row of numbers
//! ([#32](https://github.com/MatthewK84/MJKPhysics/issues/32)).
//!
//! A front end that draws a flight reads it as one [`Snapshot`]: [`LEN`] numbers in the order
//! [`fields`] gives, starting with the state log's columns
//! ([`CHANNELS`]). The order is part of the interface
//! of the WebAssembly bindings: a reader finds a field by its name, never by a number of its own.

use mjk_aero::propulsion::Bus;

use crate::flight::plant::PlantState;
use crate::log::Channel;
use crate::scenario::ROTORS;
use crate::validation::determinism::{CHANNELS, state_row};

/// What a snapshot holds beyond the state log: the rotors, their ESCs' commands, the battery, and
/// how far each rotor has turned.
const VEHICLE_FIELDS: [Channel; 15] = [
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
];

/// The numbers in a snapshot.
pub const LEN: usize = CHANNELS.len() + VEHICLE_FIELDS.len();

/// One moment of a flight, in the order of [`fields`].
pub type Snapshot = [f64; LEN];

/// Each field's name and unit, in order.
pub fn fields() -> impl Iterator<Item = Channel> {
    CHANNELS.into_iter().chain(VEHICLE_FIELDS)
}

/// The snapshot at `time_s` of a vehicle in `state`, whose ESCs hold `commands` (0 to 1) on `bus`
/// and whose rotors have turned by `angles_rad`, each in its own direction.
#[must_use]
pub fn snapshot(
    time_s: f64,
    state: &PlantState<ROTORS>,
    commands: [f64; ROTORS],
    bus: Bus,
    angles_rad: [f64; ROTORS],
) -> Snapshot {
    let speeds = state.power.speeds.map(|speed| speed.speed_rad_s);
    let battery = [
        bus.voltage_v,
        bus.current_a,
        state.power.battery.charge_drawn_a_s,
    ];
    let values = state_row(time_s, &state.body)
        .into_iter()
        .chain(speeds)
        .chain(commands)
        .chain(battery)
        .chain(angles_rad);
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
