//! What a flight's instruments show, as a fixed row of numbers
//! ([#40](https://github.com/MatthewK84/MJKPhysics/issues/40)), and its overlays
//! ([#41](https://github.com/MatthewK84/MJKPhysics/issues/41)), and what flies or lies around it
//! ([#83](https://github.com/MatthewK84/MJKPhysics/issues/83)): a load on its rope, and lost parts.
//!
//! A [`Snapshot`](crate::snapshot::Snapshot) is the state itself, checked on every tick. This is what
//! follows from it: the attitude as angles, what the controller asks for, what each rotor gives and
//! draws, and the forces of the air. It takes the rotor models once more, so it is computed only when
//! it is asked for.
//!
//! Some flights lack some of these: a rate-controlled vehicle has no attitude asked for, a motor of
//! the lag tier no current, an airframe without drag data no drag. Such a number is NaN, never 0.

mod air;
mod around;

use mjk_env::wind::{WindField, WindSample};
use mjk_math::{Body, EulerAngles, Frame, Rotation, Vec3, World};

use self::air::{AIR_LEN, Air, air};
use self::around::{AROUND_LEN, Around, around};
use crate::flight::fixed_wing::{FixedWingState, WingFlight};
use crate::flight::plant::{PlantState, VehiclePlant};
use crate::flight::vehicle::{Flight, FlightController};
use crate::log::Channel;
use crate::scenario::ROTORS;
use crate::vehicle::VehicleLoads;

/// A channel called `name` in `unit`.
const fn channel(name: &'static str, unit: &'static str) -> Channel {
    Channel { name, unit }
}

/// The numbers in a row of telemetry.
pub const TELEMETRY_LEN: usize = 43 + AROUND_LEN + AIR_LEN;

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
    channel("rotor_force_x_0", "N"),
    channel("rotor_force_y_0", "N"),
    channel("rotor_force_z_0", "N"),
    channel("rotor_force_x_1", "N"),
    channel("rotor_force_y_1", "N"),
    channel("rotor_force_z_1", "N"),
    channel("rotor_force_x_2", "N"),
    channel("rotor_force_y_2", "N"),
    channel("rotor_force_z_2", "N"),
    channel("rotor_force_x_3", "N"),
    channel("rotor_force_y_3", "N"),
    channel("rotor_force_z_3", "N"),
    channel("drag_x", "N"),
    channel("drag_y", "N"),
    channel("drag_z", "N"),
    channel("aero_force_north", "N"),
    channel("aero_force_east", "N"),
    channel("aero_force_down", "N"),
    channel("aero_moment_x", "N·m"),
    channel("aero_moment_y", "N·m"),
    channel("aero_moment_z", "N·m"),
    channel("position_setpoint_north", "m"),
    channel("position_setpoint_east", "m"),
    channel("position_setpoint_down", "m"),
    channel("mass_center_x", "m"),
    channel("mass_center_y", "m"),
    channel("mass_center_z", "m"),
    channel("rope_top_north", "m"),
    channel("rope_top_east", "m"),
    channel("rope_top_down", "m"),
    channel("rope_end_north", "m"),
    channel("rope_end_east", "m"),
    channel("rope_end_down", "m"),
    channel("load_north", "m"),
    channel("load_east", "m"),
    channel("load_down", "m"),
    channel("load_attitude_w", "1"),
    channel("load_attitude_x", "1"),
    channel("load_attitude_y", "1"),
    channel("load_attitude_z", "1"),
    channel("part_north_0", "m"),
    channel("part_east_0", "m"),
    channel("part_down_0", "m"),
    channel("part_attitude_w_0", "1"),
    channel("part_attitude_x_0", "1"),
    channel("part_attitude_y_0", "1"),
    channel("part_attitude_z_0", "1"),
    channel("part_north_1", "m"),
    channel("part_east_1", "m"),
    channel("part_down_1", "m"),
    channel("part_attitude_w_1", "1"),
    channel("part_attitude_x_1", "1"),
    channel("part_attitude_y_1", "1"),
    channel("part_attitude_z_1", "1"),
    channel("part_north_2", "m"),
    channel("part_east_2", "m"),
    channel("part_down_2", "m"),
    channel("part_attitude_w_2", "1"),
    channel("part_attitude_x_2", "1"),
    channel("part_attitude_y_2", "1"),
    channel("part_attitude_z_2", "1"),
    channel("part_north_3", "m"),
    channel("part_east_3", "m"),
    channel("part_down_3", "m"),
    channel("part_attitude_w_3", "1"),
    channel("part_attitude_x_3", "1"),
    channel("part_attitude_y_3", "1"),
    channel("part_attitude_z_3", "1"),
    channel("part_north_4", "m"),
    channel("part_east_4", "m"),
    channel("part_down_4", "m"),
    channel("part_attitude_w_4", "1"),
    channel("part_attitude_x_4", "1"),
    channel("part_attitude_y_4", "1"),
    channel("part_attitude_z_4", "1"),
    channel("wind_north", "m/s"),
    channel("wind_east", "m/s"),
    channel("wind_down", "m/s"),
    channel("gust_crossed_0", "m"),
    channel("gust_crossed_1", "m"),
    channel("gust_crossed_2", "m"),
    channel("gust_crossed_3", "m"),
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

/// The coordinates of `vector`; NaN without one.
fn coordinates<F: Frame>(vector: Option<Vec3<F>>) -> [f64; 3] {
    vector.map_or([f64::NAN; 3], Vec3::to_array)
}

/// The force of each rotor along its axis, N; NaN without `loads`.
fn thrusts_n(plant: &VehiclePlant<ROTORS>, loads: Option<&VehicleLoads>) -> [f64; ROTORS] {
    let mut thrusts = [f64::NAN; ROTORS];
    let shares = loads.into_iter().flat_map(|loads| &loads.rotors);
    let rotors = plant.vehicle().rotors().iter().zip(shares);
    for (thrust, (rotor, share)) in thrusts.iter_mut().zip(rotors) {
        *thrust = share.force_b.dot(rotor.axis_b);
    }
    thrusts
}

/// Each rotor's force on the body, body axes, N, Eq. (BODY-7); NaN without `loads`.
fn rotor_forces_n(loads: Option<&VehicleLoads>) -> [[f64; 3]; ROTORS] {
    let mut forces = [[f64::NAN; 3]; ROTORS];
    let shares = loads.into_iter().flat_map(|loads| &loads.rotors);
    for (force, share) in forces.iter_mut().zip(shares) {
        *force = share.force_b.to_array();
    }
    forces
}

/// The airframe's drag, body axes, the force of the air in all, world axes, and its moment about the
/// center of mass, body axes, Eq. (BODY-8). The moment has the air's torque on the turning rotors, but
/// not the reaction to speeding them up nor their gyroscopic moment, Eq. (VEH-3), which are not the
/// air's. NaN without `loads`, and for the drag of a `plant` without any.
fn sums(plant: &VehiclePlant<ROTORS>, loads: Option<&VehicleLoads>) -> [[f64; 3]; 3] {
    let drag = plant.vehicle().drag().and(loads);
    [
        coordinates(drag.map(|air| air.drag_b)),
        coordinates(loads.map(|air| air.loads.force_w)),
        coordinates(loads.map(|air| air.loads.moment_b)),
    ]
}

/// The numbers of a row that a flight has; NaN for the rest.
struct Readings {
    attitude: [f64; 3],
    attitude_setpoint: [f64; 3],
    rate_setpoint: [f64; 3],
    thrusts_n: [f64; ROTORS],
    currents_a: [f64; ROTORS],
    /// Through the air and over the ground.
    speeds: [f64; 2],
    rotor_forces_n: [[f64; 3]; ROTORS],
    /// The drag, and the air's force and moment in all.
    sums: [[f64; 3]; 3],
    position_setpoint: [f64; 3],
    around: Around,
    air: Air,
}

impl Readings {
    fn row(self) -> Telemetry {
        let values = self
            .attitude
            .into_iter()
            .chain(self.attitude_setpoint)
            .chain(self.rate_setpoint)
            .chain(self.thrusts_n)
            .chain(self.currents_a)
            .chain(self.speeds)
            .chain(self.rotor_forces_n.into_iter().flatten())
            .chain(self.sums.into_iter().flatten())
            .chain(self.position_setpoint)
            .chain(self.around)
            .chain(self.air);
        let mut row = [f64::NAN; TELEMETRY_LEN];
        for (slot, value) in row.iter_mut().zip(values) {
            *slot = value;
        }
        row
    }
}

/// The speed through the air and over the ground of a vehicle at `velocity` in `wind`, still air if
/// none.
fn speeds(velocity: Vec3<World>, wind: Option<&WindSample>) -> [f64; 2] {
    let level = Vec3::<World>::new(velocity.x, velocity.y, 0.0);
    let through = wind.map_or(velocity, |wind| velocity - wind.at(Vec3::zero()));
    [through.norm(), level.norm()]
}

/// The telemetry of `flight` in state `y`.
#[must_use]
pub fn telemetry(flight: &Flight<ROTORS>, y: &PlantState<ROTORS>) -> Telemetry {
    // Of an autopilot outside the engine, nobody knows what it asks for.
    let controller = (!flight.is_driven()).then(|| flight.controller());
    let plant = flight.plant();
    let loads = plant.loads(y);
    let currents = plant.rotor_currents_a(y);
    Readings {
        attitude: angles(y.body.to_state().map(|state| state.q_wb)),
        attitude_setpoint: angles(controller.and_then(FlightController::attitude_setpoint)),
        rate_setpoint: coordinates(controller.and_then(FlightController::rate_setpoint)),
        thrusts_n: thrusts_n(plant, loads.as_ref()),
        currents_a: currents.map(|current| current.unwrap_or(f64::NAN)),
        speeds: speeds(y.body.velocity, plant.wind()),
        rotor_forces_n: rotor_forces_n(loads.as_ref()),
        sums: sums(plant, loads.as_ref()),
        position_setpoint: coordinates(flight.position_setpoint()),
        around: around(flight.contacts(), y.body.to_state().as_ref()),
        air: air(plant.wind(), flight.wind().map_or(&[], WindField::gusts)),
    }
    .row()
}

/// `value` for the first rotor, NaN for those an aircraft with one propeller does not have.
const fn first(value: f64) -> [f64; ROTORS] {
    [value, f64::NAN, f64::NAN, f64::NAN]
}

/// The nearest point of the route's leg to the aircraft, where it is told to be.
fn beside_route(flight: &WingFlight, position: Vec3<World>) -> Option<Vec3<World>> {
    let follower = flight.autopilot()?.follower();
    let [north, east] = follower.leg()?.aim(position, 0.0);
    let above_m = follower.errors(position).above_m;
    Some(Vec3::new(north, east, position.z + above_m))
}

/// The telemetry of the aircraft `flight` in state `y`, whose controller has run if it has
/// `started`. It has no drag apart from the rest of the air's force, and holds no yaw angle.
#[must_use]
pub fn wing_telemetry(flight: &WingFlight, y: &FixedWingState, started: bool) -> Telemetry {
    let plant = flight.plant();
    let loads = plant.loads(y);
    let push = loads.map(|loads| loads.push);
    let thrust = push.map_or(f64::NAN, |push| push.propeller.thrust_n);
    let current = plant.bus(y).map_or(f64::NAN, |bus| bus.current_a);
    let asked = flight.asked();
    let mut rotor_forces_n = [[f64::NAN; 3]; ROTORS];
    if let Some(slot) = rotor_forces_n.first_mut() {
        *slot = coordinates(push.map(|push| push.force_b));
    }
    let setpoints = [
        [asked.roll_rad, asked.pitch_rad, f64::NAN],
        flight.loops().rate_setpoint().to_array(),
    ];
    // As for a multirotor: of an autopilot outside the engine, nobody knows.
    let [attitude_setpoint, rate_setpoint] = if started && !flight.is_driven() {
        setpoints
    } else {
        [[f64::NAN; 3]; 2]
    };
    Readings {
        attitude: angles(y.body.to_state().map(|state| state.q_wb)),
        attitude_setpoint,
        rate_setpoint,
        thrusts_n: first(thrust),
        currents_a: first(current),
        speeds: speeds(y.body.velocity, plant.wind()),
        rotor_forces_n,
        sums: [
            [f64::NAN; 3],
            coordinates(loads.map(|loads| loads.total.force_w)),
            coordinates(loads.map(|loads| loads.total.moment_b)),
        ],
        position_setpoint: coordinates(beside_route(flight, y.body.position)),
        around: around(flight.contacts(), y.body.to_state().as_ref()),
        air: air(plant.wind(), flight.wind().map_or(&[], WindField::gusts)),
    }
    .row()
}
