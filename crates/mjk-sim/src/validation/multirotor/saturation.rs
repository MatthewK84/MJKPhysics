//! Saturation: a roll asked for while every rotor is at full thrust. The allocator must give up
//! thrust for the roll, so the roll settles, and no rotor may give
//! more than its battery and its current limit allow.

use core::f64::consts::PI;

use mjk_aero::propulsion::BatteryState;
use mjk_control::multirotor::{Mode, Setpoint};
use mjk_env::G0_M_S2;

use super::vehicles::Vehicle;
use super::{MultirotorError, Row};
use crate::allocator::Allocator;
use crate::validation::flight_control::{
    FlightControlError, Flown, PHYSICS_HZ, ROTORS, Response, hovering,
};

/// The roll asked for, degrees.
pub const ROLL_DEG: f64 = 20.0;

/// The largest distance from the roll at the end, as a fraction of it.
pub const END_LIMIT: f64 = 0.10;

/// The largest rotor thrust over its limit, with room for rounding.
pub const THRUST_LIMIT: f64 = 1.0 + 1e-9;

/// How long the vehicle climbs at full thrust before the roll, s.
const CLIMB_S: u32 = 1;

/// How long the roll is watched, s.
const ROLL_S: u32 = 2;

/// The thrust asked for, over the weight: more than any of the vehicles has.
const DEMAND: f64 = 10.0;

/// A vehicle's roll at full thrust.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Saturation {
    /// The vehicle.
    pub vehicle: &'static str,
    /// True if every rotor was at the most thrust it can hold when the roll was asked for.
    pub full_thrust: bool,
    /// The roll at the end, over the roll asked for.
    pub roll_end: f64,
    /// The largest thrust of any rotor over the most it can hold from a full battery at rest, the
    /// highest bus voltage there is.
    pub thrust_peak: f64,
}

/// Full thrust at `roll_deg` of roll.
fn full_thrust(vehicle: &Vehicle, roll_deg: f64) -> Setpoint {
    Setpoint::Angle {
        roll_rad: roll_deg * PI / 180.0,
        pitch_rad: 0.0,
        yaw_rate_rad_s: 0.0,
        thrust_n: DEMAND * vehicle.airframe.mass.mass_kg() * G0_M_S2,
    }
}

/// Each rotor's speed now, rad/s.
fn speeds_rad_s(flown: &Flown) -> [f64; ROTORS] {
    flown.current().power.speeds.map(|speed| speed.speed_rad_s)
}

/// Each rotor's speed at the most thrust it can hold from a full battery at rest, rad/s, found
/// from its speed and thrust in hover.
fn top_speeds_rad_s(vehicle: &Vehicle, start: &Flown) -> Result<[f64; ROTORS], MultirotorError> {
    let allocator =
        Allocator::from_airframe(&vehicle.airframe).map_err(MultirotorError::Allocator)?;
    let pack = start.model().plant().power().pack();
    let ceilings = allocator.max_thrust_n(pack.source_v(&BatteryState::default()));
    let hover_n = vehicle.airframe.mass.mass_kg() * G0_M_S2 / 4.0;
    let mut top = speeds_rad_s(start);
    for (speed, ceiling) in top.iter_mut().zip(ceilings) {
        *speed *= libm::sqrt(ceiling / hover_n);
    }
    Ok(top)
}

/// The largest of `speeds_rad_s` over its rotor's top speed, squared: the thrust over its limit.
#[must_use]
pub fn thrust_ratio(speeds_rad_s: &[f64; ROTORS], top_rad_s: &[f64; ROTORS]) -> f64 {
    speeds_rad_s
        .iter()
        .zip(top_rad_s)
        .map(|(speed, top)| speed / top)
        .map(|ratio| ratio * ratio)
        .fold(0.0, f64::max)
}

/// Flies `duration_s`, and returns the largest [`thrust_ratio`] seen.
fn fly(flown: &mut Flown, duration_s: u32, top_rad_s: &[f64; ROTORS]) -> f64 {
    let mut peak: f64 = 0.0;
    for _ in 0..duration_s {
        for _ in 0..PHYSICS_HZ {
            flown.step();
            peak = peak.max(thrust_ratio(&speeds_rad_s(flown), top_rad_s));
        }
    }
    peak
}

/// The roll of `vehicle` at full thrust.
///
/// # Errors
///
/// A [`MultirotorError`] if the vehicle cannot be flown.
pub fn saturation(vehicle: &Vehicle) -> Result<Saturation, MultirotorError> {
    let mut flown =
        hovering(&vehicle.airframe, full_thrust(vehicle, 0.0)).map_err(MultirotorError::Flight)?;
    let top = top_speeds_rad_s(vehicle, &flown)?;
    let climbing = fly(&mut flown, CLIMB_S, &top);
    let at_full = flown.model().at_full_thrust();
    flown
        .model_mut()
        .set_mode(Mode::Hold(full_thrust(vehicle, ROLL_DEG)))
        .map_err(|error| MultirotorError::Flight(FlightControlError::Flight(error)))?;
    let rolling = fly(&mut flown, ROLL_S, &top);
    let roll_rad = flown
        .current()
        .body
        .to_state()
        .map_or(f64::NAN, |state| Response::Roll.of(&state));
    Ok(Saturation {
        vehicle: vehicle.name,
        full_thrust: at_full,
        roll_end: roll_rad * 180.0 / PI / ROLL_DEG,
        thrust_peak: climbing.max(rolling),
    })
}

impl Saturation {
    /// Its lines of the table.
    #[must_use]
    pub fn rows(&self) -> [Row; 2] {
        let error = (self.roll_end - 1.0).abs();
        let result = if self.full_thrust {
            format!("{:.1} %", 100.0 * error)
        } else {
            "not at full thrust".to_owned()
        };
        [
            Row {
                topic: "Saturation",
                vehicle: self.vehicle,
                check: "20° of roll at full thrust, from it after 2 s",
                result,
                limit: format!("≤ {:.0} %", 100.0 * END_LIMIT),
                passed: self.full_thrust && error <= END_LIMIT,
            },
            Row {
                topic: "Saturation",
                vehicle: self.vehicle,
                check: "Largest rotor thrust over its limit",
                result: format!("{:.3}", self.thrust_peak),
                limit: "≤ 1".to_owned(),
                passed: self.thrust_peak <= THRUST_LIMIT,
            },
        ]
    }
}
