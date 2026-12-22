//! Endurance: how long the X500's battery carries the power of its hover, against Holybro's
//! figure. The battery model is stepped alone, at constant power, Eq. (MR-4): flying the hover to
//! the end would take a million steps.

use mjk_aero::propulsion::BatteryState;
use mjk_control::multirotor::Setpoint;
use mjk_math::Vec3;

use super::vehicles::Vehicle;
use super::{MultirotorError, Row};
use crate::config::battery_model;
use crate::validation::flight_control::hovering;

/// Holybro's hover time with a 5000 mAh battery and no payload, min, "~18 minutes".
pub const PUBLISHED_MIN: f64 = 18.0;

/// The largest difference from it, as a fraction.
pub const LIMIT: f64 = 0.10;

/// The step, s: a twentieth of the shortest RC time constant expected, or less.
const STEP_S: f64 = 0.5;

/// The most steps taken, two hours: no quadrotor here hovers as long.
const MAX_STEPS: u32 = 14_400;

/// A vehicle's endurance in hover.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Endurance {
    /// The vehicle.
    pub vehicle: &'static str,
    /// The power the rotors draw in hover, W.
    pub power_w: f64,
    /// The time to the battery's cutoff voltage, min.
    pub minutes: f64,
}

/// The electrical power of `vehicle`'s hover, W.
fn hover_power_w(vehicle: &Vehicle) -> Result<f64, MultirotorError> {
    let hold = Setpoint::Position {
        position_m: Vec3::zero(),
        yaw_rad: 0.0,
    };
    let start = hovering(&vehicle.airframe, hold).map_err(MultirotorError::Flight)?;
    let bus = start.model().plant().bus(start.current());
    Ok(bus.voltage_v * bus.current_a)
}

/// The hover endurance of `vehicle`.
///
/// # Errors
///
/// A [`MultirotorError`] if the vehicle cannot hover, or has no battery or cutoff voltage.
pub fn endurance(vehicle: &Vehicle) -> Result<Endurance, MultirotorError> {
    let power_w = hover_power_w(vehicle)?;
    let battery = vehicle
        .airframe
        .battery
        .as_ref()
        .ok_or(MultirotorError::Missing("battery"))?;
    let pack = battery_model(battery).map_err(MultirotorError::Battery)?;
    let cell_cutoff_v = pack
        .cell()
        .cutoff_v()
        .ok_or(MultirotorError::Missing("cutoff voltage"))?;
    let cutoff_v = f64::from(pack.cells()) * cell_cutoff_v;
    let resistance = pack.resistance_ohm();
    let mut state = BatteryState::default();
    let mut steps = 0;
    for _ in 0..MAX_STEPS {
        let source = pack.source_v(&state);
        let root = libm::sqrt(source * source - 4.0 * resistance * power_w);
        let bus_v = 0.5 * (source + root);
        if bus_v.is_nan() || bus_v <= cutoff_v {
            break;
        }
        state = state + pack.rate(&state, power_w / bus_v) * STEP_S;
        steps += 1;
    }
    Ok(Endurance {
        vehicle: vehicle.name,
        power_w,
        minutes: f64::from(steps) * STEP_S / 60.0,
    })
}

impl Endurance {
    /// Its line of the table.
    #[must_use]
    pub fn row(&self) -> Row {
        let error = self.minutes / PUBLISHED_MIN - 1.0;
        Row {
            topic: "Endurance",
            vehicle: self.vehicle,
            check: "Hover time, from Holybro's ~18 min",
            result: format!("{:+.1} %", 100.0 * error),
            limit: format!("± {:.0} %", 100.0 * LIMIT),
            passed: error.abs() <= LIMIT,
        }
    }
}
