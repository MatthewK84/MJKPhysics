//! Step responses of the vehicles flown on gains tuned by others: Bitcraze's for the Crazyflie and
//! PX4's for the X500. The example's, tuned here, have their own study (#26) and its tighter
//! targets, whose steps these are.
//!
//! The limits were set before the flights. Each step is watched longer than the example's, since
//! these gains are slower: PX4's yaw gain alone closes at about 4 rad/s.

use mjk_env::G0_M_S2;

use super::vehicles::Vehicle;
use super::{MultirotorError, Row};
use crate::validation::flight_control::{
    Loop, PHYSICS_HZ, STEPS, Step, hovering, overshoot, record, rise_time_s,
};

/// The largest overshoot, as a fraction of the step.
pub const OVERSHOOT_LIMIT: f64 = 0.25;

/// The largest distance from the step at the end, as a fraction of it.
pub const END_LIMIT: f64 = 0.10;

/// How long a step of `tested` is watched, ms.
#[must_use]
pub const fn watched_ms(tested: Loop) -> u32 {
    match tested {
        Loop::Rate => 1000,
        Loop::Attitude => 2000,
        Loop::Velocity => 5000,
        Loop::Position => 10_000,
    }
}

/// One step's response.
#[derive(Clone, Debug, PartialEq)]
pub struct Response {
    /// The step.
    pub step: Step,
    /// The 10 % to 90 % rise time, s, if it reached 90 %. No limit judges it.
    pub rise_s: Option<f64>,
    /// The overshoot, as a fraction of the step.
    pub overshoot: f64,
    /// The last value, as a fraction of the step.
    pub end: f64,
    /// The response after each millisecond, as a fraction of the step.
    pub samples: Vec<f64>,
}

impl Response {
    /// True if the overshoot and the end are within their limits.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.overshoot <= OVERSHOOT_LIMIT && (self.end - 1.0).abs() <= END_LIMIT
    }
}

/// A vehicle's step responses.
#[derive(Clone, Debug, PartialEq)]
pub struct Steps {
    /// The vehicle.
    pub vehicle: &'static str,
    /// One response per step of the flight-control study.
    pub responses: Vec<Response>,
}

/// `step` flown by `vehicle` from the hover.
fn fly(vehicle: &Vehicle, step: &Step) -> Result<Response, MultirotorError> {
    let weight_n = vehicle.airframe.mass.mass_kg() * G0_M_S2;
    let mut flown =
        hovering(&vehicle.airframe, step.setpoint(weight_n)).map_err(MultirotorError::Flight)?;
    let samples: Vec<f64> = record(&mut flown, watched_ms(step.tested()), step.response)
        .into_iter()
        .map(|value| value / step.size)
        .collect();
    Ok(Response {
        step: *step,
        rise_s: rise_time_s(&samples, 1.0 / f64::from(PHYSICS_HZ), 1.0),
        overshoot: overshoot(&samples, 1.0),
        end: samples.last().copied().unwrap_or(f64::NAN),
        samples,
    })
}

/// The step responses of `vehicle`.
///
/// # Errors
///
/// A [`MultirotorError::Flight`] if the vehicle cannot be flown.
pub fn steps(vehicle: &Vehicle) -> Result<Steps, MultirotorError> {
    let responses = STEPS
        .iter()
        .map(|step| fly(vehicle, step))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(Steps {
        vehicle: vehicle.name,
        responses,
    })
}

impl Steps {
    /// The largest overshoot of any step, as a fraction of it.
    #[must_use]
    pub fn worst_overshoot(&self) -> f64 {
        self.responses
            .iter()
            .map(|response| response.overshoot)
            .fold(0.0, f64::max)
    }

    /// The farthest any step ended from its size, as a fraction of it.
    #[must_use]
    pub fn worst_end(&self) -> f64 {
        self.responses
            .iter()
            .map(|response| (response.end - 1.0).abs())
            .fold(0.0, f64::max)
    }

    /// Its lines of the table.
    #[must_use]
    pub fn rows(&self) -> [Row; 2] {
        let (over, end) = (self.worst_overshoot(), self.worst_end());
        [
            Row {
                topic: "Step responses",
                vehicle: self.vehicle,
                check: "Largest overshoot of nine steps",
                result: format!("{:.1} %", 100.0 * over),
                limit: format!("≤ {:.0} %", 100.0 * OVERSHOOT_LIMIT),
                passed: over <= OVERSHOOT_LIMIT,
            },
            Row {
                topic: "Step responses",
                vehicle: self.vehicle,
                check: "Farthest from the step at the end",
                result: format!("{:.1} %", 100.0 * end),
                limit: format!("≤ {:.0} %", 100.0 * END_LIMIT),
                passed: end <= END_LIMIT,
            },
        ]
    }
}
