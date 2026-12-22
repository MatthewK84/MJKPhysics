//! Step responses of the vehicles flown on gains tuned by others: Bitcraze's for the Crazyflie and
//! PX4's for the X500. The example's, tuned here, have their own study (#26) and its tighter
//! targets, whose steps these are.
//!
//! A rate step is judged against the same loop on paper, [`RateLoop`]: how far it overshoots is
//! the gains' doing and the motors', and the simulator's part is to show it. The other steps have
//! a limit on the overshoot itself. Each step is watched longer than the example's, since these
//! gains are slower: PX4's yaw gain alone closes at about 4 rad/s.

use mjk_env::G0_M_S2;

use super::linear::RateLoop;
use super::vehicles::{Vehicle, motor_response};
use super::{MultirotorError, Row};
use crate::flight::vehicle::gains_for;
use crate::validation::flight_control::{
    self, FlightControlError, Loop, PHYSICS_HZ, STEPS, Step, hovering, overshoot, record,
    rise_time_s,
};

/// The largest overshoot of a step of the attitude, velocity or position, as a fraction of it.
pub const OVERSHOOT_LIMIT: f64 = 0.25;

/// The largest difference of a rate step's overshoot from the paper loop's, as a fraction of the
/// step.
pub const RATE_LIMIT: f64 = 0.05;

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
    /// The same for the loop on paper, if this is a rate step.
    pub paper: Option<Vec<f64>>,
}

impl Response {
    /// The paper loop's overshoot, as a fraction of the step, if this is a rate step.
    #[must_use]
    pub fn paper_overshoot(&self) -> Option<f64> {
        self.paper.as_ref().map(|samples| overshoot(samples, 1.0))
    }

    /// True if the overshoot is within its limit: from the paper loop's for a rate step, from
    /// none for the others.
    #[must_use]
    pub fn overshoot_passed(&self) -> bool {
        self.paper_overshoot().map_or_else(
            || self.overshoot <= OVERSHOOT_LIMIT,
            |paper| (self.overshoot - paper).abs() <= RATE_LIMIT,
        )
    }

    /// True if the overshoot and the end are within their limits.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.overshoot_passed() && (self.end - 1.0).abs() <= END_LIMIT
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

/// The rate loop that `step` tests on paper, if it is a rate step.
fn paper_loop(vehicle: &Vehicle, step: &Step) -> Result<Option<RateLoop>, MultirotorError> {
    let axis = match step.response {
        flight_control::Response::RollRate => 0,
        flight_control::Response::PitchRate => 1,
        flight_control::Response::YawRate => 2,
        _ => return Ok(None),
    };
    let gains = gains_for(&vehicle.airframe)
        .map_err(|error| MultirotorError::Flight(FlightControlError::Flight(error)))?;
    let motors = motor_response(vehicle)?;
    // The rotors' axes are vertical, so their reaction turns the vehicle in yaw alone.
    let lead_s = if axis == 2 { motors.lead_s } else { 0.0 };
    Ok(gains
        .rate
        .get(axis)
        .map(|axis_gains| RateLoop::new(axis_gains, motors.lag_s, lead_s)))
}

/// `step` flown by `vehicle` from the hover.
fn fly(vehicle: &Vehicle, step: &Step) -> Result<Response, MultirotorError> {
    let weight_n = vehicle.airframe.mass.mass_kg() * G0_M_S2;
    let watched = watched_ms(step.tested());
    let mut flown =
        hovering(&vehicle.airframe, step.setpoint(weight_n)).map_err(MultirotorError::Flight)?;
    let samples: Vec<f64> = record(&mut flown, watched, step.response)
        .into_iter()
        .map(|value| value / step.size)
        .collect();
    Ok(Response {
        step: *step,
        rise_s: rise_time_s(&samples, 1.0 / f64::from(PHYSICS_HZ), 1.0),
        overshoot: overshoot(&samples, 1.0),
        end: samples.last().copied().unwrap_or(f64::NAN),
        samples,
        paper: paper_loop(vehicle, step)?.map(|paper| paper.unit_step(watched)),
    })
}

/// The step responses of `vehicle`.
///
/// # Errors
///
/// A [`MultirotorError`] if the vehicle cannot be flown.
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
    /// The largest difference of a rate step's overshoot from the paper loop's, as a fraction of
    /// the step.
    #[must_use]
    pub fn worst_from_paper(&self) -> f64 {
        self.responses
            .iter()
            .filter_map(|response| {
                let paper = response.paper_overshoot()?;
                Some((response.overshoot - paper).abs())
            })
            .fold(0.0, f64::max)
    }

    /// The largest overshoot of the other steps, as a fraction of the step.
    #[must_use]
    pub fn worst_overshoot(&self) -> f64 {
        self.responses
            .iter()
            .filter(|response| response.paper.is_none())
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

    /// One line of the table: `worst`, at most `limit`, both fractions of the step.
    fn row(&self, check: &'static str, worst: f64, limit: f64, unit: &str) -> Row {
        Row {
            topic: "Step responses",
            vehicle: self.vehicle,
            check,
            result: format!("{:.1} {unit}", 100.0 * worst),
            limit: format!("≤ {:.0} {unit}", 100.0 * limit),
            passed: worst <= limit,
        }
    }

    /// Its lines of the table.
    #[must_use]
    pub fn rows(&self) -> [Row; 3] {
        [
            self.row(
                "Rate steps' overshoot, farthest from the paper loop's",
                self.worst_from_paper(),
                RATE_LIMIT,
                "points",
            ),
            self.row(
                "Largest overshoot of the six other steps",
                self.worst_overshoot(),
                OVERSHOOT_LIMIT,
                "%",
            ),
            self.row(
                "Farthest from the step at the end, nine steps",
                self.worst_end(),
                END_LIMIT,
                "%",
            ),
        ]
    }
}
