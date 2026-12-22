//! Hover equilibrium: at the speeds the allocator finds, each rotor's model carries the weight,
//! and the vehicle, flown by its controller from there, stays where it is.

use mjk_control::multirotor::Setpoint;
use mjk_env::G0_M_S2;
use mjk_math::Vec3;

use super::vehicles::{Vehicle, hover_speeds_rad_s};
use super::{MultirotorError, Row};
use crate::config::{rotor_model, sea_level};
use crate::validation::flight_control::{ALTITUDE_M, PHYSICS_HZ, hovering};

use mjk_aero::rotor::RelativeWind;

/// The largest difference of thrust from weight, as a fraction of the weight.
pub const BALANCE_LIMIT: f64 = 1e-6;

/// The largest drift, m.
pub const DRIFT_LIMIT_M: f64 = 1e-3;

/// How long the hover is flown, s.
pub const DURATION_S: u32 = 10;

/// The physics steps in [`DURATION_S`].
const TICKS: u32 = DURATION_S * PHYSICS_HZ;

/// A vehicle's hover.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hover {
    /// The vehicle.
    pub vehicle: &'static str,
    /// The first rotor's speed, rad/s.
    pub speed_rad_s: f64,
    /// The rotors' thrust over the weight, less one, on the tier the airframe names.
    pub imbalance: f64,
    /// The farthest it moved from its start, m.
    pub drift_m: f64,
}

/// The rotors' thrust at `speeds_rad_s`, N, on the tier the airframe names.
fn thrust_n(vehicle: &Vehicle, speeds_rad_s: &[f64]) -> Result<f64, MultirotorError> {
    let still = RelativeWind {
        axial_m_s: 0.0,
        edgewise_m_s: 0.0,
    };
    let airframe = &vehicle.airframe;
    let mut total = 0.0;
    for (rotor, speed) in airframe.rotors.iter().zip(speeds_rad_s) {
        let model = rotor_model(airframe, rotor, None)
            .map_err(MultirotorError::Model)?
            .ok_or(MultirotorError::Missing("rotor model"))?;
        let loads = model
            .loads(*speed, still, rotor.spin.sense(), &sea_level())
            .map_err(MultirotorError::Rotor)?;
        total += loads.thrust_n;
    }
    Ok(total)
}

/// The farthest `vehicle` moves from its start in [`DURATION_S`] of holding it, m.
fn drift_m(vehicle: &Vehicle) -> Result<f64, MultirotorError> {
    let start = Vec3::new(0.0, 0.0, -ALTITUDE_M);
    let hold = Setpoint::Position {
        position_m: start,
        yaw_rad: 0.0,
    };
    let mut flown = hovering(&vehicle.airframe, hold).map_err(MultirotorError::Flight)?;
    let mut farthest: f64 = 0.0;
    for _ in 0..TICKS {
        flown.step();
        let away = flown
            .current()
            .body
            .to_state()
            .map_or(f64::INFINITY, |state| (state.position_m - start).norm());
        farthest = farthest.max(away);
    }
    Ok(farthest)
}

/// `vehicle`'s hover.
///
/// # Errors
///
/// A [`MultirotorError`] if the vehicle cannot be flown.
pub fn hover(vehicle: &Vehicle) -> Result<Hover, MultirotorError> {
    let speeds = hover_speeds_rad_s(vehicle)?;
    let weight_n = vehicle.airframe.mass.mass_kg() * G0_M_S2;
    Ok(Hover {
        vehicle: vehicle.name,
        speed_rad_s: *speeds.first().ok_or(MultirotorError::Missing("rotor"))?,
        imbalance: thrust_n(vehicle, &speeds)? / weight_n - 1.0,
        drift_m: drift_m(vehicle)?,
    })
}

impl Hover {
    /// Its lines of the table.
    #[must_use]
    pub fn rows(&self) -> [Row; 2] {
        let balance = self.imbalance.abs();
        [
            Row {
                topic: "Hover",
                vehicle: self.vehicle,
                check: "Thrust less weight, over the weight",
                result: if balance > 0.0 {
                    format!("{balance:.1e}")
                } else {
                    "0".to_owned()
                },
                limit: format!("≤ {BALANCE_LIMIT:.0e}"),
                passed: balance <= BALANCE_LIMIT,
            },
            Row {
                topic: "Hover",
                vehicle: self.vehicle,
                check: "Farthest from its start in 10 s",
                result: format!("{:.4} mm", 1e3 * self.drift_m),
                limit: format!("≤ {:.0} mm", 1e3 * DRIFT_LIMIT_M),
                passed: self.drift_m <= DRIFT_LIMIT_M,
            },
        ]
    }
}
