//! Climb: the power a rotor needs to carry the same weight upward, against the least momentum
//! theory allows, Eq. (MR-2); and the thrust it loses if its speed is held instead.
//!
//! Momentum theory bounds the whole power, not the power added to hover's: the blades' losses can
//! fall as a climb begins, so the power added can be less than the ideal rotor's.

use super::inflow::{hover_induced_m_s, momentum_theory_m_s};
use super::vehicles::BladedRotor;
use super::{MultirotorError, Row};

/// The largest climb speed, m/s.
pub const MAX_CLIMB_M_S: f64 = 5.0;

/// Steps of climb speed from hover to [`MAX_CLIMB_M_S`].
pub const STEPS: u32 = 10;

/// The rotor at one climb speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClimbPoint {
    /// The climb speed, m/s.
    pub climb_m_s: f64,
    /// The rotor speed that carries the weight, rad/s.
    pub speed_rad_s: f64,
    /// The shaft power there, W.
    pub power_w: f64,
    /// The least power momentum theory allows, W, Eq. (MR-2).
    pub ideal_w: f64,
    /// The thrust at the hover's rotor speed, N.
    pub held_thrust_n: f64,
}

/// A rotor's climb.
#[derive(Clone, Debug, PartialEq)]
pub struct Climb {
    /// The vehicle.
    pub vehicle: &'static str,
    /// One point per climb speed, from hover.
    pub points: Vec<ClimbPoint>,
}

/// The climb of `rotor`.
///
/// # Errors
///
/// A [`MultirotorError`] if the rotor refuses a condition.
pub fn climb(rotor: &BladedRotor) -> Result<Climb, MultirotorError> {
    let hover_m_s = hover_induced_m_s(rotor);
    let points = (0..=STEPS)
        .map(|step| {
            let climb_m_s = MAX_CLIMB_M_S * f64::from(step) / f64::from(STEPS);
            let speed_rad_s = rotor.trimmed_rad_s(climb_m_s)?;
            let through = climb_m_s + momentum_theory_m_s(hover_m_s, climb_m_s);
            Ok(ClimbPoint {
                climb_m_s,
                speed_rad_s,
                power_w: rotor.loads(speed_rad_s, climb_m_s, 0.0)?.power_w,
                ideal_w: rotor.thrust_n * through,
                held_thrust_n: rotor.loads(rotor.hover_rad_s, climb_m_s, 0.0)?.thrust_n,
            })
        })
        .collect::<Result<Vec<_>, _>>()
        .map_err(MultirotorError::Rotor)?;
    Ok(Climb {
        vehicle: rotor.vehicle,
        points,
    })
}

impl Climb {
    /// The least ratio of the power to momentum theory's, from hover up.
    #[must_use]
    pub fn least_ratio(&self) -> f64 {
        self.points
            .iter()
            .map(|point| point.power_w / point.ideal_w)
            .fold(f64::INFINITY, f64::min)
    }

    /// The smallest rise in power from one climb speed to the next, W.
    #[must_use]
    pub fn least_rise_w(&self) -> f64 {
        self.points
            .iter()
            .zip(self.points.iter().skip(1))
            .map(|(before, after)| after.power_w - before.power_w)
            .fold(f64::INFINITY, f64::min)
    }

    /// Its lines of the table.
    #[must_use]
    pub fn rows(&self) -> [Row; 2] {
        let (ratio, rise) = (self.least_ratio(), self.least_rise_w());
        [
            Row {
                topic: "Climb",
                vehicle: self.vehicle,
                check: "Least power over momentum theory's, 0 to 5 m/s",
                result: format!("{ratio:.3}"),
                limit: "≥ 1".to_owned(),
                passed: ratio >= 1.0,
            },
            Row {
                topic: "Climb",
                vehicle: self.vehicle,
                check: "Least rise in power per 0.5 m/s",
                result: format!("{rise:.3} W"),
                limit: "> 0 W".to_owned(),
                passed: rise > 0.0,
            },
        ]
    }
}
