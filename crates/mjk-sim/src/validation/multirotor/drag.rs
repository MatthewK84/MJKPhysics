//! Rotor drag: how close each rotor's in-plane drag is to a line through the origin at its hover
//! speed, the criterion of the rotor-drag study (#22); and beside the drag of a rotor of the same
//! size that NASA measured in a wind tunnel, which no check judges.

use core::f64::consts::PI;

use super::vehicles::BladedRotor;
use super::{MultirotorError, Row};
use crate::validation::rotor_drag::{
    DragPoint, STEPS, TOLERANCE, edgewise_m_s, largest_departure, slope,
};

/// Newtons in a pound of force.
const N_PER_LBF: f64 = 4.448_221_615_260_5;

/// Pascals in a pound of force per square foot.
const PA_PER_PSF: f64 = 47.880_258_980_336;

/// The dynamic pressure of the measurement, lb/ft².
const MEASURED_PSF: f64 = 0.48;

/// One degree, rad.
const DEGREE: f64 = PI / 180.0;

/// A 3DR SOLO rotor, 10 inches across, level in the wind tunnel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Measured {
    /// Its speed, rpm.
    pub rpm: f64,
    /// Its lift, lb.
    pub lift_lbf: f64,
    /// Its drag, lb.
    pub drag_lbf: f64,
}

/// The points at 0° pitch of figures 31 and 32 of Russell and others (2016), read from the
/// figures' vector drawing. The run at 5100 rpm has no point at 0°.
pub const MEASURED: [Measured; 4] = [
    measured(4600.0, 0.732, 0.026),
    measured(5700.0, 1.032, 0.047),
    measured(6300.0, 1.252, 0.062),
    measured(6800.0, 1.412, 0.088),
];

const fn measured(rpm: f64, lift_lbf: f64, drag_lbf: f64) -> Measured {
    Measured {
        rpm,
        lift_lbf,
        drag_lbf,
    }
}

impl Measured {
    /// The lift, N.
    #[must_use]
    pub fn lift_n(&self) -> f64 {
        N_PER_LBF * self.lift_lbf
    }

    /// The drag, N.
    #[must_use]
    pub fn drag_n(&self) -> f64 {
        N_PER_LBF * self.drag_lbf
    }

    /// The drag, N, that one degree of misalignment adds or takes: that share of the lift.
    #[must_use]
    pub fn per_degree_n(&self) -> f64 {
        self.lift_n() * DEGREE
    }
}

/// A rotor's drag.
#[derive(Clone, Debug, PartialEq)]
pub struct Drag {
    /// The vehicle.
    pub vehicle: &'static str,
    /// The rotor's drag against edgewise speed, at its hover speed.
    pub points: Vec<DragPoint>,
    /// Its drag, N, at each speed of [`MEASURED`], at the measurement's airspeed.
    pub at_measured_n: Vec<f64>,
    /// The vehicle's rotor drag over its mass and airspeed, 1/s, from the line.
    pub per_mass_1_s: f64,
}

/// The airspeed of the measurement in sea-level air of `density_kg_m3`, m/s.
#[must_use]
pub fn measured_airspeed_m_s(density_kg_m3: f64) -> f64 {
    libm::sqrt(2.0 * MEASURED_PSF * PA_PER_PSF / density_kg_m3)
}

/// The drag of `rotor`.
///
/// # Errors
///
/// A [`MultirotorError`] if the rotor refuses a condition.
pub fn drag(rotor: &BladedRotor) -> Result<Drag, MultirotorError> {
    let points = (0..=STEPS)
        .map(|step| {
            let speed_m_s = edgewise_m_s(step);
            Ok(DragPoint {
                edgewise_m_s: speed_m_s,
                loads: rotor.loads(rotor.hover_rad_s, 0.0, speed_m_s)?,
            })
        })
        .collect::<Result<Vec<_>, _>>()
        .map_err(MultirotorError::Rotor)?;
    let airspeed = measured_airspeed_m_s(rotor.density_kg_m3());
    let at_measured_n = MEASURED
        .iter()
        .map(|point| {
            let loads = rotor.loads(point.rpm * PI / 30.0, 0.0, airspeed)?;
            Ok(loads.h_force_n)
        })
        .collect::<Result<Vec<_>, _>>()
        .map_err(MultirotorError::Rotor)?;
    Ok(Drag {
        vehicle: rotor.vehicle,
        per_mass_1_s: slope(&points) / rotor.mass_kg,
        points,
        at_measured_n,
    })
}

impl Drag {
    /// The least and the greatest ratio of this rotor's drag to the measured one's.
    #[must_use]
    pub fn over_measured(&self) -> (f64, f64) {
        self.at_measured_n
            .iter()
            .zip(MEASURED)
            .map(|(ours, point)| ours / point.drag_n())
            .fold((f64::INFINITY, 0.0), |(least, most), ratio| {
                (least.min(ratio), most.max(ratio))
            })
    }

    /// Its line of the table.
    #[must_use]
    pub fn row(&self) -> Row {
        let departure = largest_departure(&self.points);
        Row {
            topic: "Rotor drag",
            vehicle: self.vehicle,
            check: "Departure from a line, to 5 m/s",
            result: format!("{:.2} %", 100.0 * departure),
            limit: format!("≤ {:.0} %", 100.0 * TOLERANCE),
            passed: departure <= TOLERANCE,
        }
    }
}
