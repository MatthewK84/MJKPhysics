//! The rotor-drag study of [#22](https://github.com/MatthewK84/MJKPhysics/issues/22): at low
//! edgewise speed a rotor's in-plane drag, the H-force, is close to linear in the airspeed,
//! the rotor drag that multirotor estimators rely on (Mahony, Kumar and Corke, 2012).
//!
//! The rotor is the propeller study's APC Slow Flyer 10×4.7, from the UIUC geometry and the
//! E63 polars, with rigid blades: no flap data are published for it. It turns at 5000 rpm in
//! sea-level standard air with no axial speed, and moves edgewise from rest to 5 m/s.
//!
//! The pass criterion, set before the comparison: the H-force departs from the least-squares
//! line through the origin by no more than [`TOLERANCE`] of its value at the largest speed;
//! and at zero edgewise speed the thrust, torque and power are the axial solve's to the bit.
//! There are no measurements of this rotor in edgewise flow; the comparison with data is #31.

use core::f64::consts::PI;

use mjk_aero::rotor::{Performance, RelativeWind, RotorError, RotorLoads, Spin};
use mjk_env::{Air, Atmosphere};

use super::propeller::propeller;

/// The rotor speed, rpm.
pub const RPM: f64 = 5000.0;

/// The largest edgewise speed, m/s.
pub const MAX_EDGEWISE_M_S: f64 = 5.0;

/// Steps of edgewise speed from rest to [`MAX_EDGEWISE_M_S`].
pub const STEPS: u32 = 10;

/// The largest departure from the line that passes, as a fraction of the H-force at
/// [`MAX_EDGEWISE_M_S`].
pub const TOLERANCE: f64 = 0.05;

/// The rotor's loads at one edgewise speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DragPoint {
    /// The edgewise speed, m/s.
    pub edgewise_m_s: f64,
    /// The loads.
    pub loads: RotorLoads,
}

/// The whole study.
#[derive(Clone, Debug, PartialEq)]
pub struct RotorDragStudy {
    /// One point per edgewise speed, from rest.
    pub points: Vec<DragPoint>,
    /// The axial solve at the same speed, for the comparison at rest.
    pub axial: Performance,
}

/// The rotor speed, rad/s.
#[must_use]
pub fn speed_rad_s() -> f64 {
    RPM * PI / 30.0
}

/// The edgewise speed of step `step` of [`STEPS`].
#[must_use]
pub fn edgewise_m_s(step: u32) -> f64 {
    MAX_EDGEWISE_M_S * f64::from(step) / f64::from(STEPS)
}

/// Sea-level standard air.
fn air() -> Air {
    Atmosphere::standard().at(0.0).unwrap_or(Air {
        temperature_k: f64::NAN,
        pressure_pa: f64::NAN,
        density_kg_m3: f64::NAN,
        speed_of_sound_m_s: f64::NAN,
        dynamic_viscosity_pa_s: f64::NAN,
    })
}

/// The study: the rotor at every edgewise speed, and the axial solve.
///
/// # Errors
///
/// A [`RotorError`] only if the published data were malformed, which a test rules out.
pub fn rotor_drag_study() -> Result<RotorDragStudy, RotorError> {
    let rotor = propeller()?;
    let air = air();
    let points = (0..=STEPS)
        .map(|step| {
            let wind = RelativeWind {
                axial_m_s: 0.0,
                edgewise_m_s: edgewise_m_s(step),
            };
            let loads = rotor.solve_oblique(speed_rad_s(), wind, Spin::CounterClockwise, &air)?;
            Ok(DragPoint {
                edgewise_m_s: wind.edgewise_m_s,
                loads,
            })
        })
        .collect::<Result<Vec<_>, RotorError>>()?;
    let axial = rotor.solve(speed_rad_s(), 0.0, &air)?;
    Ok(RotorDragStudy { points, axial })
}

/// The slope of the least-squares line through the origin, `Σ V·H / Σ V²`, N per m/s.
#[must_use]
pub fn slope(points: &[DragPoint]) -> f64 {
    let (moment, square) = points.iter().fold((0.0, 0.0), |(moment, square), point| {
        let speed = point.edgewise_m_s;
        (
            moment + speed * point.loads.h_force_n,
            square + speed * speed,
        )
    });
    moment / square
}

/// The H-force at the largest edgewise speed, N.
#[must_use]
pub fn largest_force(points: &[DragPoint]) -> f64 {
    points
        .last()
        .map_or(f64::NAN, |point| point.loads.h_force_n)
}

/// Each point's departure from the line, as a fraction of [`largest_force`].
#[must_use]
pub fn departures(points: &[DragPoint]) -> Vec<f64> {
    let (slope, scale) = (slope(points), largest_force(points));
    points
        .iter()
        .map(|point| (point.loads.h_force_n - slope * point.edgewise_m_s) / scale)
        .collect()
}

/// The largest departure from the line, as a fraction of [`largest_force`].
#[must_use]
pub fn largest_departure(points: &[DragPoint]) -> f64 {
    departures(points)
        .into_iter()
        .map(f64::abs)
        .fold(0.0, f64::max)
}

/// True if the loads at rest are the axial solve's to the bit.
#[must_use]
pub fn axial_identical(study: &RotorDragStudy) -> bool {
    study.points.first().is_some_and(|point| {
        point.loads.thrust_n.to_bits() == study.axial.thrust_n.to_bits()
            && point.loads.torque_n_m.to_bits() == study.axial.torque_n_m.to_bits()
            && point.loads.power_w.to_bits() == study.axial.power_w.to_bits()
    })
}

/// True if the H-force is within [`TOLERANCE`] of the line and the rest point is the axial
/// solve's.
#[must_use]
pub fn passed(study: &RotorDragStudy) -> bool {
    largest_departure(&study.points) <= TOLERANCE && axial_identical(study)
}

const HEADER: &str = "| V (m/s) | μ | Thrust (N) | H-force (mN) | Line (mN) | Departure | \
                      H/(ΩV) (μN·s²/m) | Annuli off the polar |\n\
                      |---:|---:|---:|---:|---:|---:|---:|---:|\n";

fn table_line(point: &DragPoint, slope: f64, departure: f64) -> String {
    let loads = &point.loads;
    let per_speed = if point.edgewise_m_s > 0.0 {
        let value = loads.h_force_n / (speed_rad_s() * point.edgewise_m_s);
        format!("{:.3}", 1e6 * value)
    } else {
        "—".to_owned()
    };
    format!(
        "| {:.1} | {:.4} | {:.4} | {:.3} | {:.3} | {:+.2} % | {per_speed} | {} |\n",
        point.edgewise_m_s,
        loads.advance_ratio,
        loads.thrust_n,
        1e3 * loads.h_force_n,
        1e3 * slope * point.edgewise_m_s,
        100.0 * departure,
        loads.validity.axial.reynolds_out_of_range,
    )
}

/// The study as Markdown, as `mjk validate rotor-drag` prints it and the book includes it.
#[must_use]
pub fn markdown(study: &RotorDragStudy) -> String {
    let slope = slope(&study.points);
    let lines: String = study
        .points
        .iter()
        .zip(departures(&study.points))
        .map(|(point, departure)| table_line(point, slope, departure))
        .collect();
    let linear = if largest_departure(&study.points) <= TOLERANCE {
        "Pass"
    } else {
        "Fail"
    };
    let identical = if axial_identical(study) {
        "Pass"
    } else {
        "Fail"
    };
    format!(
        "{HEADER}{lines}\n\
         The line through the origin is {:.3} mN per m/s. The largest departure from it is \
         {:.2} % of the H-force at {MAX_EDGEWISE_M_S:.0} m/s, against {:.0} %: {linear}.\n\n\
         At zero edgewise speed the thrust, torque and power are the axial solve's to the bit: \
         {identical}.\n",
        1e3 * slope,
        100.0 * largest_departure(&study.points),
        100.0 * TOLERANCE,
    )
}
