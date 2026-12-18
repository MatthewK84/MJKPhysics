//! The propeller study of [#21](https://github.com/MatthewK84/MJKPhysics/issues/21): blade
//! element momentum theory beside the UIUC measurements of the APC Slow Flyer 10×4.7
//! (Brandt and Selig, 2011), static and in four wind-tunnel runs, and the trend of thrust with
//! climb speed.
//!
//! The model is built only from published inputs: the UIUC geometry, and XFOIL polars of the
//! E63 chosen before any comparison. Nothing is fitted to the measurements. Air is the standard
//! atmosphere at sea level.
//!
//! The pass criterion, set before the comparison: at each point, the model's `C_T` is within
//! 0.10 of the static `C_T` measured at the same speed, `|ΔC_T| ≤ 0.10·C_T,static`, so the
//! allowance does not vanish where the measured thrust crosses zero. The relative error is also
//! shown wherever the measured `C_T` is above 0.02. The static points and the climb trend decide
//! the study's result; the wind-tunnel points are reported beside them, a known gap (see
//! [`passed`]).

pub mod uiuc;

use core::f64::consts::PI;

use mjk_aero::rotor::{Blade, Losses, Performance, Polar, Propeller, RotorError, Station};
use mjk_env::{Air, Atmosphere};

use crate::airfoils::e63;

use uiuc::{BLADES, DIAMETER_M, GEOMETRY, RUNS, STATIC};

/// Annuli the blade is divided into.
pub const ANNULI: usize = 40;

/// The allowance on `C_T`, as a fraction of the static `C_T` at the same speed.
pub const ALLOWANCE: f64 = 0.10;

/// The measured `C_T` above which the relative error is shown.
pub const RELATIVE_FROM: f64 = 0.02;

/// Climb speeds per run in the trend check, from rest to the run's largest advance ratio.
pub const CLIMB_POINTS: u32 = 40;

/// The chord ratio at 0.75 R, which sets the aspect ratio for Viterna's drag, Eq. (BEMT-9).
const CHORD_RATIO_AT_THREE_QUARTERS: f64 = 0.197;

/// One comparison with a measurement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Comparison {
    /// Speed, rpm.
    pub rpm: f64,
    /// Advance ratio; 0 for a static point.
    pub advance_ratio: f64,
    /// Measured `C_T`.
    pub measured_thrust: f64,
    /// Measured `C_P`.
    pub measured_power: f64,
    /// The model at the same speed and advance ratio.
    pub model: Performance,
    /// The largest `|ΔC_T|` that passes: [`ALLOWANCE`] times the static `C_T` at this speed.
    pub allowance: f64,
}

impl Comparison {
    /// The model's `C_T` less the measured one.
    #[must_use]
    pub fn thrust_error(&self) -> f64 {
        self.model.thrust_coefficient - self.measured_thrust
    }

    /// True if `|ΔC_T|` is within the allowance.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.thrust_error().abs() <= self.allowance
    }
}

/// Thrust against climb speed at one run's speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClimbTrend {
    /// Speed, rpm.
    pub rpm: f64,
    /// The largest advance ratio swept.
    pub max_advance_ratio: f64,
    /// True if thrust fell at every step of climb speed.
    pub falls: bool,
}

/// The whole study.
#[derive(Clone, Debug, PartialEq)]
pub struct PropellerStudy {
    /// Static points, in rising speed.
    pub static_points: Vec<Comparison>,
    /// Wind-tunnel points, run by run.
    pub tunnel_points: Vec<Comparison>,
    /// The climb trend at each run's speed.
    pub climb: Vec<ClimbTrend>,
}

/// The APC Slow Flyer 10×4.7 as the model sees it: the UIUC geometry and the E63 polars.
///
/// # Errors
///
/// A [`RotorError`] only if the published data were malformed, which a test rules out.
pub fn propeller() -> Result<Propeller, RotorError> {
    let stations = GEOMETRY.map(|(radius_ratio, chord_ratio, twist_deg)| Station {
        radius_ratio,
        chord_ratio,
        twist_rad: twist_deg * PI / 180.0,
    });
    let losses = Losses {
        tip: true,
        root: true,
    };
    let blade = Blade::new(0.5 * DIAMETER_M, BLADES, &stations, ANNULI, losses)?;
    let polar = Polar::new(&e63::rows(), 1.0 / CHORD_RATIO_AT_THREE_QUARTERS)?;
    Ok(Propeller::new(blade, polar))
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

/// The measured static `C_T` at `rpm`, linear between the published speeds.
#[must_use]
pub fn static_thrust(rpm: f64) -> f64 {
    let pairs = STATIC.iter().zip(STATIC.iter().skip(1));
    let last = STATIC.len().saturating_sub(2);
    let index = STATIC
        .iter()
        .skip(1)
        .position(|point| rpm < point.rpm)
        .unwrap_or(last)
        .min(last);
    pairs.clone().nth(index).map_or(f64::NAN, |(low, high)| {
        let fraction = (rpm - low.rpm) / (high.rpm - low.rpm);
        low.thrust_coefficient + (high.thrust_coefficient - low.thrust_coefficient) * fraction
    })
}

/// The model at `rpm` and advance ratio `advance_ratio`.
fn model_at(
    propeller: &Propeller,
    rpm: f64,
    advance_ratio: f64,
    air: &Air,
) -> Result<Performance, RotorError> {
    let speed_rad_s = rpm * PI / 30.0;
    let axial_m_s = advance_ratio * rpm / 60.0 * DIAMETER_M;
    propeller.solve(speed_rad_s, axial_m_s, air)
}

fn comparison(
    propeller: &Propeller,
    air: &Air,
    (rpm, advance_ratio): (f64, f64),
    (measured_thrust, measured_power): (f64, f64),
) -> Result<Comparison, RotorError> {
    Ok(Comparison {
        rpm,
        advance_ratio,
        measured_thrust,
        measured_power,
        model: model_at(propeller, rpm, advance_ratio, air)?,
        allowance: ALLOWANCE * static_thrust(rpm),
    })
}

/// The advance ratio of step `step` of [`CLIMB_POINTS`], from rest to `max_advance_ratio`.
#[must_use]
pub fn climb_advance_ratio(max_advance_ratio: f64, step: u32) -> f64 {
    max_advance_ratio * f64::from(step) / f64::from(CLIMB_POINTS)
}

/// True if each value is below the one before it.
#[must_use]
pub fn falls(values: &[f64]) -> bool {
    values
        .iter()
        .zip(values.iter().skip(1))
        .all(|(before, after)| after < before)
}

/// Thrust at [`CLIMB_POINTS`] + 1 climb speeds from rest to `max_advance_ratio`, at `rpm`.
fn climb_trend(
    propeller: &Propeller,
    air: &Air,
    rpm: f64,
    max_advance_ratio: f64,
) -> Result<ClimbTrend, RotorError> {
    let thrusts = (0..=CLIMB_POINTS)
        .map(|step| {
            let advance_ratio = climb_advance_ratio(max_advance_ratio, step);
            model_at(propeller, rpm, advance_ratio, air).map(|model| model.thrust_n)
        })
        .collect::<Result<Vec<_>, _>>()?;
    Ok(ClimbTrend {
        rpm,
        max_advance_ratio,
        falls: falls(&thrusts),
    })
}

/// The study: every static and wind-tunnel point, and the climb trend at each run's speed.
///
/// # Errors
///
/// A [`RotorError`] only if the published data were malformed, which a test rules out.
pub fn propeller_study() -> Result<PropellerStudy, RotorError> {
    let propeller = propeller()?;
    let air = air();
    let static_points = STATIC
        .iter()
        .map(|point| {
            let measured = (point.thrust_coefficient, point.power_coefficient);
            comparison(&propeller, &air, (point.rpm, 0.0), measured)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut tunnel_points = Vec::new();
    let mut climb = Vec::with_capacity(RUNS.len());
    for run in &RUNS {
        for point in run.points {
            let measured = (point.thrust_coefficient, point.power_coefficient);
            let at = (run.rpm, point.advance_ratio);
            tunnel_points.push(comparison(&propeller, &air, at, measured)?);
        }
        let max_advance_ratio = run.points.last().map_or(0.0, |point| point.advance_ratio);
        climb.push(climb_trend(&propeller, &air, run.rpm, max_advance_ratio)?);
    }
    Ok(PropellerStudy {
        static_points,
        tunnel_points,
        climb,
    })
}

/// True if every static point is within its allowance and thrust falls with climb speed at
/// every run.
///
/// The wind-tunnel points are reported but do not decide the result: with the E63 polars the
/// model loses thrust too fast with advance ratio, a known gap that the book's propeller page
/// explains and that better low-Reynolds-number polars are to close
/// ([#102](https://github.com/MatthewK84/MJKPhysics/issues/102)).
#[must_use]
pub fn passed(study: &PropellerStudy) -> bool {
    study.static_points.iter().all(Comparison::passed)
        && study.climb.iter().all(|trend| trend.falls)
}

const HEADER: &str = "| rpm | J | C_T measured | C_T model | ΔC_T | Allowance | Relative | \
                      C_P measured | C_P model | Result |\n\
                      |---:|---:|---:|---:|---:|---:|---:|---:|---:|---|\n";

fn table_line(point: &Comparison) -> String {
    let relative = if point.measured_thrust > RELATIVE_FROM {
        format!(
            "{:+.1} %",
            100.0 * point.thrust_error() / point.measured_thrust
        )
    } else {
        "—".to_owned()
    };
    let result = if point.passed() { "Pass" } else { "Fail" };
    format!(
        "| {:.0} | {:.3} | {:.4} | {:.4} | {:+.4} | {:.4} | {relative} | {:.4} | {:.4} | {result} |\n",
        point.rpm,
        point.advance_ratio,
        point.measured_thrust,
        point.model.thrust_coefficient,
        point.thrust_error(),
        point.allowance,
        point.measured_power,
        point.model.power_coefficient,
    )
}

fn summary(points: &[Comparison]) -> String {
    let passing = points.iter().filter(|point| point.passed()).count();
    let worst = points
        .iter()
        .map(|point| point.thrust_error().abs() / point.allowance)
        .fold(0.0, f64::max);
    format!(
        "{passing} of {} points pass; the largest |ΔC_T| is {:.2} of its allowance.\n",
        points.len(),
        worst
    )
}

fn climb_line(trend: &ClimbTrend) -> String {
    let result = if trend.falls { "Pass" } else { "Fail" };
    format!(
        "| {:.0} | 0 to {:.3} | {} | {result} |\n",
        trend.rpm,
        trend.max_advance_ratio,
        CLIMB_POINTS + 1
    )
}

/// The study as Markdown, as `mjk validate propeller` prints it and the book includes it.
#[must_use]
pub fn markdown(study: &PropellerStudy) -> String {
    let static_lines: String = study.static_points.iter().map(table_line).collect();
    let tunnel_lines: String = study.tunnel_points.iter().map(table_line).collect();
    let climb_lines: String = study.climb.iter().map(climb_line).collect();
    format!(
        "### Static\n\n{HEADER}{static_lines}\n{}\n### Wind tunnel\n\n{HEADER}{tunnel_lines}\n{}\n\
         ### Thrust against climb speed\n\n\
         | rpm | J swept | Points | Thrust falls at every step |\n|---:|---|---:|---|\n{climb_lines}",
        summary(&study.static_points),
        summary(&study.tunnel_points),
    )
}
