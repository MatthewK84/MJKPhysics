//! The propeller study of [#21](https://github.com/MatthewK84/MJKPhysics/issues/21) and
//! [#102](https://github.com/MatthewK84/MJKPhysics/issues/102): blade element momentum theory beside
//! the UIUC measurements of two propellers, static and in the wind tunnel, and the trend of thrust
//! with climb speed.
//!
//! - UIUC's own DA4002 9×6.75 (Deters, Ananda and Selig, 2014), whose section, the SDA1075, is
//!   published.
//! - The APC Slow Flyer 10×4.7 (Brandt and Selig, 2011), whose sections are not: the E63 stands in.
//!
//! The model is built only from published inputs: the UIUC geometry, and XFOIL polars chosen before
//! any comparison. Nothing is fitted to the measurements. Air is the standard atmosphere at sea
//! level.
//!
//! The pass criterion, set before the comparison: at each point, the model's `C_T` is within
//! 0.10 of the static `C_T` measured at the same speed, `|ΔC_T| ≤ 0.10·C_T,static`, so the
//! allowance does not vanish where the measured thrust crosses zero. The relative error is also
//! shown wherever the measured `C_T` is above 0.02. Every point of the DA4002 decides the study's
//! result, and so do the Slow Flyer's static points and both climb trends. The Slow Flyer's
//! wind-tunnel points are reported beside them, a known gap (see [`passed`]).

pub mod da4002;
pub mod uiuc;

use core::f64::consts::PI;

use mjk_aero::rotor::{
    Blade, Losses, Performance, Polar, PolarRow, Propeller, RotorError, Station,
};
use mjk_env::{Air, Atmosphere};

use crate::airfoils::{e63, sda1075};

use uiuc::{Run, StaticPoint};

/// Annuli the blade is divided into.
pub const ANNULI: usize = 40;

/// The allowance on `C_T`, as a fraction of the static `C_T` at the same speed.
pub const ALLOWANCE: f64 = 0.10;

/// The measured `C_T` above which the relative error is shown.
pub const RELATIVE_FROM: f64 = 0.02;

/// Climb speeds per run in the trend check, from rest to the run's largest advance ratio.
pub const CLIMB_POINTS: u32 = 40;

/// The radius ratio whose chord sets the aspect ratio for Viterna's drag, Eq. (BEMT-9).
const THREE_QUARTERS: f64 = 0.75;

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

/// One propeller's published data: its shape, and what UIUC measured.
#[derive(Clone, Copy, Debug)]
struct Tested {
    diameter_m: f64,
    blades: u32,
    /// Radius ratio, chord ratio and twist in degrees at each station.
    geometry: &'static [(f64, f64, f64)],
    static_points: &'static [StaticPoint],
    runs: &'static [Run],
}

/// The APC Slow Flyer 10×4.7.
const SLOW_FLYER: Tested = Tested {
    diameter_m: uiuc::DIAMETER_M,
    blades: uiuc::BLADES,
    geometry: &uiuc::GEOMETRY,
    static_points: &uiuc::STATIC,
    runs: &uiuc::RUNS,
};

/// UIUC's DA4002 9×6.75, with its blades as measured.
const DA4002: Tested = Tested {
    diameter_m: da4002::DIAMETER_M,
    blades: da4002::BLADES,
    geometry: &da4002::GEOMETRY,
    static_points: &da4002::STATIC,
    runs: &da4002::RUNS,
};

/// The same measurements, with the blades as designed.
const DA4002_DESIGN: Tested = Tested {
    geometry: &da4002::DESIGN,
    ..DA4002
};

/// One propeller beside its measurements.
#[derive(Clone, Debug, PartialEq)]
pub struct Measured {
    /// Static points, in rising speed.
    pub static_points: Vec<Comparison>,
    /// Wind-tunnel points, run by run.
    pub tunnel_points: Vec<Comparison>,
    /// The climb trend at each run's speed.
    pub climb: Vec<ClimbTrend>,
}

/// The whole study.
#[derive(Clone, Debug, PartialEq)]
pub struct PropellerStudy {
    /// UIUC's DA4002 9×6.75, with its blades as measured.
    pub da4002: Measured,
    /// The same propeller with its blades as designed, for comparison only.
    pub da4002_design: Measured,
    /// The APC Slow Flyer 10×4.7.
    pub slow_flyer: Measured,
}

/// The propeller that `tested` describes, with the airfoil of `rows` at every station.
fn built(tested: &Tested, rows: &[PolarRow<'_>]) -> Result<Propeller, RotorError> {
    let stations: Vec<Station> = tested
        .geometry
        .iter()
        .map(|&(radius_ratio, chord_ratio, twist_deg)| Station {
            radius_ratio,
            chord_ratio,
            twist_rad: twist_deg * PI / 180.0,
        })
        .collect();
    let losses = Losses {
        tip: true,
        root: true,
    };
    let radius_m = 0.5 * tested.diameter_m;
    let blade = Blade::new(radius_m, tested.blades, &stations, ANNULI, losses)?;
    let chord_ratio = tested
        .geometry
        .iter()
        .find(|station| station.0 >= THREE_QUARTERS)
        .map_or(f64::NAN, |station| station.1);
    Ok(Propeller::new(blade, Polar::new(rows, 1.0 / chord_ratio)?))
}

/// The APC Slow Flyer 10×4.7 as the model sees it: the UIUC geometry and the E63 polars.
///
/// # Errors
///
/// A [`RotorError`] only if the published data were malformed, which a test rules out.
pub fn propeller() -> Result<Propeller, RotorError> {
    built(&SLOW_FLYER, &e63::rows())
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

/// The measured static `C_T` at `rpm`, linear between the published speeds of `points`.
#[must_use]
pub fn static_thrust(points: &[StaticPoint], rpm: f64) -> f64 {
    let last = points.len().saturating_sub(2);
    let index = points
        .iter()
        .skip(1)
        .position(|point| rpm < point.rpm)
        .unwrap_or(last)
        .min(last);
    let mut pairs = points.iter().zip(points.iter().skip(1));
    pairs.nth(index).map_or(f64::NAN, |(low, high)| {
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
    let axial_m_s = advance_ratio * rpm / 60.0 * 2.0 * propeller.blade().radius_m();
    propeller.solve(speed_rad_s, axial_m_s, air)
}

fn comparison(
    propeller: &Propeller,
    air: &Air,
    static_points: &[StaticPoint],
    (rpm, advance_ratio): (f64, f64),
    (measured_thrust, measured_power): (f64, f64),
) -> Result<Comparison, RotorError> {
    Ok(Comparison {
        rpm,
        advance_ratio,
        measured_thrust,
        measured_power,
        model: model_at(propeller, rpm, advance_ratio, air)?,
        allowance: ALLOWANCE * static_thrust(static_points, rpm),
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

/// Every static and wind-tunnel point of `tested`, and the climb trend at each run's speed.
fn measured(tested: &Tested, propeller: &Propeller, air: &Air) -> Result<Measured, RotorError> {
    let stands = tested.static_points;
    let static_points = stands
        .iter()
        .map(|point| {
            let coefficients = (point.thrust_coefficient, point.power_coefficient);
            comparison(propeller, air, stands, (point.rpm, 0.0), coefficients)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut tunnel_points = Vec::new();
    let mut climb = Vec::with_capacity(tested.runs.len());
    for run in tested.runs {
        for point in run.points {
            let coefficients = (point.thrust_coefficient, point.power_coefficient);
            let at = (run.rpm, point.advance_ratio);
            tunnel_points.push(comparison(propeller, air, stands, at, coefficients)?);
        }
        let max_advance_ratio = run.points.last().map_or(0.0, |point| point.advance_ratio);
        climb.push(climb_trend(propeller, air, run.rpm, max_advance_ratio)?);
    }
    Ok(Measured {
        static_points,
        tunnel_points,
        climb,
    })
}

/// The study: each propeller beside its measurements.
///
/// # Errors
///
/// A [`RotorError`] only if the published data were malformed, which a test rules out.
pub fn propeller_study() -> Result<PropellerStudy, RotorError> {
    let air = air();
    let section = sda1075::rows();
    Ok(PropellerStudy {
        da4002: measured(&DA4002, &built(&DA4002, &section)?, &air)?,
        da4002_design: measured(&DA4002_DESIGN, &built(&DA4002_DESIGN, &section)?, &air)?,
        slow_flyer: measured(&SLOW_FLYER, &propeller()?, &air)?,
    })
}

impl Measured {
    /// True if every static point is within its allowance and thrust falls with climb speed at every
    /// run.
    #[must_use]
    pub fn still_and_trend_pass(&self) -> bool {
        self.static_points.iter().all(Comparison::passed)
            && self.climb.iter().all(|trend| trend.falls)
    }

    /// True if every wind-tunnel point is within its allowance.
    #[must_use]
    pub fn tunnel_passes(&self) -> bool {
        self.tunnel_points.iter().all(Comparison::passed)
    }
}

/// True if every point of the DA4002 is within its allowance, every static point of the Slow Flyer
/// is, and thrust falls with climb speed at every run of both.
///
/// The Slow Flyer's wind-tunnel points are reported but do not decide the result: its sections are
/// not published, and with the E63 in their place the model loses thrust too fast with advance
/// ratio, a known gap that the book's propeller page explains
/// ([#102](https://github.com/MatthewK84/MJKPhysics/issues/102)).
#[must_use]
pub fn passed(study: &PropellerStudy) -> bool {
    study.da4002.still_and_trend_pass()
        && study.da4002.tunnel_passes()
        && study.slow_flyer.still_and_trend_pass()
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

/// One propeller's tables.
fn tables(name: &str, measured: &Measured) -> String {
    let static_lines: String = measured.static_points.iter().map(table_line).collect();
    let tunnel_lines: String = measured.tunnel_points.iter().map(table_line).collect();
    let climb_lines: String = measured.climb.iter().map(climb_line).collect();
    format!(
        "#### {name}: static\n\n{HEADER}{static_lines}\n{}\n\
         #### {name}: wind tunnel\n\n{HEADER}{tunnel_lines}\n{}\n\
         #### {name}: thrust against climb speed\n\n\
         | rpm | J swept | Points | Thrust falls at every step |\n|---:|---|---:|---|\n{climb_lines}",
        summary(&measured.static_points),
        summary(&measured.tunnel_points),
    )
}

/// The study as Markdown, as `mjk validate propeller` prints it and the book includes it.
#[must_use]
pub fn markdown(study: &PropellerStudy) -> String {
    format!(
        "{}\n#### DA4002 9×6.75 with its blades as designed\n\n- Static: {}- Wind tunnel: {}\n{}",
        tables("DA4002 9×6.75", &study.da4002),
        summary(&study.da4002_design.static_points),
        summary(&study.da4002_design.tunnel_points),
        tables("APC Slow Flyer 10×4.7", &study.slow_flyer),
    )
}
