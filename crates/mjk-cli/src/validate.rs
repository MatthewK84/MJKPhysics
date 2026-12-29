//! `mjk validate`: the validation studies, as the Markdown tables the book includes.
//!
//! Every table is identical on every run and platform. A study that fails, such as an analytic
//! check outside its tolerance, still writes its table, and `mjk` then exits with code 1.

use std::fmt;
use std::hint::black_box;
use std::path::Path;
use std::time::Instant;

use mjk_sim::validation::aerosonde::{self, aerosonde_study};
use mjk_sim::validation::analytic::{self, analytic_study};
use mjk_sim::validation::atmosphere::{self, atmosphere_study};
use mjk_sim::validation::battery::{self, battery_study};
use mjk_sim::validation::body_aero::{self, body_aero_study};
use mjk_sim::validation::contact::{self, contact_study};
use mjk_sim::validation::determinism::{self, determinism_study};
use mjk_sim::validation::dynamic_inflow::{self, dynamic_inflow_study};
use mjk_sim::validation::flight_control::{self, flight_control_study};
use mjk_sim::validation::geometric_control::{self, geometric_control_study};
use mjk_sim::validation::inertial_sensors::{self, inertial_study};
use mjk_sim::validation::integrators::{self, Method, integrator_study};
use mjk_sim::validation::motor::{self, motor_study};
use mjk_sim::validation::multirotor::{self, multirotor_study};
use mjk_sim::validation::propeller::{self, propeller_study};
use mjk_sim::validation::rotor_drag::{self, rotor_drag_study};
use mjk_sim::validation::rotor_tiers::{self, rotor_tiers_study};
use mjk_sim::validation::skywalker_x8::{self, skywalker_study};
use mjk_sim::validation::tier_mission::{self, tier_mission_study};
use mjk_sim::validation::turbulence::{self, turbulence_study};
use mjk_sim::validation::wing_routes::{self, wing_routes_study};

use crate::args::Study;
use crate::exit::{Exit, Failure};
use crate::files::{self, STDIO};

/// Step size and step count for `validate integrators --timing`.
const TIMING_RUN: (f64, u32) = (0.01, 10_000);

/// A study's table, and whether the study passed.
struct Table {
    markdown: String,
    passed: bool,
}

/// A study's results as its table, or why it could not run.
fn tabulate<T, E: fmt::Display>(
    results: Result<T, E>,
    markdown: impl Fn(&T) -> String,
    passed: impl Fn(&T) -> bool,
) -> Result<Table, String> {
    results
        .map(|results| Table {
            markdown: markdown(&results),
            passed: passed(&results),
        })
        .map_err(|error| error.to_string())
}

/// Runs `study`, or says why it could not run.
fn table(study: Study) -> Result<Table, Failure> {
    tabulated(study).map_err(|error| {
        Failure::simulation(format!("the {} study could not run: {error}", study.name()))
    })
}

/// The determinism study compares two runs rather than checking rows.
fn determinism_table() -> Result<Table, String> {
    tabulate(
        determinism_study(),
        |(recorded, replayed)| determinism::markdown(recorded, replayed),
        |(recorded, replayed)| determinism::reproduced(recorded, replayed),
    )
}

/// The simulation loop against closed-form solutions.
fn analytic_table() -> Result<Table, String> {
    tabulate(
        analytic_study(),
        |checks| analytic::markdown(checks),
        |checks| analytic::passed(checks),
    )
}

/// The mission at every rotor tier, which takes minutes to fly.
fn tier_mission_table() -> Result<Table, String> {
    tabulate(
        tier_mission_study(),
        tier_mission::markdown,
        tier_mission::passed,
    )
}

/// Both fixed-wing aircraft on their routes.
fn wing_routes_table() -> Result<Table, String> {
    tabulate(
        wing_routes_study(),
        wing_routes::markdown,
        wing_routes::passed,
    )
}

/// The geometric controller's figure-eight and recovery.
fn geometric_control_table() -> Result<Table, String> {
    tabulate(
        geometric_control_study(),
        geometric_control::markdown,
        geometric_control::passed,
    )
}

/// The Skywalker X8 against its papers.
fn skywalker_table() -> Result<Table, String> {
    tabulate(
        skywalker_study(),
        skywalker_x8::markdown,
        skywalker_x8::passed,
    )
}

/// The turbulence beside the published spectra.
fn turbulence_table() -> Result<Table, String> {
    tabulate(
        turbulence_study(),
        |rows| turbulence::markdown(rows),
        |rows| turbulence::passed(rows),
    )
}

/// Textbook scenes of bodies in contact and on joints.
fn contact_table() -> Result<Table, String> {
    tabulate(contact_study(), contact::markdown, contact::passed)
}

/// The noise that the Allan deviation shows beside the noise configured.
fn inertial_table() -> Result<Table, String> {
    tabulate(
        inertial_study(),
        inertial_sensors::markdown,
        inertial_sensors::passed,
    )
}

/// A rotor whose induced flow is a state, beside the quasi-steady solve.
fn dynamic_inflow_table() -> Result<Table, String> {
    tabulate(
        dynamic_inflow_study(),
        dynamic_inflow::markdown,
        dynamic_inflow::passed,
    )
}

/// Runs `study`. The integrator study compares two methods and has nothing to fail.
fn tabulated(study: Study) -> Result<Table, String> {
    match study {
        Study::Integrators => tabulate(
            integrator_study(),
            |rows| integrators::markdown(rows),
            |_| true,
        ),
        Study::Determinism => determinism_table(),
        Study::Atmosphere => tabulate(
            atmosphere_study(),
            |rows| atmosphere::markdown(rows),
            |rows| atmosphere::passed(rows),
        ),
        Study::Analytic => analytic_table(),
        Study::Motor => tabulate(
            motor_study(),
            |checks| motor::markdown(checks),
            |checks| motor::passed(checks),
        ),
        Study::Battery => tabulate(
            battery_study(),
            |checks| battery::markdown(checks),
            |checks| battery::passed(checks),
        ),
        Study::Propeller => tabulate(propeller_study(), propeller::markdown, propeller::passed),
        Study::RotorDrag => tabulate(rotor_drag_study(), rotor_drag::markdown, rotor_drag::passed),
        Study::DynamicInflow => dynamic_inflow_table(),
        Study::RotorTiers => tabulate(
            rotor_tiers_study(),
            rotor_tiers::markdown,
            rotor_tiers::passed,
        ),
        Study::BodyAero => tabulate(body_aero_study(), body_aero::markdown, body_aero::passed),
        Study::FlightControl => tabulate(
            flight_control_study(),
            flight_control::markdown,
            flight_control::passed,
        ),
        Study::GeometricControl => geometric_control_table(),
        Study::WingRoutes => wing_routes_table(),
        Study::SkywalkerX8 => skywalker_table(),
        Study::Aerosonde => tabulate(aerosonde_study(), aerosonde::markdown, aerosonde::passed),
        Study::Turbulence => turbulence_table(),
        Study::InertialSensors => inertial_table(),
        Study::Contact => contact_table(),
        Study::TierMission => tier_mission_table(),
        Study::Multirotor => tabulate(multirotor_study(), multirotor::markdown, multirotor::passed),
    }
}

/// `mjk validate <study>` or `--suite <suite>`: prints the study's table.
///
/// # Errors
///
/// A failure if the study could not run or its table could not be written.
pub fn one(study: Study) -> Result<Exit, Failure> {
    let table = table(study)?;
    files::write(STDIO, &table.markdown)?;
    if table.passed {
        return Ok(Exit::Success);
    }
    eprintln!("error: the {} study failed", study.name());
    Ok(Exit::Failed)
}

/// `mjk validate [--out <dir>]`: runs every study but the slow ones and writes each table into
/// `out`, listing the files written, and then names the studies it left out.
///
/// # Errors
///
/// A failure if a study could not run or a table could not be written.
pub fn all(out: &str) -> Result<Exit, Failure> {
    let dir = Path::new(out);
    files::create_dir(dir)?;
    let mut failed = Vec::new();
    for study in Study::ALL.into_iter().filter(|study| !study.is_slow()) {
        let table = table(study)?;
        let path = dir.join(study.file());
        files::write(&path.to_string_lossy(), &table.markdown)?;
        let verdict = if table.passed { "pass" } else { "FAIL" };
        println!("{verdict}  {:<12} {}", study.name(), path.display());
        if !table.passed {
            failed.push(study.name());
        }
    }
    for study in Study::ALL.into_iter().filter(|study| study.is_slow()) {
        let name = study.name();
        eprintln!("note: {name} takes minutes and was not run; run it with `mjk validate {name}`");
    }
    if failed.is_empty() {
        return Ok(Exit::Success);
    }
    eprintln!("error: failed: {}", failed.join(", "));
    Ok(Exit::Failed)
}

/// `mjk validate integrators --timing`: the wall-clock time per step of each method. Unlike the
/// study, the numbers depend on the machine and vary between runs; build with `--release` for
/// meaningful values.
///
/// # Errors
///
/// A failure if the study's body is not physical, which tests rule out.
pub fn timing() -> Result<Exit, Failure> {
    let (dt_s, steps) = TIMING_RUN;
    println!("Wall-clock time per step, h = {dt_s} s over {steps} steps (machine dependent):");
    for method in Method::ALL {
        let start = Instant::now();
        let result = black_box(method.advance(black_box(dt_s), black_box(steps)));
        let elapsed_ns = start.elapsed().as_secs_f64() * 1e9;
        result.map_err(|error| {
            Failure::simulation(format!(
                "the integrator study body is not physical: {error}"
            ))
        })?;
        let per_step = elapsed_ns / f64::from(steps);
        println!("  {:<24} {per_step:>8.0} ns", method.name());
    }
    Ok(Exit::Success)
}
