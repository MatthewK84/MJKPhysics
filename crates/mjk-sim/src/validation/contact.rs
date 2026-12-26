//! The contact study of [#61](https://github.com/MatthewK84/MJKPhysics/issues/61): textbook scenes
//! with a known outcome, through the contact solver, the joints and the integrator the aircraft
//! use, at 1 kHz.
//!
//! A tolerance here is not ten times an estimate but the bound itself: what a step of 1 ms, or the
//! change at which the solver stops looking, can at most make of the outcome.

pub mod falling;
pub mod scene;
pub mod swinging;

use std::fmt;

use mjk_contact::{Material, SceneError, ShapeError};
use mjk_dynamics::mass::MassError;

use self::swinging::BALLS;
use super::check::{self, Check};

/// The physics step, s.
pub const STEP_S: f64 = 1e-3;

/// Steps in a second.
pub const STEPS_IN_1_S: u32 = 1000;

/// Why the study could not run. None of these happen with its fixed scenes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ContactStudyError {
    /// A shape is not usable.
    Shape(ShapeError),
    /// A body's mass is not usable.
    Mass(MassError),
    /// A scene has no room.
    Scene(SceneError),
}

impl fmt::Display for ContactStudyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Shape(error) => write!(f, "a shape is not usable: {error}"),
            Self::Mass(error) => write!(f, "a body's mass is not usable: {error}"),
            Self::Scene(error) => write!(f, "a scene has no room: {error}"),
        }
    }
}

impl std::error::Error for ContactStudyError {}

impl From<ShapeError> for ContactStudyError {
    fn from(error: ShapeError) -> Self {
        Self::Shape(error)
    }
}

impl From<SceneError> for ContactStudyError {
    fn from(error: SceneError) -> Self {
        Self::Scene(error)
    }
}

/// A surface without a spring.
const fn surface(friction: f64, restitution: f64) -> Material {
    Material {
        friction,
        restitution,
        spring: None,
    }
}

/// Where an outcome that is false below and true above changes, between `low` and `high`: the
/// middle after 24 halvings.
///
/// # Errors
///
/// What `outcome` returns.
fn turning_point<E>(
    [mut low, mut high]: [f64; 2],
    outcome: impl Fn(f64) -> Result<bool, E>,
) -> Result<f64, E> {
    for _ in 0..24 {
        let middle = 0.5 * (low + high);
        if outcome(middle)? {
            high = middle;
        } else {
            low = middle;
        }
    }
    Ok(0.5 * (low + high))
}

/// The study's results.
#[derive(Clone, Debug, PartialEq)]
pub struct ContactStudy {
    /// Every check.
    pub checks: Vec<Check>,
    /// Newton's cradle with its balls touching: their speeds once the first has struck, over its own.
    /// Really the last would leave with all of it.
    pub touching: [f64; BALLS],
}

/// Runs the scenes.
///
/// # Errors
///
/// Only if a scene could not be made, which tests rule out.
pub fn contact_study() -> Result<ContactStudy, ContactStudyError> {
    let mut checks = falling::bounces()?;
    checks.extend(falling::incline()?);
    checks.extend(falling::tower()?);
    checks.push(falling::overhang()?);
    checks.extend(swinging::pendulums()?);
    checks.extend(swinging::double_pendulum()?);
    let (cradle, touching) = swinging::cradle()?;
    checks.extend(cradle);
    Ok(ContactStudy { checks, touching })
}

/// True if every check passed.
#[must_use]
pub fn passed(study: &ContactStudy) -> bool {
    study.checks.iter().all(Check::passed)
}

/// The study as Markdown: the checks, and the cradle's known fault.
#[must_use]
pub fn markdown(study: &ContactStudy) -> String {
    let speeds = study
        .touching
        .map(|speed| format!(" {speed:.3} |"))
        .concat();
    format!(
        "{}\n**A known fault.** Newton's cradle with its balls touching, after the first has struck at the \
         speed v:\n\n\
         | Speed over v | Ball 1 | Ball 2 | Ball 3 | Ball 4 | Ball 5 |\n\
         |---|---:|---:|---:|---:|---:|\n\
         | Real steel balls | 0 | 0 | 0 | 0 | 1 |\n\
         | Simulated |{speeds}\n",
        check::markdown(&study.checks)
    )
}
