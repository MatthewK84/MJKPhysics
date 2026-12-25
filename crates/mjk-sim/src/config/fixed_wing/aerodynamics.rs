//! The aerodynamic coefficients of a fixed-wing airframe
//! ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)).
//!
//! Derivatives are per angle, so a file gives them per radian or per degree as its source does.
//! The nondimensional rates count as angles. A term the source does not have is left out, and is
//! zero.

use mjk_aero::fixed_wing::{Coefficients, DragTerms, ForceAxes, Lateral, Longitudinal, Stall};
use mjk_core::{EngineError, FieldPath};
use serde::{Deserialize, Serialize};

use crate::config::parameter::{Parameter, Resolver};
use crate::config::rotors::positive;
use crate::config::units::Quantity;
use crate::config::units::quantities::{ANGLE_RAD, PER_ANGLE, PER_ANGLE_SQUARED, PURE};

/// A term that a source may not have.
type Term = Option<Parameter<f64>>;

/// Lift or pitching moment as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct LongitudinalConfig {
    /// At zero angle of attack.
    pub zero: Parameter<f64>,
    /// Per angle of attack.
    pub alpha: Parameter<f64>,
    /// Per nondimensional pitch rate.
    pub pitch_rate: Term,
    /// Per elevator deflection.
    pub elevator: Parameter<f64>,
}

/// Side force, rolling moment or yawing moment as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct LateralConfig {
    /// Without sideslip.
    pub zero: Term,
    /// Per sideslip.
    pub beta: Parameter<f64>,
    /// Per nondimensional roll rate.
    pub roll_rate: Term,
    /// Per nondimensional yaw rate.
    pub yaw_rate: Term,
    /// Per aileron deflection.
    pub aileron: Term,
    /// Per rudder deflection.
    pub rudder: Term,
}

/// Drag as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct DragTermsConfig {
    /// Always there.
    pub zero: Parameter<f64>,
    /// Per angle of attack.
    pub alpha: Term,
    /// Per angle of attack squared.
    pub alpha_squared: Term,
    /// Per sideslip.
    pub beta: Term,
    /// Per sideslip squared.
    pub beta_squared: Term,
    /// Per nondimensional pitch rate.
    pub pitch_rate: Term,
    /// Per elevator deflection.
    pub elevator: Term,
    /// Per elevator deflection squared.
    pub elevator_squared: Term,
    /// Per lift coefficient.
    pub lift: Term,
    /// Per lift coefficient squared.
    pub lift_squared: Term,
    /// Per thrust coefficient of the propeller.
    pub thrust: Term,
    /// Oswald's efficiency of the induced drag.
    pub oswald_efficiency: Term,
}

/// The stall as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct StallConfig {
    /// The angle of attack at the middle of the change from linear lift to a flat plate's.
    pub angle: Parameter<f64>,
    /// How sharp the change is, per angle.
    pub sharpness: Parameter<f64>,
}

/// The `[fixed_wing.aerodynamics]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct AerodynamicsConfig {
    /// The axes of lift, drag and side force: `stability` or `wind`.
    pub force_axes: String,
    /// Lift.
    pub lift: LongitudinalConfig,
    /// Drag.
    pub drag: DragTermsConfig,
    /// Side force.
    pub side_force: LateralConfig,
    /// Rolling moment.
    pub roll: LateralConfig,
    /// Pitching moment.
    pub pitch: LongitudinalConfig,
    /// Yawing moment.
    pub yaw: LateralConfig,
    /// The stall.
    pub stall: Option<StallConfig>,
}

/// The term `field` below `path`, or zero if the source has none.
fn term(
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
    field: &str,
    parameter: &Term,
    quantity: Quantity,
) -> Result<f64, EngineError> {
    parameter.as_ref().map_or(Ok(0.0), |parameter| {
        resolver.si(&path.key(field), parameter, quantity)
    })
}

impl LongitudinalConfig {
    fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Longitudinal, EngineError> {
        Ok(Longitudinal {
            zero: resolver.si(&path.key("zero"), &self.zero, PURE)?,
            alpha: resolver.si(&path.key("alpha"), &self.alpha, PER_ANGLE)?,
            pitch_rate: term(resolver, path, "pitch_rate", &self.pitch_rate, PER_ANGLE)?,
            elevator: resolver.si(&path.key("elevator"), &self.elevator, PER_ANGLE)?,
        })
    }
}

impl LateralConfig {
    fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Lateral, EngineError> {
        Ok(Lateral {
            zero: term(resolver, path, "zero", &self.zero, PURE)?,
            beta: resolver.si(&path.key("beta"), &self.beta, PER_ANGLE)?,
            roll_rate: term(resolver, path, "roll_rate", &self.roll_rate, PER_ANGLE)?,
            yaw_rate: term(resolver, path, "yaw_rate", &self.yaw_rate, PER_ANGLE)?,
            aileron: term(resolver, path, "aileron", &self.aileron, PER_ANGLE)?,
            rudder: term(resolver, path, "rudder", &self.rudder, PER_ANGLE)?,
        })
    }
}

impl DragTermsConfig {
    fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<DragTerms, EngineError> {
        let zero = positive(resolver, path, "zero", &self.zero, PURE)?;
        let mut read = |field: &str, parameter: &Term, quantity: Quantity| {
            term(resolver, path, field, parameter, quantity)
        };
        let mut drag = DragTerms {
            zero,
            alpha: read("alpha", &self.alpha, PER_ANGLE)?,
            alpha_squared: read("alpha_squared", &self.alpha_squared, PER_ANGLE_SQUARED)?,
            beta: read("beta", &self.beta, PER_ANGLE)?,
            beta_squared: read("beta_squared", &self.beta_squared, PER_ANGLE_SQUARED)?,
            pitch_rate: read("pitch_rate", &self.pitch_rate, PER_ANGLE)?,
            elevator: read("elevator", &self.elevator, PER_ANGLE)?,
            elevator_squared: read(
                "elevator_squared",
                &self.elevator_squared,
                PER_ANGLE_SQUARED,
            )?,
            lift: read("lift", &self.lift, PURE)?,
            lift_squared: read("lift_squared", &self.lift_squared, PURE)?,
            thrust: read("thrust", &self.thrust, PURE)?,
            oswald_efficiency: None,
        };
        drag.oswald_efficiency = self
            .oswald_efficiency
            .as_ref()
            .map(|e| positive(resolver, path, "oswald_efficiency", e, PURE))
            .transpose()?;
        Ok(drag)
    }
}

impl StallConfig {
    fn resolve(&self, resolver: &mut Resolver<'_>, path: &FieldPath) -> Result<Stall, EngineError> {
        let angle_rad = positive(resolver, path, "angle", &self.angle, ANGLE_RAD)?;
        if angle_rad >= core::f64::consts::FRAC_PI_2 {
            let reason = "must be below 90 degrees";
            return Err(resolver.error(path.key("angle").key("value"), reason));
        }
        Ok(Stall {
            angle_rad,
            sharpness_per_rad: positive(resolver, path, "sharpness", &self.sharpness, PER_ANGLE)?,
        })
    }
}

impl AerodynamicsConfig {
    /// The coefficients in SI units, with the signs the book's conventions give them.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] naming the field at fault: unknown axes, a bad parameter, or a
    /// control derivative of the wrong sign.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Coefficients, EngineError> {
        let force_axes = ForceAxes::named(&self.force_axes).ok_or_else(|| {
            let reason = format!(
                "unknown axes `{}`; expected {}",
                self.force_axes,
                ForceAxes::ALL.map(ForceAxes::name).join(" or ")
            );
            resolver.error(path.key("force_axes"), reason)
        })?;
        let coefficients = Coefficients {
            force_axes,
            lift: self.lift.resolve(resolver, &path.key("lift"))?,
            drag: self.drag.resolve(resolver, &path.key("drag"))?,
            side_force: self.side_force.resolve(resolver, &path.key("side_force"))?,
            roll: self.roll.resolve(resolver, &path.key("roll"))?,
            pitch: self.pitch.resolve(resolver, &path.key("pitch"))?,
            yaw: self.yaw.resolve(resolver, &path.key("yaw"))?,
            stall: self
                .stall
                .as_ref()
                .map(|stall| stall.resolve(resolver, &path.key("stall")))
                .transpose()?,
        };
        check_signs(resolver, path, &coefficients)?;
        Ok(coefficients)
    }
}

/// The signs that follow from the conventions: lift grows with the angle of attack, and each
/// control turns the aircraft the way its positive deflection is defined to.
fn check_signs(
    resolver: &Resolver<'_>,
    path: &FieldPath,
    coefficients: &Coefficients,
) -> Result<(), EngineError> {
    let rules = [
        (
            coefficients.lift.alpha > 0.0,
            ("lift", "alpha"),
            "must be positive: lift grows with the angle of attack",
        ),
        (
            coefficients.pitch.elevator < 0.0,
            ("pitch", "elevator"),
            "must be negative: an elevator deflected down pitches the nose down",
        ),
        (
            coefficients.roll.aileron > 0.0,
            ("roll", "aileron"),
            "must be positive: a positive aileron rolls the right wing down",
        ),
        (
            coefficients.yaw.rudder <= 0.0,
            ("yaw", "rudder"),
            "must not be positive: a rudder deflected left turns the nose left",
        ),
    ];
    let broken = rules.into_iter().find(|(holds, _, _)| !holds);
    broken.map_or(Ok(()), |(_, (table, field), reason)| {
        Err(resolver.error(path.key(table).key(field), reason))
    })
}
