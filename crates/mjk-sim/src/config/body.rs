//! Body drag, controller gains and visual hints
//! ([#18](https://github.com/MatthewK84/MJKPhysics/issues/18)).
//!
//! The format stores these and checks their units. Body drag, with its center of pressure, is
//! read by the body aerodynamics ([#24](https://github.com/MatthewK84/MJKPhysics/issues/24),
//! [`crate::vehicle`]). The cascaded controller's gains are checked by name and unit here and
//! flown by [`crate::flight::vehicle`] ([#26](https://github.com/MatthewK84/MJKPhysics/issues/26));
//! other controllers' gains wait for them ([#27](https://github.com/MatthewK84/MJKPhysics/issues/27)),
//! and visual hints for the renderer (M3).

use std::collections::BTreeMap;

use mjk_control::multirotor::{GAIN_NAMES, GEOMETRIC_GAIN_NAMES, GainKind};
use mjk_core::{EngineError, FieldPath};
use mjk_math::{Body, Vec3};
use serde::{Deserialize, Serialize};

use super::parameter::{Parameter, Resolver};
use super::rotors::optional;
use super::units::Quantity;
use super::units::quantities::{
    ANGLE_RAD, ANGULAR_RATE_RAD_S, AREA_M2, LENGTH_M, PURE, RATE_PER_S, RATE_PER_S2, SPEED_M_S,
};

/// Body drag as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct DragConfig {
    /// Drag area, drag coefficient times reference area, along each body axis.
    pub area: Parameter<[f64; 3]>,
    /// Where the drag acts, from the airframe's reference point, body axes. Left out, it acts at
    /// the center of mass.
    pub center_of_pressure: Option<Parameter<[f64; 3]>>,
}

/// Body drag, in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyDrag {
    /// Drag area along each body axis, m².
    pub area_m2: [f64; 3],
    /// Where the drag acts, from the reference point, body axes, m; `None` for the center of
    /// mass.
    pub center_of_pressure_m: Option<Vec3<Body>>,
}

impl DragConfig {
    /// The drag in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for a bad parameter or a negative area.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<BodyDrag, EngineError> {
        let at = path.key("area");
        let area_m2 = resolver.si(&at, &self.area, AREA_M2)?;
        if let Some(axis) = area_m2.iter().position(|area| *area < 0.0) {
            let reason = "must not be negative";
            return Err(resolver.error(at.key("value").index(axis), reason));
        }
        let center_of_pressure_m = self
            .center_of_pressure
            .as_ref()
            .map(|point| resolver.si(&path.key("center_of_pressure"), point, LENGTH_M))
            .transpose()?
            .map(Vec3::from_array);
        Ok(BodyDrag {
            area_m2,
            center_of_pressure_m,
        })
    }
}

/// The flight controller as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ControllerConfig {
    /// Which controller, such as `"cascaded-pid"`.
    pub kind: String,
    /// Its gains by name, each in its own unit.
    #[serde(default)]
    pub gains: BTreeMap<String, Parameter<f64>>,
}

/// The flight controller, gains in SI units.
#[derive(Clone, Debug, PartialEq)]
pub struct Controller {
    /// Which controller.
    pub kind: String,
    /// Its gains by name, SI.
    pub gains: BTreeMap<String, f64>,
}

impl ControllerConfig {
    /// The controller with its gains in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for an empty kind or a gain with a bad unit or value.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Controller, EngineError> {
        if self.kind.trim().is_empty() {
            return Err(resolver.error(path.key("kind"), "must not be empty"));
        }
        let gains_path = path.key("gains");
        let known = known_gains(&self.kind);
        let gains = self
            .gains
            .iter()
            .map(|(name, gain)| {
                let at = gains_path.key(name);
                let Some((controller, names)) = known else {
                    return Ok((name.clone(), resolver.any(&at, gain)?));
                };
                let found = names.iter().find(|(listed, _)| listed == name);
                let Some(&(_, kind)) = found else {
                    let listed: Vec<&str> = names.iter().map(|(listed, _)| *listed).collect();
                    let reason = format!(
                        "is not a gain of the {controller} controller; it has {}",
                        listed.join(", ")
                    );
                    return Err(resolver.error(at, reason));
                };
                let value = resolver.si(&at, gain, gain_quantity(kind))?;
                if value < 0.0 {
                    return Err(resolver.error(at.key("value"), "must not be negative"));
                }
                Ok((name.clone(), value))
            })
            .collect::<Result<BTreeMap<String, f64>, EngineError>>()?;
        Ok(Controller {
            kind: self.kind.clone(),
            gains,
        })
    }
}

/// The kind of the cascaded multirotor controller
/// ([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)), whose gain names and units are
/// checked when the file is read.
pub const CASCADED_PID: &str = "cascaded-pid";

/// The kind of the geometric multirotor controller
/// ([#27](https://github.com/MatthewK84/MJKPhysics/issues/27)), whose gain names and units are
/// checked when the file is read.
pub const GEOMETRIC_SE3: &str = "geometric-se3";

/// A controller's gain table: its name in messages, and its gains' names and kinds.
type GainTable = (&'static str, &'static [(&'static str, GainKind)]);

/// The gain table of the controller of `kind`, for the kinds whose gains are checked.
fn known_gains(kind: &str) -> Option<GainTable> {
    match kind {
        CASCADED_PID => Some(("cascaded", &GAIN_NAMES)),
        GEOMETRIC_SE3 => Some(("geometric", &GEOMETRIC_GAIN_NAMES)),
        _ => None,
    }
}

/// The quantity a gain of `kind` is.
const fn gain_quantity(kind: GainKind) -> Quantity {
    match kind {
        GainKind::PerSecond | GainKind::Frequency => RATE_PER_S,
        GainKind::PerSecondSquared => RATE_PER_S2,
        GainKind::Pure => PURE,
        GainKind::Angle => ANGLE_RAD,
        GainKind::AngularRate => ANGULAR_RATE_RAD_S,
        GainKind::Speed => SPEED_M_S,
    }
}

/// Hints for drawing the airframe, as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct VisualConfig {
    /// Size of the central body, along each body axis.
    pub body_size: Option<Parameter<[f64; 3]>>,
    /// Width of the arms.
    pub arm_width: Option<Parameter<f64>>,
    /// Color of the body, `#rrggbb`.
    pub color: Option<String>,
}

/// Hints for drawing the airframe, in SI units.
#[derive(Clone, Debug, PartialEq)]
pub struct Visual {
    /// Size of the central body, m.
    pub body_size_m: Option<[f64; 3]>,
    /// Width of the arms, m.
    pub arm_width_m: Option<f64>,
    /// Color, `#rrggbb`.
    pub color: Option<String>,
}

impl VisualConfig {
    /// The hints in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for a bad parameter, a size that is not positive, or a color
    /// that is not `#` and six hexadecimal digits.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Visual, EngineError> {
        let body_size_m = self
            .body_size
            .as_ref()
            .map(|size| resolver.si(&path.key("body_size"), size, LENGTH_M))
            .transpose()?;
        if let Some(axis) = body_size_m.and_then(|size| size.iter().position(|x| *x <= 0.0)) {
            let at = path.key("body_size").key("value").index(axis);
            return Err(resolver.error(at, "must be positive"));
        }
        let arm_width_m = optional(
            resolver,
            path,
            "arm_width",
            self.arm_width.as_ref(),
            LENGTH_M,
        )?;
        if let Some(color) = self.color.as_ref().filter(|color| !is_color(color)) {
            let reason = format!("a color is # and six hexadecimal digits; found \"{color}\"");
            return Err(resolver.error(path.key("color"), reason));
        }
        Ok(Visual {
            body_size_m,
            arm_width_m,
            color: self.color.clone(),
        })
    }
}

fn is_color(text: &str) -> bool {
    text.strip_prefix('#')
        .is_some_and(|digits| digits.len() == 6 && digits.bytes().all(|b| b.is_ascii_hexdigit()))
}
