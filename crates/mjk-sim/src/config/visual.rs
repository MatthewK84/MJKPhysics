//! How an airframe looks, where its physics doesn't say
//! ([#36](https://github.com/MatthewK84/MJKPhysics/issues/36)).
//!
//! Rotors, propellers and blades are drawn from the tables that fly them. `[visual]` adds only
//! what no model needs: the sizes of the body, arms, motors, battery and landing gear, and what
//! the frame is made of. Every field is optional; [`crate::drawing`] says what stands in for one
//! that is left out. Nothing here changes a flight.

use std::collections::BTreeMap;

use mjk_core::{EngineError, FieldPath};
use mjk_math::{Body, Vec3};
use serde::{Deserialize, Serialize};

use super::fuselage::{Fuselage, FuselageConfig};
use super::parameter::{Parameter, Resolver};
use super::rotors::{optional, positive};
use super::units::quantities::LENGTH_M;

/// What the body and arms are made of.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum FrameMaterial {
    /// Carbon fiber: two plates joined by round tubes.
    CarbonFiber,
    /// Anodized aluminum.
    Aluminum,
    /// A circuit board that is the frame.
    CircuitBoard,
    /// Expanded polypropylene.
    Foam,
    /// Molded plastic.
    #[default]
    Plastic,
    /// Fiberglass or another laminate, painted.
    Composite,
}

impl FrameMaterial {
    /// As written in a file.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::CarbonFiber => "carbon-fiber",
            Self::Aluminum => "aluminum",
            Self::CircuitBoard => "circuit-board",
            Self::Foam => "foam",
            Self::Plastic => "plastic",
            Self::Composite => "composite",
        }
    }
}

/// What the vehicle stands on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum LandingGear {
    /// A foot under each motor.
    Feet,
    /// Two rails along the body, each on a leg.
    Skids,
}

impl LandingGear {
    /// As written in a file.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Feet => "feet",
            Self::Skids => "skids",
        }
    }
}

/// A box with its sides along the body axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cuboid {
    /// Its center, body axes, m.
    pub center_m: Vec3<Body>,
    /// Its size along each axis, m.
    pub size_m: [f64; 3],
}

/// How the airframe looks, as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct VisualConfig {
    /// Size of the central body, along each body axis.
    pub body_size: Option<Parameter<[f64; 3]>>,
    /// The body's center, from the airframe's reference point; there if left out.
    pub body_position: Option<Parameter<[f64; 3]>>,
    /// Width of the arms.
    pub arm_width: Option<Parameter<f64>>,
    /// What the body and arms are made of.
    pub frame_material: Option<FrameMaterial>,
    /// Color of the body, `#rrggbb`.
    pub color: Option<String>,
    /// Diameter of each motor.
    pub motor_diameter: Option<Parameter<f64>>,
    /// Height of each motor, along the rotor's axis.
    pub motor_height: Option<Parameter<f64>>,
    /// Size of the battery, along each body axis.
    pub battery_size: Option<Parameter<[f64; 3]>>,
    /// The battery's center, from the airframe's reference point.
    pub battery_position: Option<Parameter<[f64; 3]>>,
    /// What the vehicle stands on.
    pub landing_gear: Option<LandingGear>,
    /// From the underside of the body to the ground.
    pub landing_gear_height: Option<Parameter<f64>>,
    /// The fuselages, pods and booms of an aircraft with wings, by key.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub fuselages: BTreeMap<String, FuselageConfig>,
    /// A glTF model of everything that does not turn: the name of a `.glb` file in
    /// `airframes/models/`.
    pub model: Option<String>,
}

/// How the airframe looks, in SI units.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Visual {
    /// Size of the central body, m.
    pub body_size_m: Option<[f64; 3]>,
    /// The body's center, from the reference point, body axes, m.
    pub body_position_m: Option<Vec3<Body>>,
    /// Width of the arms, m.
    pub arm_width_m: Option<f64>,
    /// What the body and arms are made of.
    pub frame_material: Option<FrameMaterial>,
    /// Color, `#rrggbb`.
    pub color: Option<String>,
    /// Diameter of each motor, m.
    pub motor_diameter_m: Option<f64>,
    /// Height of each motor, m.
    pub motor_height_m: Option<f64>,
    /// The battery, from the reference point.
    pub battery: Option<Cuboid>,
    /// What the vehicle stands on, and how far the ground is below the body, m.
    pub landing_gear: Option<(LandingGear, f64)>,
    /// The fuselages, from the reference point, by key.
    pub fuselages: BTreeMap<String, Fuselage>,
    /// The file name of a glTF model that is drawn instead of all of the above.
    pub model: Option<String>,
}

impl VisualConfig {
    /// The looks in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for a bad parameter, a size that is not positive, a color that is
    /// not `#` and six hexadecimal digits, a model that is not the plain name of a `.glb` file, or
    /// half of a pair: a battery or landing gear needs both of its fields.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Visual, EngineError> {
        if let Some(color) = self.color.as_ref().filter(|color| !is_color(color)) {
            let reason = format!("a color is # and six hexadecimal digits; found \"{color}\"");
            return Err(resolver.error(path.key("color"), reason));
        }
        if let Some(model) = self.model.as_ref().filter(|model| !is_model(model)) {
            let reason = format!(
                "a model is the name of a .glb file in airframes/models, of letters, digits, `-`, \
                 `_` and `.`; found \"{model}\""
            );
            return Err(resolver.error(path.key("model"), reason));
        }
        let mut length = |field: &str, parameter: Option<&Parameter<f64>>| {
            optional(resolver, path, field, parameter, LENGTH_M)
        };
        let arm_width_m = length("arm_width", self.arm_width.as_ref())?;
        let motor_diameter_m = length("motor_diameter", self.motor_diameter.as_ref())?;
        let motor_height_m = length("motor_height", self.motor_height.as_ref())?;
        let body = self.body_size.as_ref();
        Ok(Visual {
            body_size_m: body
                .map(|size| box_size(resolver, path, "body_size", size))
                .transpose()?,
            body_position_m: self
                .body_position
                .as_ref()
                .map(|point| resolver.si(&path.key("body_position"), point, LENGTH_M))
                .transpose()?
                .map(Vec3::from_array),
            arm_width_m,
            frame_material: self.frame_material,
            color: self.color.clone(),
            motor_diameter_m,
            motor_height_m,
            battery: self.battery(resolver, path)?,
            landing_gear: self.gear(resolver, path)?,
            fuselages: self.bodies(resolver, path)?,
            model: self.model.clone(),
        })
    }

    fn battery(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Option<Cuboid>, EngineError> {
        match (&self.battery_position, &self.battery_size) {
            (None, None) => Ok(None),
            (Some(position), Some(size)) => {
                let center = resolver.si(&path.key("battery_position"), position, LENGTH_M)?;
                let size_m = box_size(resolver, path, "battery_size", size)?;
                Ok(Some(Cuboid {
                    center_m: Vec3::from_array(center),
                    size_m,
                }))
            }
            (Some(_), None) => Err(half(resolver, path, "battery_position", "battery_size")),
            (None, Some(_)) => Err(half(resolver, path, "battery_size", "battery_position")),
        }
    }

    fn bodies(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<BTreeMap<String, Fuselage>, EngineError> {
        let at = path.key("fuselages");
        self.fuselages
            .iter()
            .map(|(key, own)| Ok((key.clone(), own.resolve(resolver, &at.key(key))?)))
            .collect()
    }

    fn gear(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Option<(LandingGear, f64)>, EngineError> {
        const HEIGHT: &str = "landing_gear_height";
        match (self.landing_gear, &self.landing_gear_height) {
            (None, None) => Ok(None),
            (Some(gear), Some(height)) => {
                let height_m = positive(resolver, path, HEIGHT, height, LENGTH_M)?;
                Ok(Some((gear, height_m)))
            }
            (Some(_), None) => Err(half(resolver, path, "landing_gear", HEIGHT)),
            (None, Some(_)) => Err(half(resolver, path, HEIGHT, "landing_gear")),
        }
    }
}

/// The error for a `field` given without the `other` it needs.
fn half(resolver: &Resolver<'_>, path: &FieldPath, field: &str, other: &str) -> EngineError {
    resolver.error(path.key(field), format!("needs `{other}` too"))
}

/// A box's size in meters, every side positive.
fn box_size(
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
    field: &str,
    size: &Parameter<[f64; 3]>,
) -> Result<[f64; 3], EngineError> {
    let at = path.key(field);
    let size_m = resolver.si(&at, size, LENGTH_M)?;
    match size_m.iter().position(|side| *side <= 0.0) {
        Some(axis) => Err(resolver.error(at.key("value").index(axis), "must be positive")),
        None => Ok(size_m),
    }
}

fn is_color(text: &str) -> bool {
    text.strip_prefix('#')
        .is_some_and(|digits| digits.len() == 6 && digits.bytes().all(|b| b.is_ascii_hexdigit()))
}

/// True for a plain file name, which cannot lead to another folder or another site.
fn is_model(text: &str) -> bool {
    text.strip_suffix(".glb").is_some_and(|stem| {
        !stem.is_empty()
            && !stem.starts_with('.')
            && stem
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b"-_.".contains(&b))
    })
}
