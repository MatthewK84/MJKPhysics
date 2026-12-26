//! The `[collision]` table of an airframe ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)):
//! the shapes that touch the ground, and what they are made of.

use mjk_contact::{Fixture, Material, Shape, ShapeError, Spring};
use mjk_core::{EngineError, FieldPath};
use mjk_math::{EulerAngles, Rotation, Vec3};
use serde::{Deserialize, Serialize};

use super::parameter::{Parameter, Resolver};
use super::units::Quantity;
use super::units::quantities::{ANGLE_RAD, DAMPING_N_S_M, LENGTH_M, PURE, STIFFNESS_N_M};

/// The largest coefficient of friction a file may give.
const MAX_FRICTION: f64 = 5.0;

/// A `[collision]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CollisionConfig {
    /// The coefficient of friction.
    pub friction: Parameter<f64>,
    /// The share of the speed at which it is hit that it gives back.
    pub restitution: Parameter<f64>,
    /// The shapes.
    pub parts: Vec<CollisionPartConfig>,
}

/// The kinds of collision shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum CollisionKind {
    /// A ball; needs `radius`.
    Sphere,
    /// A round bar along the part's z axis with half a ball on each end; needs `radius` and
    /// `length`, which is the bar's without its ends.
    Capsule,
    /// A box; needs `size`.
    Box,
}

impl CollisionKind {
    /// As written in a file.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Sphere => "sphere",
            Self::Capsule => "capsule",
            Self::Box => "box",
        }
    }

    /// The measures it needs.
    const fn needs(self) -> &'static [&'static str] {
        match self {
            Self::Sphere => &["radius"],
            Self::Capsule => &["radius", "length"],
            Self::Box => &["size"],
        }
    }
}

/// One shape as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CollisionPartConfig {
    /// What it is, such as `"left skid"`.
    pub name: String,
    /// Its shape.
    pub shape: CollisionKind,
    /// Its center from the airframe's reference point, body axes.
    pub position: Parameter<[f64; 3]>,
    /// Roll, pitch and yaw of the part's axes from body axes; none means aligned.
    pub orientation: Option<Parameter<[f64; 3]>>,
    /// Radius of a sphere or capsule.
    pub radius: Option<Parameter<f64>>,
    /// Length of a capsule between the centers of its ends.
    pub length: Option<Parameter<f64>>,
    /// Edge lengths of a box, along the part's axes.
    pub size: Option<Parameter<[f64; 3]>>,
    /// How stiff it is where something touches it, such as a landing leg; hard if absent.
    pub stiffness: Option<Parameter<f64>>,
    /// How it is damped there. Needs `stiffness`, and is needed by it.
    pub damping: Option<Parameter<f64>>,
}

/// One shape of an airframe.
#[derive(Clone, Debug, PartialEq)]
pub struct CollisionPart {
    /// What it is.
    pub name: String,
    /// The shape and its place, from the airframe's reference point, m.
    pub fixture: Fixture,
    /// How it gives way at each point where something touches it; none if it is hard.
    pub spring: Option<Spring>,
}

/// What of an airframe touches the ground.
#[derive(Clone, Debug, PartialEq)]
pub struct Collision {
    /// What it is made of.
    pub material: Material,
    /// The shapes.
    pub parts: Vec<CollisionPart>,
}

impl CollisionConfig {
    /// The shapes in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] naming the field at fault: no parts, a measure that a shape lacks or
    /// does not have, or a value that is not possible.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Collision, EngineError> {
        if self.parts.is_empty() {
            return Err(resolver.error(path.key("parts"), "needs at least one part"));
        }
        let friction_path = path.key("friction");
        let friction = resolver.si(&friction_path, &self.friction, PURE)?;
        within(resolver, &friction_path, friction, MAX_FRICTION)?;
        let restitution_path = path.key("restitution");
        let restitution = resolver.si(&restitution_path, &self.restitution, PURE)?;
        within(resolver, &restitution_path, restitution, 1.0)?;
        let parts = self
            .parts
            .iter()
            .enumerate()
            .map(|(index, part)| part.resolve(resolver, &path.key("parts").index(index)))
            .collect::<Result<_, _>>()?;
        Ok(Collision {
            material: Material {
                friction,
                restitution,
                spring: None,
            },
            parts,
        })
    }
}

/// Refuses a `value` that is not from 0 to `most`.
fn within(
    resolver: &Resolver<'_>,
    path: &FieldPath,
    value: f64,
    most: f64,
) -> Result<(), EngineError> {
    if (0.0..=most).contains(&value) {
        return Ok(());
    }
    let reason = format!("must be from 0 to {most}; found {value}");
    Err(resolver.error(path.key("value"), reason))
}

impl CollisionPartConfig {
    fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<CollisionPart, EngineError> {
        if self.name.trim().is_empty() {
            return Err(resolver.error(path.key("name"), "must not be empty"));
        }
        self.check_measures(resolver, path)?;
        let position_m = resolver.si(&path.key("position"), &self.position, LENGTH_M)?;
        let q_bp = match &self.orientation {
            None => Rotation::identity(),
            Some(orientation) => {
                let [roll_rad, pitch_rad, yaw_rad] =
                    resolver.si(&path.key("orientation"), orientation, ANGLE_RAD)?;
                Rotation::from_euler(EulerAngles {
                    yaw_rad,
                    pitch_rad,
                    roll_rad,
                })
            }
        };
        Ok(CollisionPart {
            name: self.name.clone(),
            fixture: Fixture {
                shape: self.shape(resolver, path)?,
                position_m: Vec3::from_array(position_m),
                q_bp,
            },
            spring: self.spring(resolver, path)?,
        })
    }

    fn spring(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Option<Spring>, EngineError> {
        let (stiffness, damping) = match (&self.stiffness, &self.damping) {
            (None, None) => return Ok(None),
            (Some(stiffness), Some(damping)) => (stiffness, damping),
            (Some(_), None) => {
                return Err(resolver.error(path.key("damping"), "missing beside `stiffness`"));
            }
            (None, Some(_)) => {
                return Err(resolver.error(path.key("stiffness"), "missing beside `damping`"));
            }
        };
        let mut positive = |name: &str, given: &Parameter<f64>, quantity: Quantity| {
            let field = path.key(name);
            let value = resolver.si(&field, given, quantity)?;
            if value > 0.0 {
                return Ok(value);
            }
            Err(resolver.error(field.key("value"), "must be positive"))
        };
        Ok(Some(Spring {
            stiffness_n_m: positive("stiffness", stiffness, STIFFNESS_N_M)?,
            damping_n_s_m: positive("damping", damping, DAMPING_N_S_M)?,
        }))
    }

    /// Refuses a measure that is missing or that the shape does not have.
    fn check_measures(&self, resolver: &Resolver<'_>, path: &FieldPath) -> Result<(), EngineError> {
        let given = [
            ("radius", self.radius.is_some()),
            ("length", self.length.is_some()),
            ("size", self.size.is_some()),
        ];
        let needs = self.shape.needs();
        let wrong = given
            .into_iter()
            .find(|(name, present)| *present != needs.contains(name));
        wrong.map_or(Ok(()), |(name, present)| {
            let verb = if present { "has no" } else { "needs a" };
            let reason = format!("a {} {verb} {name}", self.shape.name());
            Err(resolver.error(path.key(name), reason))
        })
    }

    fn shape(&self, resolver: &mut Resolver<'_>, path: &FieldPath) -> Result<Shape, EngineError> {
        let mut length = |name: &str, given: Option<&Parameter<f64>>| {
            let field = path.key(name);
            given.map_or(Ok(0.0), |own| resolver.si(&field, own, LENGTH_M))
        };
        let radius_m = length("radius", self.radius.as_ref())?;
        let length_m = length("length", self.length.as_ref())?;
        let half = |edges: [f64; 3]| edges.map(|edge| 0.5 * edge);
        let half_m = match &self.size {
            None => [0.0; 3],
            Some(size) => half(resolver.si(&path.key("size"), size, LENGTH_M)?),
        };
        let made: Result<Shape, ShapeError> = match self.shape {
            CollisionKind::Sphere => Shape::sphere(radius_m),
            CollisionKind::Capsule => Shape::capsule(0.5 * length_m, radius_m),
            CollisionKind::Box => Shape::cuboid(half_m),
        };
        made.map_err(|error| resolver.error(path.clone(), error.to_string()))
    }
}
