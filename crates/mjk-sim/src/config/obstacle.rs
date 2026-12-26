//! The `[[obstacles]]` of a scenario or route
//! ([#60](https://github.com/MatthewK84/MJKPhysics/issues/60)): buildings, poles, trees and nets, which
//! stand still.

use mjk_contact::{Material, Placed, Shape, ShapeError, distance};
use mjk_core::{EngineError, FieldPath};
use mjk_math::{EulerAngles, Part, Rotation, Vec3, World};
use serde::Deserialize;

/// The most obstacles in a scenario.
pub const MAX_OBSTACLES: usize = 64;

/// How thick a net is, m.
pub const NET_THICKNESS_M: f64 = 0.04;

/// The least distance from an obstacle at which a flight may start, m.
const CLEAR_M: f64 = 0.01;

/// An obstacle as written: one key naming its kind.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum ObstacleConfig {
    /// A box.
    Building {
        /// What to call it.
        name: String,
        /// The middle of its base: north, east, down, m.
        foot_m: [f64; 3],
        /// Its size to the north, to the east and up before it is turned, m.
        size_m: [f64; 3],
        /// How far it is turned, degrees clockwise from above; not at all if absent.
        #[serde(default)]
        yaw_deg: f64,
    },
    /// An upright round bar with round ends.
    Pole {
        /// What to call it.
        name: String,
        /// Its foot: north, east, down, m.
        foot_m: [f64; 3],
        /// Its height, m.
        height_m: f64,
        /// Its radius, m.
        radius_m: f64,
    },
    /// A trunk with a round crown on it.
    Tree {
        /// What to call it.
        name: String,
        /// Its foot: north, east, down, m.
        foot_m: [f64; 3],
        /// Its height with its crown, m.
        height_m: f64,
        /// The radius of its trunk, m.
        trunk_radius_m: f64,
        /// The radius of its crown, m.
        crown_radius_m: f64,
    },
    /// An upright net, stretched tight.
    Net {
        /// What to call it.
        name: String,
        /// The middle of its lower edge: north, east, down, m.
        foot_m: [f64; 3],
        /// Its width, from west to east before it is turned, m.
        width_m: f64,
        /// Its height, m.
        height_m: f64,
        /// How far it is turned, degrees clockwise from above; not at all if absent.
        #[serde(default)]
        yaw_deg: f64,
    },
}

/// What an obstacle is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ObstacleKind {
    /// A box.
    Building,
    /// An upright bar.
    Pole,
    /// A trunk and a crown.
    Tree,
    /// An upright net.
    Net,
}

impl ObstacleKind {
    /// As written in a file.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Building => "building",
            Self::Pole => "pole",
            Self::Tree => "tree",
            Self::Net => "net",
        }
    }

    /// What it is made of: estimates, for want of measurements.
    #[must_use]
    pub const fn material(self) -> Material {
        let (friction, restitution) = match self {
            Self::Building => (0.6, 0.2),
            Self::Pole => (0.4, 0.2),
            Self::Tree => (0.6, 0.05),
            Self::Net => (1.0, 0.0),
        };
        Material {
            friction,
            restitution,
            spring: None,
        }
    }
}

/// A shape of an obstacle, in its place.
#[derive(Clone, Debug, PartialEq)]
pub struct ObstaclePart {
    /// The shape.
    pub shape: Shape,
    /// Its center, m.
    pub position_m: Vec3<World>,
    /// Its axes.
    pub q_wp: Rotation<World, Part>,
}

/// An obstacle, checked.
#[derive(Clone, Debug, PartialEq)]
pub struct Obstacle {
    /// What it is called.
    pub name: String,
    /// What it is.
    pub kind: ObstacleKind,
    /// Its shapes.
    pub parts: Vec<ObstaclePart>,
}

/// The shapes of an obstacle, each with the height of its center above the foot, m.
type Stack = Result<Vec<(Shape, f64)>, ShapeError>;

/// An upright bar with round ends, `height_m` from end to end.
fn bar(height_m: f64, radius_m: f64) -> Result<(Shape, f64), ShapeError> {
    let half_m = 0.5 * height_m;
    Ok((Shape::capsule(half_m - radius_m, radius_m)?, half_m))
}

impl ObstacleConfig {
    /// What it is, its name, its foot and how far it is turned.
    fn placed(&self) -> (ObstacleKind, &str, [f64; 3], f64) {
        match self {
            Self::Building {
                name,
                foot_m,
                yaw_deg,
                ..
            } => (ObstacleKind::Building, name, *foot_m, *yaw_deg),
            Self::Pole { name, foot_m, .. } => (ObstacleKind::Pole, name, *foot_m, 0.0),
            Self::Tree { name, foot_m, .. } => (ObstacleKind::Tree, name, *foot_m, 0.0),
            Self::Net {
                name,
                foot_m,
                yaw_deg,
                ..
            } => (ObstacleKind::Net, name, *foot_m, *yaw_deg),
        }
    }

    fn stack(&self) -> Stack {
        match *self {
            Self::Building { size_m, .. } => {
                let [_, _, up_m] = size_m;
                let shape = Shape::cuboid(size_m.map(|side| 0.5 * side))?;
                Ok(vec![(shape, 0.5 * up_m)])
            }
            Self::Pole {
                height_m, radius_m, ..
            } => Ok(vec![bar(height_m, radius_m)?]),
            Self::Tree {
                height_m,
                trunk_radius_m,
                crown_radius_m,
                ..
            } => {
                let crown = (Shape::sphere(crown_radius_m)?, height_m - crown_radius_m);
                Ok(vec![bar(crown.1, trunk_radius_m)?, crown])
            }
            Self::Net {
                width_m, height_m, ..
            } => {
                let size_m = [NET_THICKNESS_M, width_m, height_m];
                let shape = Shape::cuboid(size_m.map(|side| 0.5 * side))?;
                Ok(vec![(shape, 0.5 * height_m)])
            }
        }
    }

    /// The obstacle, checked.
    fn resolve(&self, document: &str, path: &FieldPath) -> Result<Obstacle, EngineError> {
        let (kind, name, foot_m, yaw_deg) = self.placed();
        let own = path.key(kind.name());
        let refused = |field: Option<&str>, reason: &str| {
            let at = field.map_or_else(|| own.clone(), |field| own.key(field));
            EngineError::config(document, at, reason)
        };
        if name.trim().is_empty() {
            return Err(refused(Some("name"), "must not be empty"));
        }
        let foot = Vec3::<World>::from_array(foot_m);
        if !foot.is_finite() {
            return Err(refused(Some("foot_m"), "must be finite"));
        }
        if !yaw_deg.is_finite() {
            return Err(refused(Some("yaw_deg"), "must be finite"));
        }
        let q_wp = Rotation::from_euler(EulerAngles {
            yaw_rad: yaw_deg.to_radians(),
            pitch_rad: 0.0,
            roll_rad: 0.0,
        });
        let stack = self
            .stack()
            .map_err(|error| refused(None, &error.to_string()))?;
        let parts = stack.into_iter().map(|(shape, above_m)| ObstaclePart {
            shape,
            position_m: foot - Vec3::new(0.0, 0.0, above_m),
            q_wp,
        });
        Ok(Obstacle {
            name: name.to_owned(),
            kind,
            parts: parts.collect(),
        })
    }
}

/// The obstacles of a flight that starts at `start_m`, checked.
///
/// # Errors
///
/// An [`EngineError::Config`] naming the field that cannot be used, for more than [`MAX_OBSTACLES`],
/// or for one that the flight would start in.
pub(super) fn obstacles(
    document: &str,
    configs: &[ObstacleConfig],
    start_m: Vec3<World>,
) -> Result<Vec<Obstacle>, EngineError> {
    let path = FieldPath::root().key("obstacles");
    if configs.len() > MAX_OBSTACLES {
        let reason = format!(
            "holds no more than {MAX_OBSTACLES}; found {}",
            configs.len()
        );
        return Err(EngineError::config(document, path, reason));
    }
    let checked = configs.iter().enumerate().map(|(index, config)| {
        let own = path.index(index);
        let obstacle = config.resolve(document, &own)?;
        if obstacle.gap_m(start_m).total_cmp(&CLEAR_M).is_lt() {
            let reason = format!("the flight would start inside `{}`", obstacle.name);
            return Err(EngineError::config(document, own, reason));
        }
        Ok(obstacle)
    });
    checked.collect()
}

impl Obstacle {
    /// How far the point `at_m` is from it, m: 0 or less inside.
    fn gap_m(&self, at_m: Vec3<World>) -> f64 {
        let Ok(dot) = Shape::sphere(CLEAR_M) else {
            return f64::NAN;
        };
        let point = Placed {
            shape: &dot,
            position_m: at_m,
            q_wp: Rotation::identity(),
        };
        let gaps = self.parts.iter().map(|part| {
            let own = Placed {
                shape: &part.shape,
                position_m: part.position_m,
                q_wp: part.q_wp,
            };
            distance(&own, &point).distance_m + CLEAR_M
        });
        gaps.fold(f64::INFINITY, f64::min)
    }
}
