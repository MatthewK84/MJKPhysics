//! The `[payload]` table of a scenario
//! ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)): a load on a rope under a multirotor.

use mjk_contact::{Shape, ShapeError};
use mjk_core::{EngineError, FieldPath};
use mjk_dynamics::mass::MassProperties;
use mjk_math::{Body, Mat3, Vec3, World};
use serde::Deserialize;

use super::ground::Ground;

/// The square of a point's radius of gyration, m². A rope through its center does not turn it, so it
/// changes nothing.
const POINT_GYRATION_M2: f64 = 1e-3;

/// A `[payload]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PayloadConfig {
    /// Its mass, kg.
    pub mass_kg: f64,
    /// The rope's length, m.
    pub rope_m: f64,
    /// The sides of the box it is, forward, right and down, m; a point if absent.
    pub size_m: Option<[f64; 3]>,
    /// Where the rope is tied to the vehicle, airframe axes, m; the center of mass if absent.
    pub hook_m: Option<[f64; 3]>,
    /// The damping ratio that the controller gives the swing; 0 if absent.
    #[serde(default)]
    pub swing_damping: f64,
}

/// A scenario's load, checked.
#[derive(Clone, Debug, PartialEq)]
pub struct Payload {
    /// Its mass, center of mass and inertia.
    pub props: MassProperties,
    /// Its shape about its center of mass; none for a point, which touches nothing.
    pub shape: Option<Shape>,
    /// Where the rope is tied to it, from its center of mass: the middle of a box's top, m.
    pub eye_m: Vec3<Body>,
    /// The rope's length, m.
    pub rope_m: f64,
    /// Where the rope is tied to the vehicle, airframe axes, m, if not to its center of mass.
    pub hook_m: Option<Vec3<Body>>,
    /// The damping ratio that the controller gives the swing.
    pub swing_damping: f64,
}

impl Payload {
    /// From the vehicle's end of the rope to the load's center of mass when it hangs, m.
    #[must_use]
    pub fn length_m(&self) -> f64 {
        self.rope_m - self.eye_m.z
    }
}

fn path(name: &str) -> FieldPath {
    FieldPath::root().key("payload").key(name)
}

impl PayloadConfig {
    /// The load, checked.
    ///
    /// # Errors
    ///
    /// An [`EngineError::Config`] naming the field that cannot be used.
    pub(super) fn resolve(&self, document: &str) -> Result<Payload, EngineError> {
        for (name, value) in [("mass_kg", self.mass_kg), ("rope_m", self.rope_m)] {
            if !(value.is_finite() && value > 0.0) {
                let reason = format!("must be more than 0; found {value}");
                return Err(EngineError::config(document, path(name), reason));
            }
        }
        if !(0.0..=1.0).contains(&self.swing_damping) {
            let reason = format!("must be from 0 to 1; found {}", self.swing_damping);
            return Err(EngineError::config(document, path("swing_damping"), reason));
        }
        let hook_m = self.hook_m.map(Vec3::from_array);
        if hook_m.is_some_and(|hook| !hook.is_finite()) {
            return Err(EngineError::config(
                document,
                path("hook_m"),
                "must be finite",
            ));
        }
        let refused =
            |error: ShapeError| EngineError::config(document, path("size_m"), error.to_string());
        let shape = self
            .size_m
            .map(|size_m| Shape::cuboid(size_m.map(|side| 0.5 * side)))
            .transpose()
            .map_err(refused)?;
        let [x, y, z] = self.size_m.unwrap_or_default();
        // Of a box, Eq. (JNT-9).
        let gyration_m2 = self.size_m.map_or([POINT_GYRATION_M2; 3], |_| {
            [y * y + z * z, x * x + z * z, x * x + y * y].map(|squares| squares / 12.0)
        });
        let inertia = Mat3::from_diagonal(gyration_m2.map(|own| own * self.mass_kg));
        let props = MassProperties::new(self.mass_kg, Vec3::zero(), inertia)
            .map_err(|error| EngineError::config(document, path("size_m"), error.to_string()))?;
        Ok(Payload {
            props,
            shape,
            eye_m: Vec3::new(0.0, 0.0, -0.5 * z),
            rope_m: self.rope_m,
            hook_m,
            swing_damping: self.swing_damping,
        })
    }
}

/// A load on the `ground` has to be a box, and has to hang clear of it at the start.
pub(super) fn check_clear(
    document: &str,
    payload: &Payload,
    ground: Option<&Ground>,
    start_m: Vec3<World>,
) -> Result<(), EngineError> {
    let Some(own) = ground else {
        return Ok(());
    };
    if payload.shape.is_none() {
        let reason = "a load over a ground needs a size";
        return Err(EngineError::config(document, path("size_m"), reason));
    }
    let hook_m = payload.hook_m.map_or(0.0, |hook| hook.z);
    let reach_m = hook_m + payload.length_m() - payload.eye_m.z;
    let clear_m = -start_m.z - own.height_m(start_m);
    if own.standing || clear_m <= reach_m {
        let reason = format!(
            "the vehicle starts hovering with its load in the air, which reaches {reach_m:.3} m down; \
             the ground is {clear_m:.3} m below it"
        );
        return Err(EngineError::config(document, path("rope_m"), reason));
    }
    Ok(())
}
