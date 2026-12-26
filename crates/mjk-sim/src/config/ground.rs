//! The `[ground]` table of a scenario or route
//! ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)): ground that the vehicle can touch,
//! level at height 0.

use mjk_contact::Material;
use mjk_core::{EngineError, FieldPath};
use serde::Deserialize;

/// The largest coefficient of friction a file may give.
const MAX_FRICTION: f64 = 5.0;

/// A `[ground]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroundConfig {
    /// The coefficient of friction.
    pub friction: f64,
    /// The share of the speed at which it is hit that it gives back; 0 if absent.
    #[serde(default)]
    pub restitution: f64,
}

/// A scenario's ground, checked.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ground {
    /// What it is made of.
    pub material: Material,
}

impl GroundConfig {
    /// The ground, checked.
    ///
    /// # Errors
    ///
    /// An [`EngineError::Config`] naming the field that cannot be used.
    pub(super) fn resolve(&self, document: &str) -> Result<Ground, EngineError> {
        let fields = [
            ("friction", self.friction, MAX_FRICTION),
            ("restitution", self.restitution, 1.0),
        ];
        for (name, value, most) in fields {
            if !(0.0..=most).contains(&value) {
                let path = FieldPath::root().key("ground").key(name);
                let reason = format!("must be from 0 to {most}; found {value}");
                return Err(EngineError::config(document, path, reason));
            }
        }
        Ok(Ground {
            material: Material {
                friction: self.friction,
                restitution: self.restitution,
            },
        })
    }
}
