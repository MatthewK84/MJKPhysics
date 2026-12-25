//! Fuselages, pods and booms, for whoever draws them
//! ([#52](https://github.com/MatthewK84/MJKPhysics/issues/52)).
//!
//! A fuselage is a row of elliptical cross-sections from its nose to its tail. The aerodynamic
//! coefficients already carry its drag, so nothing here changes a flight.

use mjk_core::{EngineError, FieldPath};
use mjk_math::{Body, Vec3};
use serde::{Deserialize, Serialize};

use super::parameter::{Parameter, Resolver};
use super::rotors::positive;
use super::units::quantities::LENGTH_M;

/// The most cross-sections a fuselage may have.
pub const MAX_CROSS_SECTIONS: usize = 24;

/// A cross-section as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CrossSectionConfig {
    /// Its center, from the airframe's reference point; of the right one if mirrored.
    pub position: Parameter<[f64; 3]>,
    /// Its width.
    pub width: Parameter<f64>,
    /// Its height.
    pub height: Parameter<f64>,
}

/// A fuselage as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct FuselageConfig {
    /// True if there is the same one on the left, mirrored, as with a pair of booms.
    #[serde(default)]
    pub mirrored: bool,
    /// Its cross-sections, nose to tail.
    pub sections: Vec<CrossSectionConfig>,
}

/// An elliptical cross-section, upright and across the body's forward axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CrossSection {
    /// Its center, body axes, m.
    pub center_m: Vec3<Body>,
    /// Its width, m.
    pub width_m: f64,
    /// Its height, m.
    pub height_m: f64,
}

/// A fuselage, in SI units, from the reference point.
#[derive(Clone, Debug, PartialEq)]
pub struct Fuselage {
    /// True if there is the same one on the left, mirrored.
    pub mirrored: bool,
    /// Its cross-sections, nose to tail.
    pub sections: Vec<CrossSection>,
}

impl CrossSectionConfig {
    fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<CrossSection, EngineError> {
        let center = resolver.si(&path.key("position"), &self.position, LENGTH_M)?;
        Ok(CrossSection {
            center_m: Vec3::from_array(center),
            width_m: positive(resolver, path, "width", &self.width, LENGTH_M)?,
            height_m: positive(resolver, path, "height", &self.height, LENGTH_M)?,
        })
    }
}

impl FuselageConfig {
    /// The fuselage in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for fewer than 2 cross-sections or more than
    /// [`MAX_CROSS_SECTIONS`], one that is not behind the last, or a bad parameter.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Fuselage, EngineError> {
        let at = path.key("sections");
        let count = self.sections.len();
        if !(2..=MAX_CROSS_SECTIONS).contains(&count) {
            let reason =
                format!("a fuselage needs 2 to {MAX_CROSS_SECTIONS} sections; found {count}");
            return Err(resolver.error(at, reason));
        }
        let sections = self
            .sections
            .iter()
            .enumerate()
            .map(|(index, section)| section.resolve(resolver, &at.index(index)))
            .collect::<Result<Vec<CrossSection>, EngineError>>()?;
        let mut pairs = sections.iter().zip(sections.iter().skip(1));
        let behind = |(front, back): (&CrossSection, &CrossSection)| {
            back.center_m.x.total_cmp(&front.center_m.x).is_lt()
        };
        if let Some(place) = pairs.position(|pair| !behind(pair)) {
            let field = at.index(place + 1).key("position");
            return Err(resolver.error(field, "must be behind the section before it"));
        }
        Ok(Fuselage {
            mirrored: self.mirrored,
            sections,
        })
    }
}
