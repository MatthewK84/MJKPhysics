//! The `[fixed_wing]` table of an airframe file
//! ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)): the reference lengths, the
//! aerodynamic coefficients, the wings and tails, the control surfaces and their servos.
//!
//! An airframe with this table flies on its wings: its rotors need not lift its weight. The table
//! needs `schema_version = 2`.

mod aerodynamics;
mod control;
mod geometry;

use std::collections::BTreeMap;

use mjk_aero::fixed_wing::{Coefficients, Reference};
use mjk_core::{EngineError, FieldPath};
use serde::{Deserialize, Serialize};

pub use aerodynamics::{
    AerodynamicsConfig, DragTermsConfig, LateralConfig, LongitudinalConfig, StallConfig,
};
pub use control::{ControlSurface, ControlSurfaceConfig, Servo, ServoConfig, Side};
pub use geometry::{Panel, PanelConfig, Wing, WingConfig};

use super::parameter::{Parameter, Resolver, significant};
use super::rotors::positive;
use super::units::quantities::{AREA_M2, LENGTH_M};

/// Reference areas farther than this factor from chord times span are refused.
const AREA_FACTOR: f64 = 2.0;

/// The reference lengths as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ReferenceConfig {
    /// Wing area.
    pub area: Parameter<f64>,
    /// Mean aerodynamic chord.
    pub chord: Parameter<f64>,
    /// Span.
    pub span: Parameter<f64>,
}

/// The `[fixed_wing]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct FixedWingConfig {
    /// The reference lengths.
    pub reference: ReferenceConfig,
    /// The aerodynamic coefficients.
    pub aerodynamics: AerodynamicsConfig,
    /// Wings, tails and fins, by key.
    pub wings: BTreeMap<String, WingConfig>,
    /// The control surfaces.
    pub control_surfaces: Vec<ControlSurfaceConfig>,
    /// The servos that drive them, by key.
    #[serde(default)]
    pub servos: BTreeMap<String, ServoConfig>,
}

/// What makes an airframe a fixed-wing aircraft, in SI units.
#[derive(Clone, Debug, PartialEq)]
pub struct FixedWing {
    /// The reference lengths.
    pub reference: Reference,
    /// The aerodynamic coefficients.
    pub coefficients: Coefficients,
    /// Wings, tails and fins, by key.
    pub wings: BTreeMap<String, Wing>,
    /// The control surfaces.
    pub control_surfaces: Vec<ControlSurface>,
    /// The servos that drive them, by key.
    pub servos: BTreeMap<String, Servo>,
}

impl ReferenceConfig {
    fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Reference, EngineError> {
        let reference = Reference {
            area_m2: positive(resolver, path, "area", &self.area, AREA_M2)?,
            chord_m: positive(resolver, path, "chord", &self.chord, LENGTH_M)?,
            span_m: positive(resolver, path, "span", &self.span, LENGTH_M)?,
        };
        let rectangle = reference.chord_m * reference.span_m;
        let ratio = reference.area_m2 / rectangle;
        if (AREA_FACTOR.recip()..=AREA_FACTOR).contains(&ratio) {
            return Ok(reference);
        }
        let reason = format!(
            "{} m² does not fit a chord times span of {} m²",
            significant(reference.area_m2),
            significant(rectangle)
        );
        Err(resolver.error(path.key("area"), reason))
    }
}

impl FixedWingConfig {
    /// The table in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] naming the field at fault: a bad parameter, a reference area that
    /// does not fit the chord and span, a coefficient of the wrong sign, a wing that is not
    /// possible, or a control surface that is not on a wing or moves nothing.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<FixedWing, EngineError> {
        let reference = self.reference.resolve(resolver, &path.key("reference"))?;
        let coefficients = self
            .aerodynamics
            .resolve(resolver, &path.key("aerodynamics"))?;
        let wings = geometry::resolve_wings(&self.wings, resolver, &path.key("wings"))?;
        let servos = control::resolve_servos(&self.servos, resolver, &path.key("servos"))?;
        let surfaces_path = path.key("control_surfaces");
        let control_surfaces = self
            .control_surfaces
            .iter()
            .enumerate()
            .map(|(index, surface)| {
                surface.resolve(resolver, &surfaces_path.index(index), &wings, &servos)
            })
            .collect::<Result<Vec<ControlSurface>, EngineError>>()?;
        control::check_surfaces(resolver, &surfaces_path, &control_surfaces, &coefficients)?;
        self.warn_unused(resolver, &path.key("servos"));
        Ok(FixedWing {
            reference,
            coefficients,
            wings,
            control_surfaces,
            servos,
        })
    }

    /// Warns about each servo that no control surface uses.
    fn warn_unused(&self, resolver: &mut Resolver<'_>, path: &FieldPath) {
        let used = |key: &str| {
            self.control_surfaces
                .iter()
                .any(|surface| surface.servo.as_deref() == Some(key))
        };
        for key in self.servos.keys().filter(|key| !used(key)) {
            resolver.warn(path.key(key), "no control surface uses it");
        }
    }
}
