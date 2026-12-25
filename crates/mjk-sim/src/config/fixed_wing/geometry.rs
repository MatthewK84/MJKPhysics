//! Wings, tails and fins ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)).
//!
//! A wing starts at its root and runs outward through one or more panels, each with its own
//! sweep, dihedral and twist. A mirrored wing has the same panels on the left. A panel at 90
//! degrees of dihedral stands upright, so a fin and a winglet are panels too. The coefficients
//! carry the aerodynamics; the wings say where the surfaces are and how the airframe looks.

use std::collections::BTreeMap;

use mjk_core::{EngineError, FieldPath};
use mjk_math::{Body, Vec3};
use serde::{Deserialize, Serialize};

use crate::airfoils;
use crate::config::parameter::{Parameter, Resolver};
use crate::config::rotors::positive;
use crate::config::units::quantities::{ANGLE_RAD, LENGTH_M};

/// The most panels a wing may have.
pub const MAX_PANELS: usize = 8;

/// One panel as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PanelConfig {
    /// Length along the panel, from its inner end to its outer end.
    pub length: Parameter<f64>,
    /// Chord at its outer end.
    pub tip_chord: Parameter<f64>,
    /// Sweep of its leading edge, positive aft.
    pub sweep: Option<Parameter<f64>>,
    /// Dihedral, positive with the outer end up.
    pub dihedral: Option<Parameter<f64>>,
    /// Incidence of its outer end over its inner end, positive leading edge up.
    pub twist: Option<Parameter<f64>>,
}

/// A wing as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct WingConfig {
    /// Leading edge of the root, from the airframe's reference point, body axes; of the right
    /// half if mirrored.
    pub position: Parameter<[f64; 3]>,
    /// True if the left side has the same panels, mirrored.
    pub mirrored: bool,
    /// The section at every station: `naca` and four digits, or a built-in airfoil.
    pub airfoil: String,
    /// Chord at the root.
    pub root_chord: Parameter<f64>,
    /// Incidence of the root, positive leading edge up.
    pub incidence: Option<Parameter<f64>>,
    /// The panels, root to tip.
    pub panels: Vec<PanelConfig>,
}

/// One panel, in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Panel {
    /// Length, m.
    pub length_m: f64,
    /// Chord at the outer end, m.
    pub tip_chord_m: f64,
    /// Sweep of the leading edge, rad.
    pub sweep_rad: f64,
    /// Dihedral, rad.
    pub dihedral_rad: f64,
    /// Incidence of the outer end over the inner end, rad.
    pub twist_rad: f64,
}

/// A wing, tail or fin, in SI units.
#[derive(Clone, Debug, PartialEq)]
pub struct Wing {
    /// Leading edge of the root, body axes, m.
    pub position_m: Vec3<Body>,
    /// True if the left side has the same panels, mirrored.
    pub mirrored: bool,
    /// The section's name.
    pub airfoil: String,
    /// Chord at the root, m.
    pub root_chord_m: f64,
    /// Incidence of the root, rad.
    pub incidence_rad: f64,
    /// The panels, root to tip.
    pub panels: Vec<Panel>,
}

/// The angle `field` below `path`, between plus and minus `limit_deg`; zero if left out.
fn angle(
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
    field: &str,
    parameter: Option<&Parameter<f64>>,
    limit_deg: f64,
) -> Result<f64, EngineError> {
    let Some(parameter) = parameter else {
        return Ok(0.0);
    };
    let at = path.key(field);
    let value = resolver.si(&at, parameter, ANGLE_RAD)?;
    if value.abs() <= limit_deg.to_radians() {
        return Ok(value);
    }
    let reason = format!("must be between -{limit_deg} and {limit_deg} degrees");
    Err(resolver.error(at.key("value"), reason))
}

impl PanelConfig {
    fn resolve(&self, resolver: &mut Resolver<'_>, path: &FieldPath) -> Result<Panel, EngineError> {
        Ok(Panel {
            length_m: positive(resolver, path, "length", &self.length, LENGTH_M)?,
            tip_chord_m: positive(resolver, path, "tip_chord", &self.tip_chord, LENGTH_M)?,
            sweep_rad: angle(resolver, path, "sweep", self.sweep.as_ref(), 80.0)?,
            dihedral_rad: angle(resolver, path, "dihedral", self.dihedral.as_ref(), 90.0)?,
            twist_rad: angle(resolver, path, "twist", self.twist.as_ref(), 45.0)?,
        })
    }
}

impl WingConfig {
    fn resolve(&self, resolver: &mut Resolver<'_>, path: &FieldPath) -> Result<Wing, EngineError> {
        if !airfoils::is_section(&self.airfoil) {
            let reason = format!(
                "unknown airfoil `{}`; give naca and four digits, such as `naca2412`, or a \
                 built-in one: {}",
                self.airfoil,
                airfoils::NAMES.join(", ")
            );
            return Err(resolver.error(path.key("airfoil"), reason));
        }
        let panels_path = path.key("panels");
        if !(1..=MAX_PANELS).contains(&self.panels.len()) {
            let reason = format!(
                "a wing needs 1 to {MAX_PANELS} panels; found {}",
                self.panels.len()
            );
            return Err(resolver.error(panels_path, reason));
        }
        let position_m = resolver.si(&path.key("position"), &self.position, LENGTH_M)?;
        Ok(Wing {
            position_m: Vec3::from_array(position_m),
            mirrored: self.mirrored,
            airfoil: self.airfoil.clone(),
            root_chord_m: positive(resolver, path, "root_chord", &self.root_chord, LENGTH_M)?,
            incidence_rad: angle(resolver, path, "incidence", self.incidence.as_ref(), 45.0)?,
            panels: self
                .panels
                .iter()
                .enumerate()
                .map(|(index, panel)| panel.resolve(resolver, &panels_path.index(index)))
                .collect::<Result<Vec<Panel>, EngineError>>()?,
        })
    }
}

/// Every wing, by key; an aircraft needs at least one.
///
/// # Errors
///
/// [`EngineError::Config`] for no wing, or the first wing's error.
pub fn resolve_wings(
    wings: &BTreeMap<String, WingConfig>,
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
) -> Result<BTreeMap<String, Wing>, EngineError> {
    if wings.is_empty() {
        return Err(resolver.error(path.clone(), "a fixed-wing airframe needs a wing"));
    }
    wings
        .iter()
        .map(|(key, wing)| Ok((key.clone(), wing.resolve(resolver, &path.key(key))?)))
        .collect()
}
