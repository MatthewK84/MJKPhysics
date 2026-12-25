//! Control surfaces and their servos ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)).
//!
//! The coefficients know an elevator, an aileron and a rudder. A surface's `mix` says how far it
//! moves for one of each, so an elevon takes both elevator and aileron, and a ruddervator
//! elevator and rudder. A surface's own deflection is positive with its trailing edge down, or
//! left for an upright one.

use std::collections::BTreeMap;

use mjk_aero::fixed_wing::Coefficients;
use mjk_core::{EngineError, FieldPath};
use serde::{Deserialize, Serialize};

use super::geometry::Wing;
use crate::config::parameter::{Parameter, Resolver};
use crate::config::rotors::{optional, positive};
use crate::config::units::quantities::{ANGLE_RAD, ANGULAR_RATE_RAD_S, PURE};

/// The controls a mix is made of, in order.
const CONTROLS: [&str; 3] = ["elevator", "aileron", "rudder"];

/// The half of a mirrored wing a surface is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Side {
    /// The left half.
    Left,
    /// The right half.
    Right,
}

impl Side {
    /// As written in a file.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
        }
    }
}

/// A control surface as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ControlSurfaceConfig {
    /// What it is called, such as `"left elevon"`.
    pub name: String,
    /// The key of its wing in `[fixed_wing.wings]`.
    pub wing: String,
    /// The half it is on, for a mirrored wing.
    pub side: Option<Side>,
    /// Its inner end, as a fraction of the way from the wing's root to its tip.
    pub inner: Parameter<f64>,
    /// Its outer end, likewise.
    pub outer: Parameter<f64>,
    /// Its chord over the wing's, so its hinge line runs at one less this fraction.
    pub chord_fraction: Parameter<f64>,
    /// Its lowest deflection, not above zero.
    pub min_deflection: Parameter<f64>,
    /// Its highest deflection, not below zero.
    pub max_deflection: Parameter<f64>,
    /// How fast it can turn.
    pub max_rate: Option<Parameter<f64>>,
    /// Its deflection for one of elevator, aileron and rudder.
    pub mix: Parameter<[f64; 3]>,
    /// The key of its servo in `[fixed_wing.servos]`; left out, it follows its command at once.
    pub servo: Option<String>,
}

/// A servo as written: a second-order response.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ServoConfig {
    /// Undamped natural frequency.
    pub natural_frequency: Parameter<f64>,
    /// Damping ratio.
    pub damping: Parameter<f64>,
    /// The largest error it leaves uncorrected.
    pub deadband: Option<Parameter<f64>>,
    /// Play between the servo and the surface, from stop to stop.
    pub backlash: Option<Parameter<f64>>,
}

/// A control surface, in SI units.
#[derive(Clone, Debug, PartialEq)]
pub struct ControlSurface {
    /// What it is called.
    pub name: String,
    /// The key of its wing.
    pub wing: String,
    /// The half it is on, for a mirrored wing.
    pub side: Option<Side>,
    /// Its inner end, as a fraction of the way from root to tip.
    pub inner: f64,
    /// Its outer end, likewise.
    pub outer: f64,
    /// Its chord over the wing's.
    pub chord_fraction: f64,
    /// Its lowest deflection, rad.
    pub min_rad: f64,
    /// Its highest deflection, rad.
    pub max_rad: f64,
    /// How fast it can turn, rad/s; no limit if `None`.
    pub max_rate_rad_s: Option<f64>,
    /// Its deflection for one of elevator, aileron and rudder.
    pub mix: [f64; 3],
    /// The key of its servo.
    pub servo: Option<String>,
}

/// A servo, in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Servo {
    /// Undamped natural frequency, rad/s.
    pub natural_frequency_rad_s: f64,
    /// Damping ratio.
    pub damping: f64,
    /// The largest error it leaves uncorrected, rad.
    pub deadband_rad: f64,
    /// Play between the servo and the surface, rad.
    pub backlash_rad: f64,
}

impl ServoConfig {
    fn resolve(&self, resolver: &mut Resolver<'_>, path: &FieldPath) -> Result<Servo, EngineError> {
        let deadband = self.deadband.as_ref();
        let backlash = self.backlash.as_ref();
        Ok(Servo {
            natural_frequency_rad_s: positive(
                resolver,
                path,
                "natural_frequency",
                &self.natural_frequency,
                ANGULAR_RATE_RAD_S,
            )?,
            damping: positive(resolver, path, "damping", &self.damping, PURE)?,
            deadband_rad: optional(resolver, path, "deadband", deadband, ANGLE_RAD)?.unwrap_or(0.0),
            backlash_rad: optional(resolver, path, "backlash", backlash, ANGLE_RAD)?.unwrap_or(0.0),
        })
    }
}

/// Every servo, by key.
///
/// # Errors
///
/// The first servo's error.
pub fn resolve_servos(
    servos: &BTreeMap<String, ServoConfig>,
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
) -> Result<BTreeMap<String, Servo>, EngineError> {
    servos
        .iter()
        .map(|(key, servo)| Ok((key.clone(), servo.resolve(resolver, &path.key(key))?)))
        .collect()
}

impl ControlSurfaceConfig {
    /// The surface in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] naming the field at fault: an empty name, a wing or servo that is
    /// not defined, a side that does not match the wing, a bad parameter, or a mix of zeros.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
        wings: &BTreeMap<String, Wing>,
        servos: &BTreeMap<String, Servo>,
    ) -> Result<ControlSurface, EngineError> {
        self.check_names(resolver, path, wings, servos)?;
        let (inner, outer) = self.span(resolver, path)?;
        let chord_fraction = fraction(resolver, path, "chord_fraction", &self.chord_fraction)?;
        if chord_fraction <= 0.0 {
            let reason = "must be positive";
            return Err(resolver.error(path.key("chord_fraction").key("value"), reason));
        }
        let (min_rad, max_rad) = self.limits(resolver, path)?;
        let max_rate = self.max_rate.as_ref();
        let mix = resolver.si(&path.key("mix"), &self.mix, PURE)?;
        if mix.iter().all(|share| share.abs() <= 0.0) {
            let reason = "moves for no control: give a share of elevator, aileron or rudder";
            return Err(resolver.error(path.key("mix").key("value"), reason));
        }
        Ok(ControlSurface {
            name: self.name.clone(),
            wing: self.wing.clone(),
            side: self.side,
            inner,
            outer,
            chord_fraction,
            min_rad,
            max_rad,
            max_rate_rad_s: optional(resolver, path, "max_rate", max_rate, ANGULAR_RATE_RAD_S)?,
            mix,
            servo: self.servo.clone(),
        })
    }

    /// The name is not empty, the wing and servo exist, and a side is given for a mirrored wing
    /// and only for one.
    fn check_names(
        &self,
        resolver: &Resolver<'_>,
        path: &FieldPath,
        wings: &BTreeMap<String, Wing>,
        servos: &BTreeMap<String, Servo>,
    ) -> Result<(), EngineError> {
        if self.name.trim().is_empty() {
            return Err(resolver.error(path.key("name"), "must not be empty"));
        }
        let Some(wing) = wings.get(&self.wing) else {
            let reason = format!("no entry `{}` in [fixed_wing.wings]", self.wing);
            return Err(resolver.error(path.key("wing"), reason));
        };
        if wing.mirrored != self.side.is_some() {
            let reason = if wing.mirrored {
                "missing: the wing is mirrored, so give `left` or `right`"
            } else {
                "the wing is not mirrored, so it has no sides"
            };
            return Err(resolver.error(path.key("side"), reason));
        }
        let unknown = self.servo.as_ref().filter(|key| !servos.contains_key(*key));
        unknown.map_or(Ok(()), |key| {
            let reason = format!("no entry `{key}` in [fixed_wing.servos]");
            Err(resolver.error(path.key("servo"), reason))
        })
    }

    /// The inner and outer ends, in order.
    fn span(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<(f64, f64), EngineError> {
        let inner = fraction(resolver, path, "inner", &self.inner)?;
        let outer = fraction(resolver, path, "outer", &self.outer)?;
        if inner < outer {
            return Ok((inner, outer));
        }
        let reason = format!("must be beyond the inner end at {inner}; found {outer}");
        Err(resolver.error(path.key("outer").key("value"), reason))
    }

    /// The lowest and highest deflection, with zero between them.
    fn limits(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<(f64, f64), EngineError> {
        let (low, high) = (path.key("min_deflection"), path.key("max_deflection"));
        let min_rad = resolver.si(&low, &self.min_deflection, ANGLE_RAD)?;
        let max_rad = resolver.si(&high, &self.max_deflection, ANGLE_RAD)?;
        if min_rad > 0.0 {
            return Err(resolver.error(low.key("value"), "must not be above zero"));
        }
        if max_rad < 0.0 {
            return Err(resolver.error(high.key("value"), "must not be below zero"));
        }
        if min_rad < max_rad {
            return Ok((min_rad, max_rad));
        }
        let reason = "the surface cannot move: both limits are zero";
        Err(resolver.error(high.key("value"), reason))
    }
}

/// The parameter `field` below `path`, from 0 to 1.
fn fraction(
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
    field: &str,
    parameter: &Parameter<f64>,
) -> Result<f64, EngineError> {
    let at = path.key(field);
    let value = resolver.si(&at, parameter, PURE)?;
    if (0.0..=1.0).contains(&value) {
        return Ok(value);
    }
    Err(resolver.error(
        at.key("value"),
        format!("must be from 0 to 1; found {value}"),
    ))
}

/// The surfaces can pitch and roll the aircraft, and yaw it if its coefficients have a rudder.
///
/// # Errors
///
/// [`EngineError::Config`] naming the control that no surface moves for.
pub fn check_surfaces(
    resolver: &Resolver<'_>,
    path: &FieldPath,
    surfaces: &[ControlSurface],
    coefficients: &Coefficients,
) -> Result<(), EngineError> {
    let needed = [true, true, coefficients.yaw.rudder < 0.0];
    let moved = |control: usize| {
        surfaces
            .iter()
            .filter_map(|surface| surface.mix.get(control))
            .any(|share| share.abs() > 0.0)
    };
    let missing = CONTROLS
        .into_iter()
        .zip(needed)
        .enumerate()
        .find(|(control, (_, needed))| *needed && !moved(*control));
    missing.map_or(Ok(()), |(_, (name, _))| {
        let reason = format!("no surface moves for the {name}");
        Err(resolver.error(path.clone(), reason))
    })
}
