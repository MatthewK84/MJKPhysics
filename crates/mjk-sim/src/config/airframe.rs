//! Airframe documents ([#7](https://github.com/MatthewK84/MJKPhysics/issues/7),
//! [#18](https://github.com/MatthewK84/MJKPhysics/issues/18)).
//!
//! An airframe file gives mass properties, rotors, propellers, motors, ESCs, the battery, body
//! drag, controller gains and visual hints. Every number is a [`Parameter`] with a unit and,
//! ideally, a source from the file's `[sources]`. Loading converts every value to SI, checks
//! each against its quantity and the whole airframe for plausibility, and records every
//! parameter for the airframe's generated page.
//!
//! [`Parameter`]: super::parameter::Parameter

use std::collections::{BTreeMap, BTreeSet};

use mjk_core::{EngineError, FieldPath};
use mjk_dynamics::mass::MassProperties;
use serde::{Deserialize, Serialize};

use super::body::{BodyDrag, Controller, ControllerConfig, DragConfig};
use super::collision::{Collision, CollisionConfig};
use super::crash::{Crash, CrashConfig, check_crash};
use super::document::{DocumentKind, parse_document};
use super::drive::check_drive_trains;
use super::fixed_wing::{FixedWing, FixedWingConfig};
use super::mass::MassConfig;
use super::parameter::{ConfigWarning, ParameterRecord, Resolver};
use super::plausibility::check_rotors;
use super::propulsion::{
    Battery, BatteryConfig, Esc, EscConfig, Motor, MotorConfig, Supply, SupplyConfig, resolve_table,
};
use super::rotors::{Catalog, Propeller, PropellerConfig, Rotor, RotorConfig, resolve_propellers};
use super::sensors::{Sensors, SensorsConfig};
use super::sources::{Source, check_sources};
use super::visual::{Visual, VisualConfig};

/// An airframe document as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct AirframeConfig {
    /// Format version of the document.
    pub schema_version: i64,
    /// Always `"airframe"`.
    pub kind: String,
    /// Human-readable name.
    pub name: String,
    /// Where the numbers come from, by key.
    #[serde(default)]
    pub sources: BTreeMap<String, Source>,
    /// Mass properties.
    pub mass: MassConfig,
    /// The rotors.
    pub rotors: Vec<RotorConfig>,
    /// Propellers, by key.
    #[serde(default)]
    pub propellers: BTreeMap<String, PropellerConfig>,
    /// Motors, by key.
    #[serde(default)]
    pub motors: BTreeMap<String, MotorConfig>,
    /// ESCs, by key.
    #[serde(default)]
    pub escs: BTreeMap<String, EscConfig>,
    /// The battery.
    pub battery: Option<BatteryConfig>,
    /// A supply of fixed voltage, in place of a battery.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supply: Option<SupplyConfig>,
    /// Body drag.
    pub drag: Option<DragConfig>,
    /// The wings of a fixed-wing aircraft, and what they do.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fixed_wing: Option<FixedWingConfig>,
    /// The flight controller.
    pub controller: Option<ControllerConfig>,
    /// What of it touches the ground.
    pub collision: Option<CollisionConfig>,
    /// What breaks off it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crash: Option<CrashConfig>,
    /// The sensors it carries.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sensors: Option<SensorsConfig>,
    /// Hints for drawing it.
    pub visual: Option<VisualConfig>,
}

/// An airframe in SI units.
#[derive(Clone, Debug, PartialEq)]
pub struct Airframe {
    /// Human-readable name.
    pub name: String,
    /// Mass properties.
    pub mass: MassProperties,
    /// The rotors.
    pub rotors: Vec<Rotor>,
    /// Propellers, by key.
    pub propellers: BTreeMap<String, Propeller>,
    /// Motors, by key.
    pub motors: BTreeMap<String, Motor>,
    /// ESCs, by key.
    pub escs: BTreeMap<String, Esc>,
    /// The battery.
    pub battery: Option<Battery>,
    /// A supply of fixed voltage, in place of a battery.
    pub supply: Option<Supply>,
    /// Body drag.
    pub drag: Option<BodyDrag>,
    /// The wings of a fixed-wing aircraft, and what they do.
    pub fixed_wing: Option<FixedWing>,
    /// The flight controller.
    pub controller: Option<Controller>,
    /// What of it touches the ground.
    pub collision: Option<Collision>,
    /// What breaks off it.
    pub crash: Option<Crash>,
    /// The sensors it carries.
    pub sensors: Option<Sensors>,
    /// Hints for drawing it.
    pub visual: Option<Visual>,
}

/// A loaded airframe, with what its page needs and what is worth fixing.
#[derive(Clone, Debug, PartialEq)]
pub struct LoadedAirframe {
    /// The file as written.
    pub config: AirframeConfig,
    /// The airframe in SI units.
    pub airframe: Airframe,
    /// Every parameter, in the order read.
    pub parameters: Vec<ParameterRecord>,
    /// Warnings, such as numbers without a source.
    pub warnings: Vec<ConfigWarning>,
}

/// Parses, converts and checks an airframe document.
///
/// `document` names the source in error messages, usually its file path; `text` is its
/// contents.
///
/// # Errors
///
/// Returns [`EngineError::Config`] naming the exact field for invalid TOML, an unsupported or
/// missing header, a missing, unknown or mistyped field, a number without a unit, a unit of
/// the wrong quantity, a source that is not in `[sources]`, a physically implausible value, too
/// little thrust, or rotor disks that overlap.
pub fn load_airframe(document: &str, text: &str) -> Result<LoadedAirframe, EngineError> {
    let config: AirframeConfig = parse_document(document, text, DocumentKind::Airframe)?;
    config.resolve(document)
}

impl AirframeConfig {
    /// The airframe in SI units, checked.
    ///
    /// # Errors
    ///
    /// As [`load_airframe`], after parsing.
    pub fn resolve(&self, document: &str) -> Result<LoadedAirframe, EngineError> {
        if self.name.trim().is_empty() {
            let path = FieldPath::root().key("name");
            return Err(EngineError::config(document, path, "must not be empty"));
        }
        self.check_version(document)?;
        check_sources(document, &self.sources)?;
        let mut resolver = Resolver::new(document, &self.sources);
        let airframe = self.airframe(&mut resolver)?;
        check_rotors(&resolver, &airframe)?;
        check_drive_trains(&resolver, &airframe)?;
        check_crash(&resolver, &airframe)?;
        self.warn_unused(&mut resolver);
        let (parameters, warnings) = resolver.finish();
        Ok(LoadedAirframe {
            config: self.clone(),
            airframe,
            parameters,
            warnings,
        })
    }

    /// A document of version 1 has nothing that version 2 added, and none has two supplies.
    fn check_version(&self, document: &str) -> Result<(), EngineError> {
        let root = FieldPath::root();
        if self.battery.is_some() && self.supply.is_some() {
            let reason = "give a battery or a supply, not both";
            return Err(EngineError::config(document, root.key("supply"), reason));
        }
        if self.schema_version >= 2 {
            return Ok(());
        }
        self.newer_field().map_or(Ok(()), |path| {
            Err(EngineError::config(
                document,
                path,
                "needs `schema_version = 2`",
            ))
        })
    }

    /// The first field that version 2 added, if there is one.
    fn newer_field(&self) -> Option<FieldPath> {
        let root = FieldPath::root();
        let propellers = root.key("propellers");
        let polynomials = self.propellers.iter().filter_map(|(key, propeller)| {
            let given = propeller.polynomials.is_some();
            given.then(|| propellers.key(key).key("polynomials"))
        });
        let imbalances = self.propellers.iter().filter_map(|(key, propeller)| {
            let given = propeller.imbalance.is_some();
            given.then(|| propellers.key(key).key("imbalance"))
        });
        let motors = root.key("motors");
        let back_emfs = self.motors.iter().filter_map(|(key, motor)| {
            let given = motor.back_emf.is_some();
            given.then(|| motors.key(key).key("back_emf"))
        });
        let tables = [
            ("fixed_wing", self.fixed_wing.is_some()),
            ("supply", self.supply.is_some()),
            ("collision", self.collision.is_some()),
            ("crash", self.crash.is_some()),
            ("sensors", self.sensors.is_some()),
        ];
        tables
            .into_iter()
            .filter(|(_, given)| *given)
            .map(|(field, _)| root.key(field))
            .chain(polynomials)
            .chain(imbalances)
            .chain(back_emfs)
            .next()
    }

    fn airframe(&self, resolver: &mut Resolver<'_>) -> Result<Airframe, EngineError> {
        let root = FieldPath::root();
        let mass = self.mass.resolve(resolver, &root.key("mass"))?;
        let rotors = self.rotors(resolver)?;
        let propellers = resolve_propellers(&self.propellers, resolver)?;
        let motors = resolve_table(&self.motors, "motors", resolver, MotorConfig::resolve)?;
        let escs = resolve_table(&self.escs, "escs", resolver, EscConfig::resolve)?;
        let (battery, supply) = self.supplies(resolver)?;
        Ok(Airframe {
            name: self.name.clone(),
            mass,
            rotors,
            propellers,
            motors,
            escs,
            battery,
            supply,
            fixed_wing: optional(
                self.fixed_wing.as_ref(),
                resolver,
                "fixed_wing",
                FixedWingConfig::resolve,
            )?,
            drag: optional(self.drag.as_ref(), resolver, "drag", DragConfig::resolve)?,
            controller: optional(
                self.controller.as_ref(),
                resolver,
                "controller",
                ControllerConfig::resolve,
            )?,
            collision: optional(
                self.collision.as_ref(),
                resolver,
                "collision",
                CollisionConfig::resolve,
            )?,
            crash: optional(self.crash.as_ref(), resolver, "crash", CrashConfig::resolve)?,
            sensors: optional(
                self.sensors.as_ref(),
                resolver,
                "sensors",
                SensorsConfig::resolve,
            )?,
            visual: optional(
                self.visual.as_ref(),
                resolver,
                "visual",
                VisualConfig::resolve,
            )?,
        })
    }

    /// What the motors run on: a battery or a supply of fixed voltage.
    fn supplies(
        &self,
        resolver: &mut Resolver<'_>,
    ) -> Result<(Option<Battery>, Option<Supply>), EngineError> {
        let battery = self.battery.as_ref();
        let supply = self.supply.as_ref();
        Ok((
            optional(battery, resolver, "battery", BatteryConfig::resolve)?,
            optional(supply, resolver, "supply", SupplyConfig::resolve)?,
        ))
    }

    fn rotors(&self, resolver: &mut Resolver<'_>) -> Result<Vec<Rotor>, EngineError> {
        let catalog = Catalog {
            propellers: self.propellers.keys().map(String::as_str).collect(),
            motors: self.motors.keys().map(String::as_str).collect(),
            escs: self.escs.keys().map(String::as_str).collect(),
        };
        let path = FieldPath::root().key("rotors");
        self.rotors
            .iter()
            .enumerate()
            .map(|(index, rotor)| rotor.resolve(resolver, &path.index(index), &catalog))
            .collect()
    }

    /// Warns about each propeller, motor and ESC that no rotor uses.
    fn warn_unused(&self, resolver: &mut Resolver<'_>) {
        let propellers: BTreeSet<&str> = self.rotors.iter().map(|r| r.propeller.as_str()).collect();
        let motors: BTreeSet<&str> = self
            .rotors
            .iter()
            .filter_map(|r| r.motor.as_deref())
            .collect();
        let escs: BTreeSet<&str> = self
            .rotors
            .iter()
            .filter_map(|r| r.esc.as_deref())
            .collect();
        let tables = [
            ("propellers", keys(&self.propellers), propellers),
            ("motors", keys(&self.motors), motors),
            ("escs", keys(&self.escs), escs),
        ];
        for (table, defined, used) in tables {
            for key in defined.into_iter().filter(|key| !used.contains(key)) {
                let path = FieldPath::root().key(table).key(key);
                resolver.warn(path, "no rotor uses it");
            }
        }
    }
}

/// The keys of a table.
fn keys<T>(table: &BTreeMap<String, T>) -> Vec<&str> {
    table.keys().map(String::as_str).collect()
}

/// Resolves an optional table at `name`.
fn optional<C, T>(
    config: Option<&C>,
    resolver: &mut Resolver<'_>,
    name: &str,
    resolve: impl Fn(&C, &mut Resolver<'_>, &FieldPath) -> Result<T, EngineError>,
) -> Result<Option<T>, EngineError> {
    let path = FieldPath::root().key(name);
    config
        .map(|config| resolve(config, resolver, &path))
        .transpose()
}
