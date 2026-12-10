//! Motors, ESCs and the battery ([#18](https://github.com/MatthewK84/MJKPhysics/issues/18)).
//!
//! A motor is described either by its electrical constants (speed constant, winding resistance
//! and no-load current, all three) or only by its time constant, for airframes where only that
//! is published. The battery's electrical parameters are per cell. The models that use them are
//! [#19](https://github.com/MatthewK84/MJKPhysics/issues/19) and
//! [#20](https://github.com/MatthewK84/MJKPhysics/issues/20).

use std::collections::BTreeMap;

use mjk_aero::propulsion::MAX_OCV_POINTS;
use mjk_core::{EngineError, FieldPath};
use serde::{Deserialize, Serialize};

use super::parameter::{Parameter, Resolver};
use super::rotors::{optional, positive};
use super::units::quantities::{
    ANGULAR_RATE_RAD_S, CAPACITANCE_F, CHARGE_C, CURRENT_A, INERTIA_KG_M2, MASS_KG, PURE,
    RATE_PER_S, RESISTANCE_OHM, SPEED_CONSTANT, TIME_S, VOLTAGE_V,
};

/// A motor as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct MotorConfig {
    /// Speed constant, such as rpm/V.
    pub kv: Option<Parameter<f64>>,
    /// Winding resistance.
    pub resistance: Option<Parameter<f64>>,
    /// Current with no load.
    pub no_load_current: Option<Parameter<f64>>,
    /// First-order time constant of its speed, for airframes where only that is published.
    pub time_constant: Option<Parameter<f64>>,
    /// Speed at full duty, for the time-constant tier: speed follows duty times this.
    pub max_speed: Option<Parameter<f64>>,
    /// Largest continuous current.
    pub max_current: Option<Parameter<f64>>,
    /// Moment of inertia of its rotor about the spin axis.
    pub inertia: Option<Parameter<f64>>,
    /// Mass.
    pub mass: Option<Parameter<f64>>,
}

/// A motor, in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motor {
    /// Speed constant, rad/(s·V).
    pub kv_rad_s_v: Option<f64>,
    /// Winding resistance, Ω.
    pub resistance_ohm: Option<f64>,
    /// No-load current, A.
    pub no_load_current_a: Option<f64>,
    /// Time constant, s.
    pub time_constant_s: Option<f64>,
    /// Speed at full duty, for the time-constant tier, rad/s.
    pub max_speed_rad_s: Option<f64>,
    /// Largest continuous current, A.
    pub max_current_a: Option<f64>,
    /// Rotor inertia, kg·m².
    pub inertia_kg_m2: Option<f64>,
    /// Mass, kg.
    pub mass_kg: Option<f64>,
}

impl MotorConfig {
    /// The motor in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] naming the field at fault: only some of the electrical
    /// constants, neither description, or a bad parameter.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Motor, EngineError> {
        let electrical = [
            self.kv.is_some(),
            self.resistance.is_some(),
            self.no_load_current.is_some(),
        ];
        if electrical.contains(&true) && electrical.contains(&false) {
            let reason = "give kv, resistance and no_load_current together";
            return Err(resolver.error(path.clone(), reason));
        }
        if self.time_constant.is_some() != self.max_speed.is_some() {
            let reason = "give time_constant and max_speed together";
            return Err(resolver.error(path.clone(), reason));
        }
        if !electrical.contains(&true) && self.time_constant.is_none() {
            let reason = "give kv, resistance and no_load_current, or time_constant and max_speed";
            return Err(resolver.error(path.clone(), reason));
        }
        let mut motor = self.values(resolver, path)?;
        motor.max_speed_rad_s = optional(
            resolver,
            path,
            "max_speed",
            self.max_speed.as_ref(),
            ANGULAR_RATE_RAD_S,
        )?;
        Ok(motor)
    }

    fn values(&self, resolver: &mut Resolver<'_>, path: &FieldPath) -> Result<Motor, EngineError> {
        Ok(Motor {
            max_speed_rad_s: None,
            kv_rad_s_v: optional(resolver, path, "kv", self.kv.as_ref(), SPEED_CONSTANT)?,
            resistance_ohm: optional(
                resolver,
                path,
                "resistance",
                self.resistance.as_ref(),
                RESISTANCE_OHM,
            )?,
            no_load_current_a: optional(
                resolver,
                path,
                "no_load_current",
                self.no_load_current.as_ref(),
                CURRENT_A,
            )?,
            time_constant_s: optional(
                resolver,
                path,
                "time_constant",
                self.time_constant.as_ref(),
                TIME_S,
            )?,
            max_current_a: optional(
                resolver,
                path,
                "max_current",
                self.max_current.as_ref(),
                CURRENT_A,
            )?,
            inertia_kg_m2: optional(
                resolver,
                path,
                "inertia",
                self.inertia.as_ref(),
                INERTIA_KG_M2,
            )?,
            mass_kg: optional(resolver, path, "mass", self.mass.as_ref(), MASS_KG)?,
        })
    }
}

/// What an ESC does to a motor when the command drops.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Braking {
    /// Active braking: the motor is driven down.
    Active,
    /// None: the motor coasts down.
    None,
}

/// An ESC as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct EscConfig {
    /// Delay from command to output.
    pub latency: Option<Parameter<f64>>,
    /// Fastest change of output, as a fraction of full scale per second.
    pub slew_rate: Option<Parameter<f64>>,
    /// What happens when the command drops.
    pub braking: Braking,
    /// Largest continuous current.
    pub max_current: Option<Parameter<f64>>,
}

/// An ESC, in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Esc {
    /// Latency, s.
    pub latency_s: Option<f64>,
    /// Slew rate, full scale per second.
    pub slew_rate_per_s: Option<f64>,
    /// Braking.
    pub braking: Braking,
    /// Largest continuous current, A.
    pub max_current_a: Option<f64>,
}

impl EscConfig {
    /// The ESC in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] naming the field at fault.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Esc, EngineError> {
        Ok(Esc {
            latency_s: optional(resolver, path, "latency", self.latency.as_ref(), TIME_S)?,
            slew_rate_per_s: optional(
                resolver,
                path,
                "slew_rate",
                self.slew_rate.as_ref(),
                RATE_PER_S,
            )?,
            braking: self.braking,
            max_current_a: optional(
                resolver,
                path,
                "max_current",
                self.max_current.as_ref(),
                CURRENT_A,
            )?,
        })
    }
}

/// One point of a cell's open-circuit voltage table, as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct OcvPointConfig {
    /// State of charge, from 0 (empty) to 1 (full).
    pub soc: Parameter<f64>,
    /// Open-circuit voltage of one cell.
    pub voltage: Parameter<f64>,
}

/// The battery as written. Every electrical parameter is per cell.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BatteryConfig {
    /// Cells in series.
    pub cells: Parameter<u32>,
    /// Rated capacity of a cell, such as mAh; the pack's, since its cells are in series.
    pub capacity: Parameter<f64>,
    /// Series resistance of one cell, `R₀`.
    pub cell_resistance: Option<Parameter<f64>>,
    /// Resistance of one cell's RC pair, `R₁`.
    pub rc_resistance: Option<Parameter<f64>>,
    /// Capacitance of one cell's RC pair, `C₁`.
    pub rc_capacitance: Option<Parameter<f64>>,
    /// Voltage per cell below which the pack disconnects.
    pub cutoff_voltage: Option<Parameter<f64>>,
    /// Open-circuit voltage of one cell against its state of charge, rising in state of charge.
    /// Required; a missing table reads as empty, so the error names the field.
    #[serde(default)]
    pub ocv: Vec<OcvPointConfig>,
}

/// The battery, in SI units.
#[derive(Clone, Debug, PartialEq)]
pub struct Battery {
    /// Cells in series.
    pub cells: u32,
    /// Capacity, A·s.
    pub capacity_a_s: f64,
    /// Series resistance of one cell, Ω.
    pub cell_resistance_ohm: Option<f64>,
    /// Resistance and capacitance of one cell's RC pair, Ω and F.
    pub rc: Option<(f64, f64)>,
    /// Cutoff voltage per cell, V.
    pub cutoff_voltage_v: Option<f64>,
    /// Open-circuit voltage table of one cell: state of charge and voltage, V.
    pub ocv: Vec<(f64, f64)>,
}

impl BatteryConfig {
    /// The battery in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] naming the field at fault.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Battery, EngineError> {
        Ok(Battery {
            cells: resolver.count(&path.key("cells"), &self.cells)?,
            capacity_a_s: positive(resolver, path, "capacity", &self.capacity, CHARGE_C)?,
            cell_resistance_ohm: optional(
                resolver,
                path,
                "cell_resistance",
                self.cell_resistance.as_ref(),
                RESISTANCE_OHM,
            )?,
            rc: self.rc_pair(resolver, path)?,
            cutoff_voltage_v: optional(
                resolver,
                path,
                "cutoff_voltage",
                self.cutoff_voltage.as_ref(),
                VOLTAGE_V,
            )?,
            ocv: self.ocv_table(resolver, path)?,
        })
    }

    /// The RC pair: both of its parameters, or neither.
    fn rc_pair(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Option<(f64, f64)>, EngineError> {
        let resistance = self.rc_resistance.as_ref();
        let capacitance = self.rc_capacitance.as_ref();
        let (Some(resistance), Some(capacitance)) = (resistance, capacitance) else {
            if resistance.is_some() || capacitance.is_some() {
                let reason = "give rc_resistance and rc_capacitance together";
                return Err(resolver.error(path.clone(), reason));
            }
            return Ok(None);
        };
        Ok(Some((
            positive(resolver, path, "rc_resistance", resistance, RESISTANCE_OHM)?,
            positive(resolver, path, "rc_capacitance", capacitance, CAPACITANCE_F)?,
        )))
    }

    /// The open-circuit voltage table: at least two points, states of charge rising strictly
    /// within 0 to 1, positive voltages.
    fn ocv_table(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Vec<(f64, f64)>, EngineError> {
        let table = path.key("ocv");
        if !(2..=MAX_OCV_POINTS).contains(&self.ocv.len()) {
            let reason = format!(
                "an open-circuit voltage table needs 2 to {MAX_OCV_POINTS} points; found {}",
                self.ocv.len()
            );
            return Err(resolver.error(table, reason));
        }
        let mut previous = f64::NEG_INFINITY;
        let mut points = Vec::with_capacity(self.ocv.len());
        for (index, point) in self.ocv.iter().enumerate() {
            let at = table.index(index);
            let soc = resolver.si(&at.key("soc"), &point.soc, PURE)?;
            if !((0.0..=1.0).contains(&soc) && soc > previous) {
                let reason = format!(
                    "states of charge rise strictly from 0 to 1; found {soc} after {previous}"
                );
                return Err(resolver.error(at.key("soc").key("value"), reason));
            }
            let voltage = positive(resolver, &at, "voltage", &point.voltage, VOLTAGE_V)?;
            points.push((soc, voltage));
            previous = soc;
        }
        Ok(points)
    }
}

/// Every entry of a table of motors or ESCs, by key.
///
/// # Errors
///
/// The first entry's error.
pub fn resolve_table<C, T>(
    table: &BTreeMap<String, C>,
    name: &str,
    resolver: &mut Resolver<'_>,
    resolve: impl Fn(&C, &mut Resolver<'_>, &FieldPath) -> Result<T, EngineError>,
) -> Result<BTreeMap<String, T>, EngineError> {
    let path = FieldPath::root().key(name);
    table
        .iter()
        .map(|(key, entry)| Ok((key.clone(), resolve(entry, resolver, &path.key(key))?)))
        .collect()
}
