//! A propeller's rotor model ([#23](https://github.com/MatthewK84/MJKPhysics/issues/23)): which
//! fidelity tier it runs at, and the data each tier needs.
//!
//! A `[propellers.<key>]` entry may name a `model`: `coefficients` (tier 0), `table` (tier 1),
//! `bemt` (tier 2) or `bemt-oblique` (tier 3). Tiers 2 and 3 need the `blade`: its stations and
//! a built-in airfoil. Tier 0 uses the `coefficients` if given, and tier 1 the `table`; without
//! them, both are generated from the blade at the hover calibration point: sea level, each rotor
//! carrying an equal share of the weight. A `flap` hinge gives tier 3 flapping blades. A run may
//! override the tier, [`rotor_model`].

use std::fmt;

use mjk_aero::rotor::{
    AdvancePoint, AdvancePolynomials, AdvanceTable, Blade, Calibration, FlapHinge, Losses,
    MAX_STATIONS, Polar, Propeller as BladedPropeller, QuadraticCoefficients, RotorError,
    RotorModel, RotorTier, Station, advance_table, calibrate,
};
use mjk_core::{EngineError, FieldPath};
use mjk_env::{Air, Atmosphere, G0_M_S2};
use serde::{Deserialize, Serialize};

use super::airframe::Airframe;
use super::inflow::InflowKind;
use super::parameter::{Parameter, Resolver};
use super::rotors::{Propeller, Rotor, positive};
use super::units::quantities::{ANGLE_RAD, PURE, THRUST_COEFFICIENT, TORQUE_COEFFICIENT};
use crate::airfoils;

/// Equal annuli a blade is divided into.
pub const BLADE_ANNULI: usize = 40;

/// The largest advance ratio of a generated table.
pub const GENERATED_MAX_ADVANCE_RATIO: f64 = 1.0;

/// Points of a generated table, evenly spaced from 0 to [`GENERATED_MAX_ADVANCE_RATIO`].
pub const GENERATED_TABLE_POINTS: usize = 41;

/// Tier 0's coefficients as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CoefficientsConfig {
    /// `k_T`: thrust over speed squared.
    pub thrust: Parameter<f64>,
    /// `k_Q`: torque over speed squared.
    pub torque: Parameter<f64>,
}

/// One point of tier 1's table as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct AdvancePointConfig {
    /// `J = V/(nD)`.
    pub advance_ratio: Parameter<f64>,
    /// `C_T = T/(ρn²D⁴)`.
    pub thrust_coefficient: Parameter<f64>,
    /// `C_P = P/(ρn³D⁵)`.
    pub power_coefficient: Parameter<f64>,
}

/// Coefficients as polynomials in the advance ratio `J = V/(nD)`, as written: the constant term
/// first, up to `J³`.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PolynomialsConfig {
    /// Of `C_T = T/(ρn²D⁴)`.
    pub thrust: Parameter<[f64; 4]>,
    /// Of `C_Q = Q/(ρn²D⁵)`.
    pub torque: Parameter<[f64; 4]>,
}

impl PolynomialsConfig {
    /// The polynomials.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for a bad parameter, or a propeller without thrust or torque when
    /// it stands still in the air.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<AdvancePolynomials, EngineError> {
        let mut read = |field: &str, terms: &Parameter<[f64; 4]>| {
            let at = path.key(field);
            let read = resolver.si(&at, terms, PURE)?;
            if read.first().is_some_and(|constant| *constant > 0.0) {
                return Ok(read);
            }
            let reason = "the constant term must be positive";
            Err(resolver.error(at.key("value").index(0), reason))
        };
        Ok(AdvancePolynomials {
            thrust: read("thrust", &self.thrust)?,
            torque: read("torque", &self.torque)?,
        })
    }
}

/// One station of a blade as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct StationConfig {
    /// Radius over the tip radius, r/R.
    pub radius_ratio: Parameter<f64>,
    /// Chord over the tip radius, c/R.
    pub chord_ratio: Parameter<f64>,
    /// The chord line's angle to the plane of rotation.
    pub twist: Parameter<f64>,
}

/// A propeller's blades as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BladeConfig {
    /// A built-in airfoil, used at every station, such as `"e63"`.
    pub airfoil: String,
    /// The stations, root to tip. Required; a missing list reads as empty, so the error names
    /// the field.
    #[serde(default)]
    pub stations: Vec<StationConfig>,
}

/// An equivalent flap hinge as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct FlapConfig {
    /// Lock number, `γ = ρ·a·c·R⁴/I_b`.
    pub lock_number: Parameter<f64>,
    /// Flap frequency over the rotor speed, at least 1.
    pub frequency_ratio: Parameter<f64>,
}

/// A propeller's blades: a built-in airfoil and the stations.
#[derive(Clone, Debug, PartialEq)]
pub struct BladeGeometry {
    /// The airfoil's name.
    pub airfoil: String,
    /// The stations, root to tip.
    pub stations: Vec<Station>,
}

/// What a propeller's rotor model is made from, in SI units.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelData {
    /// The tier named in the file.
    pub tier: Option<RotorTier>,
    /// Tier 0's coefficients.
    pub coefficients: Option<QuadraticCoefficients>,
    /// Tier 1's table.
    pub table: Option<AdvanceTable>,
    /// Polynomials in the advance ratio.
    pub polynomials: Option<AdvancePolynomials>,
    /// The blades.
    pub blade: Option<BladeGeometry>,
    /// The flap hinge.
    pub flap: Option<FlapHinge>,
    /// How the induced flow follows the loads.
    pub inflow: Option<InflowKind>,
}

/// The rotor-model fields of a `[propellers.<key>]` entry.
pub struct ModelFields<'a> {
    /// `model`.
    pub model: Option<&'a str>,
    /// `coefficients`.
    pub coefficients: Option<&'a CoefficientsConfig>,
    /// `table`.
    pub table: &'a [AdvancePointConfig],
    /// `polynomials`.
    pub polynomials: Option<&'a PolynomialsConfig>,
    /// `blade`.
    pub blade: Option<&'a BladeConfig>,
    /// `flap`.
    pub flap: Option<&'a FlapConfig>,
    /// `inflow`.
    pub inflow: Option<&'a str>,
}

impl ModelFields<'_> {
    /// The fields in SI units, checked against each other.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] naming the field at fault: an unknown model or airfoil, a bad
    /// parameter, a table or blade the rotor models refuse, or a model without the data it
    /// needs.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
        diameter_m: f64,
        blades: u32,
    ) -> Result<ModelData, EngineError> {
        let data = ModelData {
            tier: self.tier(resolver, path)?,
            coefficients: self.coefficients(resolver, path)?,
            table: table(resolver, path, self.table, diameter_m)?,
            polynomials: self
                .polynomials
                .map(|given| given.resolve(resolver, &path.key("polynomials")))
                .transpose()?,
            blade: self
                .blade
                .map(|blade| blade.resolve(resolver, &path.key("blade"), diameter_m, blades))
                .transpose()?,
            flap: self
                .flap
                .map(|flap| flap.resolve(resolver, &path.key("flap")))
                .transpose()?,
            inflow: self
                .inflow
                .map(InflowKind::named)
                .transpose()
                .map_err(|reason| resolver.error(path.key("inflow"), reason))?,
        };
        check_needs(resolver, path, &data)?;
        Ok(data)
    }

    fn tier(
        &self,
        resolver: &Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Option<RotorTier>, EngineError> {
        let Some(name) = self.model else {
            return Ok(None);
        };
        RotorTier::named(name).map(Some).ok_or_else(|| {
            let names: Vec<&str> = RotorTier::ALL.iter().map(|tier| tier.name()).collect();
            let reason = format!("unknown model `{name}`; expected {}", names.join(", "));
            resolver.error(path.key("model"), reason)
        })
    }

    fn coefficients(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Option<QuadraticCoefficients>, EngineError> {
        let Some(config) = self.coefficients else {
            return Ok(None);
        };
        let at = path.key("coefficients");
        let thrust = positive(resolver, &at, "thrust", &config.thrust, THRUST_COEFFICIENT)?;
        let torque = positive(resolver, &at, "torque", &config.torque, TORQUE_COEFFICIENT)?;
        QuadraticCoefficients::new(thrust, torque)
            .map(Some)
            .map_err(|error| resolver.error(at, error.to_string()))
    }
}

/// Tier 1's table, if one is written.
fn table(
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
    points: &[AdvancePointConfig],
    diameter_m: f64,
) -> Result<Option<AdvanceTable>, EngineError> {
    if points.is_empty() {
        return Ok(None);
    }
    let at = path.key("table");
    let mut read = Vec::with_capacity(points.len());
    for (index, point) in points.iter().enumerate() {
        let here = at.index(index);
        read.push(AdvancePoint {
            advance_ratio: resolver.si(&here.key("advance_ratio"), &point.advance_ratio, PURE)?,
            thrust_coefficient: resolver.si(
                &here.key("thrust_coefficient"),
                &point.thrust_coefficient,
                PURE,
            )?,
            power_coefficient: resolver.si(
                &here.key("power_coefficient"),
                &point.power_coefficient,
                PURE,
            )?,
        });
    }
    AdvanceTable::new(&read, diameter_m)
        .map(Some)
        .map_err(|error| match error {
            RotorError::TablePoint { index } => {
                let reason = "advance ratios rise strictly from point to point";
                resolver.error(at.index(index).key("advance_ratio").key("value"), reason)
            }
            other => resolver.error(at, other.to_string()),
        })
}

impl BladeConfig {
    /// The blades in SI units, checked by building them.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for an unknown airfoil, a bad parameter, or stations the blade
    /// model refuses.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
        diameter_m: f64,
        blades: u32,
    ) -> Result<BladeGeometry, EngineError> {
        if airfoils::rows(&self.airfoil).is_none() {
            let reason = format!(
                "unknown airfoil `{}`; built in: {}",
                self.airfoil,
                airfoils::NAMES.join(", ")
            );
            return Err(resolver.error(path.key("airfoil"), reason));
        }
        let at = path.key("stations");
        if !(2..=MAX_STATIONS).contains(&self.stations.len()) {
            let reason = format!(
                "a blade needs 2 to {MAX_STATIONS} stations; found {}",
                self.stations.len()
            );
            return Err(resolver.error(at, reason));
        }
        let mut stations = Vec::with_capacity(self.stations.len());
        for (index, station) in self.stations.iter().enumerate() {
            stations.push(station.resolve(resolver, &at.index(index))?);
        }
        let geometry = BladeGeometry {
            airfoil: self.airfoil.clone(),
            stations,
        };
        blade(&geometry, diameter_m, blades).map_err(|error| match error {
            RotorError::Station { index } => {
                let reason = "radius ratios rise strictly within (0, 1]";
                resolver.error(at.index(index).key("radius_ratio").key("value"), reason)
            }
            other => resolver.error(path.clone(), other.to_string()),
        })?;
        Ok(geometry)
    }
}

impl StationConfig {
    fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Station, EngineError> {
        Ok(Station {
            radius_ratio: positive(resolver, path, "radius_ratio", &self.radius_ratio, PURE)?,
            chord_ratio: positive(resolver, path, "chord_ratio", &self.chord_ratio, PURE)?,
            twist_rad: resolver.si(&path.key("twist"), &self.twist, ANGLE_RAD)?,
        })
    }
}

impl FlapConfig {
    /// The hinge.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] for a bad parameter or a hinge the flapping model refuses.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<FlapHinge, EngineError> {
        let lock = resolver.si(&path.key("lock_number"), &self.lock_number, PURE)?;
        let ratio = resolver.si(&path.key("frequency_ratio"), &self.frequency_ratio, PURE)?;
        FlapHinge::new(lock, ratio).map_err(|error| resolver.error(path.clone(), error.to_string()))
    }
}

/// A named model has what it needs, and a flap hinge has blades to hinge.
fn check_needs(
    resolver: &Resolver<'_>,
    path: &FieldPath,
    data: &ModelData,
) -> Result<(), EngineError> {
    if data.flap.is_some() && data.blade.is_none() {
        return Err(resolver.error(path.key("flap"), "a flap hinge needs a `blade`"));
    }
    if data.inflow == Some(InflowKind::Dynamic) {
        check_dynamic(resolver, path, data)?;
    }
    let Some(tier) = data.tier else {
        return Ok(());
    };
    match missing(data, tier) {
        Some(field) => {
            let reason = format!("missing: the `{}` model needs it", tier.name());
            Err(resolver.error(path.key(field), reason))
        }
        None => Ok(()),
    }
}

/// `dynamic` inflow needs blades, and tier 3 if the propeller names a tier.
fn check_dynamic(
    resolver: &Resolver<'_>,
    path: &FieldPath,
    data: &ModelData,
) -> Result<(), EngineError> {
    let at = path.key("inflow");
    if data.blade.is_none() {
        return Err(resolver.error(at, "`dynamic` inflow needs a `blade`"));
    }
    match data.tier {
        None | Some(RotorTier::BemtOblique) => Ok(()),
        Some(tier) => {
            let reason = needs_oblique(tier);
            Err(resolver.error(at, reason))
        }
    }
}

/// Why `tier` cannot have dynamic inflow.
pub fn needs_oblique(tier: RotorTier) -> String {
    let needed = RotorTier::BemtOblique.name();
    format!(
        "`dynamic` inflow needs the `{needed}` model, not `{}`",
        tier.name()
    )
}

/// The field a tier needs and the data lacks, if any: tiers 0 and 1 need their own data or the
/// blades to generate it from, tiers 2 and 3 the blades.
fn missing(data: &ModelData, tier: RotorTier) -> Option<&'static str> {
    if data.blade.is_some() {
        return None;
    }
    match tier {
        RotorTier::Coefficients => data.coefficients.is_none().then_some("coefficients"),
        RotorTier::Table => data.table.is_none().then_some("table"),
        RotorTier::Bemt | RotorTier::BemtOblique => Some("blade"),
    }
}

/// The blades of `geometry` on a propeller of `diameter_m`, with both of Prandtl's losses.
fn blade(geometry: &BladeGeometry, diameter_m: f64, blades: u32) -> Result<Blade, RotorError> {
    let losses = Losses {
        tip: true,
        root: true,
    };
    Blade::new(
        0.5 * diameter_m,
        blades,
        &geometry.stations,
        BLADE_ANNULI,
        losses,
    )
}

/// Why a rotor's model could not be built.
#[derive(Clone, Debug, PartialEq)]
pub enum RotorModelError {
    /// The tier needs data the propeller does not have.
    Missing {
        /// The propeller's key in `[propellers]`.
        propeller: String,
        /// The tier.
        tier: RotorTier,
        /// The field it needs.
        field: &'static str,
    },
    /// Dynamic inflow at a tier other than 3, or with no tier named.
    Inflow {
        /// The propeller's key in `[propellers]`.
        propeller: String,
        /// The tier, if one is named.
        tier: Option<RotorTier>,
    },
    /// The rotor model refused the propeller's data, or found no calibration point.
    Rotor {
        /// The propeller's key in `[propellers]`.
        propeller: String,
        /// What is wrong.
        error: RotorError,
    },
}

impl fmt::Display for RotorModelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Missing {
                propeller,
                tier,
                field,
            } => write!(
                f,
                "propeller `{propeller}`: the `{}` model needs `{field}`",
                tier.name()
            ),
            Self::Inflow { propeller, tier } => {
                let reason = tier.map_or_else(
                    || "`dynamic` inflow needs the `bemt-oblique` model, and none is named".into(),
                    needs_oblique,
                );
                write!(f, "propeller `{propeller}`: {reason}")
            }
            Self::Rotor { propeller, error } => write!(f, "propeller `{propeller}`: {error}"),
        }
    }
}

/// Sea-level standard air, where rotors are calibrated.
#[must_use]
pub fn sea_level() -> Air {
    Atmosphere::standard().at(0.0).unwrap_or(Air {
        temperature_k: f64::NAN,
        pressure_pa: f64::NAN,
        density_kg_m3: f64::NAN,
        speed_of_sound_m_s: f64::NAN,
        dynamic_viscosity_pa_s: f64::NAN,
    })
}

/// The rotor's propeller and its key.
fn propeller_of<'a>(airframe: &'a Airframe, rotor: &Rotor) -> Option<(&'a String, &'a Propeller)> {
    airframe.propellers.get_key_value(&rotor.propeller)
}

/// The blade element model of a propeller, with its flap hinge, if it has blades.
///
/// # Errors
///
/// A [`RotorError`] if the blades or the airfoil's polar are refused.
pub fn bladed_propeller(propeller: &Propeller) -> Result<Option<BladedPropeller>, RotorError> {
    let Some(geometry) = propeller.model.blade.as_ref() else {
        return Ok(None);
    };
    let blade = blade(geometry, propeller.diameter_m, propeller.blades)?;
    let rows = airfoils::rows(&geometry.airfoil).unwrap_or_default();
    let polar = Polar::new(&rows, blade.radius_m() / blade.chord_three_quarters_m())?;
    let bladed = BladedPropeller::new(blade, polar);
    Ok(Some(match propeller.model.flap {
        Some(hinge) => bladed.with_flap_hinge(hinge),
        None => bladed,
    }))
}

/// The hover thrust of one rotor: an equal share of the weight at standard gravity, N.
#[must_use]
pub fn hover_thrust_n(airframe: &Airframe) -> f64 {
    let rotors = u32::try_from(airframe.rotors.len()).unwrap_or(u32::MAX);
    airframe.mass.mass_kg() * G0_M_S2 / f64::from(rotors)
}

/// The rotor's hover calibration at sea level, or `None` if its propeller has no blades.
///
/// # Errors
///
/// A [`RotorModelError`] if the blades are refused or never carry the hover thrust.
pub fn hover_calibration(
    airframe: &Airframe,
    rotor: &Rotor,
) -> Result<Option<Calibration>, RotorModelError> {
    let Some((key, propeller)) = propeller_of(airframe, rotor) else {
        return Ok(None);
    };
    let refused = |error| RotorModelError::Rotor {
        propeller: key.clone(),
        error,
    };
    let Some(bladed) = bladed_propeller(propeller).map_err(refused)? else {
        return Ok(None);
    };
    calibrate(&bladed, hover_thrust_n(airframe), &sea_level())
        .map(Some)
        .map_err(refused)
}

/// The rotor's model at `tier`, or at the tier its propeller names if `tier` is `None`; `None`
/// if neither names one. Tiers 0 and 1 without their own data are generated from the blades at
/// the hover calibration, [`hover_calibration`].
///
/// # Errors
///
/// A [`RotorModelError`] if the propeller lacks the data the tier needs, or the rotor model
/// refuses it.
pub fn rotor_model(
    airframe: &Airframe,
    rotor: &Rotor,
    tier: Option<RotorTier>,
) -> Result<Option<RotorModel>, RotorModelError> {
    let Some((key, propeller)) = propeller_of(airframe, rotor) else {
        return Ok(None);
    };
    let Some(tier) = tier.or(propeller.model.tier) else {
        return Ok(None);
    };
    let own = match tier {
        RotorTier::Coefficients => propeller.model.coefficients.map(RotorModel::Coefficients),
        RotorTier::Table => propeller.model.table.map(RotorModel::Table),
        RotorTier::Bemt | RotorTier::BemtOblique => None,
    };
    if own.is_some() {
        return Ok(own);
    }
    let refused = |error| RotorModelError::Rotor {
        propeller: key.clone(),
        error,
    };
    let Some(bladed) = bladed_propeller(propeller).map_err(refused)? else {
        let field = missing(&propeller.model, tier).unwrap_or("blade");
        return Err(RotorModelError::Missing {
            propeller: key.clone(),
            tier,
            field,
        });
    };
    from_blades(airframe, &bladed, tier)
        .map(Some)
        .map_err(refused)
}

/// The model at `tier` from the blades, tiers 0 and 1 at the hover calibration.
fn from_blades(
    airframe: &Airframe,
    bladed: &BladedPropeller,
    tier: RotorTier,
) -> Result<RotorModel, RotorError> {
    let air = sea_level();
    match tier {
        RotorTier::Bemt => Ok(RotorModel::Bemt(*bladed)),
        RotorTier::BemtOblique => Ok(RotorModel::BemtOblique(*bladed)),
        RotorTier::Coefficients => {
            let calibration = calibrate(bladed, hover_thrust_n(airframe), &air)?;
            Ok(RotorModel::Coefficients(calibration.coefficients()?))
        }
        RotorTier::Table => {
            let calibration = calibrate(bladed, hover_thrust_n(airframe), &air)?;
            Ok(RotorModel::Table(advance_table(
                bladed,
                calibration.speed_rad_s,
                &air,
                GENERATED_MAX_ADVANCE_RATIO,
                GENERATED_TABLE_POINTS,
            )?))
        }
    }
}
