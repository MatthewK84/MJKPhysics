//! The `[wind]` table of a scenario ([#54](https://github.com/MatthewK84/MJKPhysics/issues/54)):
//! the steady wind, the turbulence and the gusts the vehicle flies in.

use mjk_core::{EngineError, FieldPath};
use mjk_env::wind::{
    FT_M, Gust, GustShape, Profile, Spectrum, SteadyWind, Turbulence, TurbulenceData, WindError,
    WindField,
};
use mjk_math::Vec3;
use serde::Deserialize;

use super::airframe::Airframe;
use super::scenario::tick_within;
use crate::validation::determinism::PHYSICS_HZ;

/// The height at which weather reports give the wind, m.
pub const REPORTED_M: f64 = 10.0;

/// The height of the wind that sets the turbulence's intensity, m: 20 ft.
const W20_M: f64 = 20.0 * FT_M;

/// A `[wind]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WindConfig {
    /// The speed at the reference height, m/s.
    pub speed_m_s: f64,
    /// The direction the wind comes from, degrees clockwise from north.
    pub from_deg: f64,
    /// The height the speed is given at, m; [`REPORTED_M`] if absent.
    pub reference_height_m: Option<f64>,
    /// How the speed grows with height; the same at every height if absent.
    pub profile: Option<ProfileConfig>,
    /// Turbulence; none if absent.
    pub turbulence: Option<TurbulenceConfig>,
    /// Discrete gusts.
    #[serde(default)]
    pub gusts: Vec<GustConfig>,
}

/// How the wind grows with height: one key naming the law.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum ProfileConfig {
    /// The logarithmic law.
    Log {
        /// The roughness length of the ground, m.
        roughness_m: f64,
    },
    /// A power of the height.
    Power {
        /// The exponent, 0 to 1.
        exponent: f64,
    },
}

/// A `[wind.turbulence]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TurbulenceConfig {
    /// `dryden` or `von-karman`.
    pub spectrum: String,
    /// The wind at 20 ft that sets the intensity, m/s; the steady wind's there if absent.
    pub w20_m_s: Option<f64>,
}

/// A gust: one key naming its shape.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum GustConfig {
    /// Rises and stays.
    Step(GustTable),
    /// Rises and falls.
    Pulse(GustTable),
}

/// What every gust has.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GustTable {
    /// When the vehicle meets it, s.
    pub time_s: f64,
    /// Its peak velocity: north, east, down, m/s.
    pub velocity_m_s: [f64; 3],
    /// The air crossed until its peak, m.
    pub length_m: f64,
}

/// A scenario's wind, checked.
#[derive(Clone, Debug, PartialEq)]
pub struct Wind {
    /// The steady wind.
    pub steady: SteadyWind,
    /// The turbulence's spectrum, and the wind at 20 ft that sets its intensity, m/s.
    pub turbulence: Option<(Spectrum, f64)>,
    /// The gusts.
    pub gusts: Vec<Gust>,
}

impl Wind {
    /// The wind along the flight of an aircraft of `span_m`, from the master `seed`.
    ///
    /// # Errors
    ///
    /// A [`WindError`] if there is turbulence and the span is too small for its filters.
    pub fn field(&self, span_m: f64, seed: u64) -> Result<WindField, WindError> {
        let turbulence = self
            .turbulence
            .map(|(spectrum, w20_m_s)| {
                Turbulence::new(TurbulenceData {
                    spectrum,
                    w20_m_s,
                    span_m,
                    physics_hz: PHYSICS_HZ,
                    seed,
                })
            })
            .transpose()?;
        let dt_s = 1.0 / f64::from(PHYSICS_HZ);
        Ok(WindField::new(
            self.steady,
            turbulence,
            self.gusts.clone(),
            dt_s,
        ))
    }
}

/// The width of the air a multirotor averages over, m: twice the distance from its center of
/// mass to the farthest blade tip.
#[must_use]
pub fn rotor_span_m(airframe: &Airframe) -> f64 {
    let cg_m = airframe.mass.cg_m();
    let reaches = airframe.rotors.iter().map(|rotor| {
        let propeller = airframe.propellers.get(&rotor.propeller);
        let diameter_m = propeller.map_or(0.0, |propeller| propeller.diameter_m);
        2.0 * (rotor.position_m - cg_m).norm() + diameter_m
    });
    reaches.fold(0.0, f64::max)
}

/// The table's own path.
fn table() -> FieldPath {
    FieldPath::root().key("wind")
}

/// An error at `path` for a value the wind models refuse.
fn refused(document: &str, path: FieldPath, error: &WindError) -> EngineError {
    let reason = match error {
        WindError::Value { value, need, .. } => format!("must be {need}; found {value}"),
        WindError::Rate { .. } => error.to_string(),
    };
    EngineError::config(document, path, reason)
}

impl WindConfig {
    /// The wind, checked, in a run of `duration_s`.
    ///
    /// # Errors
    ///
    /// An [`EngineError::Config`] naming the field that cannot be used.
    pub(super) fn resolve(&self, document: &str, duration_s: f64) -> Result<Wind, EngineError> {
        let steady = self.steady(document)?;
        let turbulence = self
            .turbulence
            .as_ref()
            .map(|config| turbulence(document, config, &steady))
            .transpose()?;
        let gusts = self
            .gusts
            .iter()
            .enumerate()
            .map(|(index, config)| gust(document, index, config, duration_s))
            .collect::<Result<_, _>>()?;
        Ok(Wind {
            steady,
            turbulence,
            gusts,
        })
    }

    fn steady(&self, document: &str) -> Result<SteadyWind, EngineError> {
        let profile = match self.profile {
            None => Profile::Uniform,
            Some(ProfileConfig::Log { roughness_m }) => Profile::Log { roughness_m },
            Some(ProfileConfig::Power { exponent }) => Profile::Power { exponent },
        };
        let from_rad = self.from_deg.to_radians();
        let reference_m = self.reference_height_m.unwrap_or(REPORTED_M);
        SteadyWind::new(self.speed_m_s, from_rad, reference_m, profile).map_err(|error| {
            let at = match error {
                WindError::Value { name, .. } => match name {
                    "wind direction" => table().key("from_deg"),
                    "reference height" => table().key("reference_height_m"),
                    "roughness length" => table().key("profile").key("log").key("roughness_m"),
                    "wind profile exponent" => table().key("profile").key("power").key("exponent"),
                    _ => table().key("speed_m_s"),
                },
                WindError::Rate { .. } => table(),
            };
            refused(document, at, &error)
        })
    }
}

fn turbulence(
    document: &str,
    config: &TurbulenceConfig,
    steady: &SteadyWind,
) -> Result<(Spectrum, f64), EngineError> {
    let path = table().key("turbulence");
    let spectrum = match config.spectrum.as_str() {
        "dryden" => Spectrum::Dryden,
        "von-karman" => Spectrum::VonKarman,
        other => {
            let reason = format!("unknown spectrum `{other}`; expected dryden, von-karman");
            return Err(EngineError::config(document, path.key("spectrum"), reason));
        }
    };
    let w20_m_s = config.w20_m_s.unwrap_or_else(|| steady.speed_m_s(W20_M));
    if !(w20_m_s.is_finite() && w20_m_s >= 0.0) {
        let reason = format!("must be zero or more; found {w20_m_s}");
        return Err(EngineError::config(document, path.key("w20_m_s"), reason));
    }
    Ok((spectrum, w20_m_s))
}

fn gust(
    document: &str,
    index: usize,
    config: &GustConfig,
    duration_s: f64,
) -> Result<Gust, EngineError> {
    let (shape, name, values) = match config {
        GustConfig::Step(values) => (GustShape::Step, "step", values),
        GustConfig::Pulse(values) => (GustShape::Pulse, "pulse", values),
    };
    let path = table().key("gusts").index(index).key(name);
    tick_within(document, &path.key("time_s"), values.time_s, duration_s)?;
    let peak_m_s = Vec3::from_array(values.velocity_m_s);
    Gust::new(values.time_s, peak_m_s, values.length_m, shape).map_err(|error| {
        let field = match error {
            WindError::Value {
                name: "gust length",
                ..
            } => "length_m",
            _ => "velocity_m_s",
        };
        refused(document, path.key(field), &error)
    })
}
