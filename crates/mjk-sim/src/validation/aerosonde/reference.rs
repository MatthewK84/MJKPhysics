//! The reference's numbers, from the file beside this one, which says where they come from.

use serde::Deserialize;

use super::AerosondeError;

/// A row for each of u, v, w, p, q, r, roll and pitch: m/s, rad/s and rad.
pub type Row = [f64; 8];

/// A steady flight and the linear model about it.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Flight {
    /// Its name.
    pub name: String,
    /// Airspeed, m/s.
    pub airspeed_m_s: f64,
    /// Climb, degrees.
    pub climb_deg: f64,
    /// Radius of the turn to the right, m; none for straight flight.
    pub turn_radius_m: Option<f64>,
    /// The state.
    pub state: Row,
    /// Elevator, aileron and rudder, rad, and throttle.
    pub controls: [f64; 4],
    /// The state matrix, by row.
    pub a: Vec<Row>,
    /// The input matrix, by row.
    pub b: Vec<[f64; 4]>,
    /// The eigenvalues of `a`, real and imaginary part, 1/s.
    pub eigenvalues: Vec<[f64; 2]>,
}

/// The flight after one control is moved up, down and back.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Doublet {
    /// The control: Elevator, Aileron or Rudder.
    pub name: String,
    /// How far it moves either way, rad.
    pub size_rad: f64,
    /// The state every [`super::SAMPLE_S`], the first at 0 s.
    pub states: Vec<Row>,
}

/// Every number of the reference.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Reference {
    /// The steady flights; the doublets begin in the first.
    pub flights: Vec<Flight>,
    /// The doublets.
    pub doublets: Vec<Doublet>,
}

impl Reference {
    /// The numbers the study compares with.
    ///
    /// # Errors
    ///
    /// [`AerosondeError::Reference`] if the file does not read.
    pub fn published() -> Result<Self, AerosondeError> {
        Self::read(include_str!("reference.toml"))
    }

    /// The numbers in `text`.
    ///
    /// # Errors
    ///
    /// [`AerosondeError::Reference`] if it does not read.
    pub fn read(text: &str) -> Result<Self, AerosondeError> {
        toml::from_str(text).map_err(|error| AerosondeError::Reference(error.message().to_owned()))
    }
}
