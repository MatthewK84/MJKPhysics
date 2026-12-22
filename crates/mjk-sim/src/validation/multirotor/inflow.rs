//! The induced velocity: the dynamic inflow model, stepped to its steady state under the rotor's
//! thrust in climb, against momentum theory's closed form, Eq. (MR-1).

use mjk_aero::rotor::{InflowLoading, InflowStates, inflow_rate};

use super::vehicles::BladedRotor;
use super::{MultirotorError, Row};

/// The largest difference from the closed form, as a fraction of it.
pub const LIMIT: f64 = 1e-6;

/// The climb speeds, m/s.
pub const CLIMBS_M_S: [f64; 6] = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0];

/// The rotation of one step, rad.
const STEP_RAD: f64 = 0.1;

/// Steps to the steady state: over a hundred of its time constants.
const STEPS: u32 = 10_000;

/// The inflow ratio the steps start from.
const START: f64 = 0.01;

/// The induced velocity at one climb speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InflowPoint {
    /// The climb speed, m/s.
    pub climb_m_s: f64,
    /// Momentum theory's induced velocity, m/s.
    pub closed_form_m_s: f64,
    /// The dynamic inflow's steady state, m/s.
    pub simulated_m_s: f64,
}

/// A rotor's induced velocity from hover up.
#[derive(Clone, Debug, PartialEq)]
pub struct Inflow {
    /// The vehicle.
    pub vehicle: &'static str,
    /// One point per climb speed.
    pub points: Vec<InflowPoint>,
}

/// The induced velocity of an ideal rotor of hover induced velocity `hover_m_s` climbing at
/// `climb_m_s`, m/s, Eq. (MR-1).
#[must_use]
pub fn momentum_theory_m_s(hover_m_s: f64, climb_m_s: f64) -> f64 {
    let half = 0.5 * climb_m_s;
    libm::sqrt(half * half + hover_m_s * hover_m_s) - half
}

/// The hover induced velocity `√(T/(2ρA))` of `rotor`, m/s.
#[must_use]
pub fn hover_induced_m_s(rotor: &BladedRotor) -> f64 {
    libm::sqrt(rotor.thrust_n / (2.0 * rotor.density_kg_m3() * rotor.disk_m2()))
}

/// The uniform inflow of a rotor with `loading`, stepped until steady. A climb along the axis
/// has no rolling or pitching moment, so the sine and cosine states stay zero.
fn settled(loading: &InflowLoading) -> Result<f64, MultirotorError> {
    let mut states = InflowStates {
        uniform: START,
        ..InflowStates::default()
    };
    for _ in 0..STEPS {
        let rate = inflow_rate(&states, loading).map_err(MultirotorError::Rotor)?;
        states.uniform += STEP_RAD * rate.uniform;
    }
    Ok(states.uniform)
}

/// The induced velocity of `rotor`, carrying its share of the weight, at each of
/// [`CLIMBS_M_S`].
///
/// # Errors
///
/// A [`MultirotorError`] if the rotor or the inflow model refuses a condition.
pub fn inflow(rotor: &BladedRotor) -> Result<Inflow, MultirotorError> {
    let hover_m_s = hover_induced_m_s(rotor);
    let points = CLIMBS_M_S
        .iter()
        .map(|climb_m_s| {
            let speed = rotor
                .trimmed_rad_s(*climb_m_s)
                .map_err(MultirotorError::Rotor)?;
            let tip_m_s = speed * rotor.radius_m;
            let loading = InflowLoading {
                climb_ratio: climb_m_s / tip_m_s,
                thrust_coefficient: rotor.thrust_n
                    / (rotor.density_kg_m3() * rotor.disk_m2() * tip_m_s * tip_m_s),
                ..InflowLoading::default()
            };
            Ok(InflowPoint {
                climb_m_s: *climb_m_s,
                closed_form_m_s: momentum_theory_m_s(hover_m_s, *climb_m_s),
                simulated_m_s: tip_m_s * settled(&loading)?,
            })
        })
        .collect::<Result<Vec<_>, MultirotorError>>()?;
    Ok(Inflow {
        vehicle: rotor.vehicle,
        points,
    })
}

impl Inflow {
    /// The largest difference from the closed form, as a fraction of it.
    #[must_use]
    pub fn error(&self) -> f64 {
        self.points
            .iter()
            .map(|point| (point.simulated_m_s / point.closed_form_m_s - 1.0).abs())
            .fold(0.0, f64::max)
    }

    /// Its line of the table.
    #[must_use]
    pub fn row(&self) -> Row {
        let error = self.error();
        Row {
            topic: "Induced velocity",
            vehicle: self.vehicle,
            check: "Difference from momentum theory, 0 to 5 m/s climb",
            result: format!("{error:.1e}"),
            limit: format!("≤ {LIMIT:.0e}"),
            passed: error <= LIMIT,
        }
    }
}
