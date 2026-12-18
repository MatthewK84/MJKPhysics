//! The rotor-tiers study of [#23](https://github.com/MatthewK84/MJKPhysics/issues/23): the four
//! fidelity tiers of one rotor agree at the hover calibration point, and the sweeps show where
//! they part.
//!
//! The rotor is the example airframe's first, an APC Slow Flyer 10×4.7 from the UIUC geometry
//! and the E63 polars, with rigid blades. Its calibration point is sea level at the speed where
//! the blade element solve carries an equal share of the airframe's weight; tiers 0 and 1 are
//! generated there, Eqs. (ROTT-5) and (ROTT-6). A fifth series is tier 1 loaded from the UIUC
//! measurements at 4014 rpm, the run nearest the hover speed; it is reported beside the others
//! and is outside the check, since measurements need not agree with the model.
//!
//! The pass criterion, set before the comparison: at the calibration point each of tiers 0 to 3
//! gives thrust and torque within [`TOLERANCE`] of the calibration. Three sweeps follow, from
//! the calibration point: climb speed, edgewise speed, and rotor speed.

use mjk_aero::rotor::{
    AdvancePoint, AdvanceTable, Calibration, RelativeWind, RotorError, RotorModel, RotorTier,
};

use super::propeller::uiuc::{DIAMETER_M, RUNS};
use crate::config::{
    Airframe, Rotor, RotorModelError, hover_calibration, load_airframe, rotor_model, sea_level,
};

/// The example airframe, as the book shows it.
const EXAMPLE: &str = include_str!("../../../../airframes/example-quadrotor.toml");

/// The largest relative difference from the calibration that passes, for thrust and torque.
pub const TOLERANCE: f64 = 0.01;

/// Series: tiers 0 to 3, then tier 1 from the measurements.
pub const SERIES: usize = 5;

/// The series' names, as the tables and the plot write them.
pub const SERIES_NAMES: [&str; SERIES] =
    ["Tier 0", "Tier 1", "Tier 2", "Tier 3", "Tier 1, measured"];

/// Steps of each sweep.
pub const STEPS: u32 = 10;

/// The largest climb speed, m/s.
pub const MAX_CLIMB_M_S: f64 = 10.0;

/// The largest edgewise speed, m/s.
pub const MAX_EDGEWISE_M_S: f64 = 15.0;

/// The rotor speed's span about the calibration, as a fraction.
pub const SPEED_SPAN: f64 = 0.3;

/// A sweep: what changes from the calibration point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sweep {
    /// Axial speed into the rotor, from hover.
    Climb,
    /// Edgewise speed, from hover.
    Edgewise,
    /// Rotor speed about the calibration, in hover.
    Speed,
}

impl Sweep {
    /// Every sweep, in the order the study runs them.
    pub const ALL: [Self; 3] = [Self::Climb, Self::Edgewise, Self::Speed];

    /// What the sweep's axis shows, with its unit.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Climb => "Climb speed (m/s)",
            Self::Edgewise => "Edgewise speed (m/s)",
            Self::Speed => "Rotor speed / calibration",
        }
    }

    /// The sweep's value at step `step` of [`STEPS`].
    #[must_use]
    pub fn value(self, step: u32) -> f64 {
        let fraction = f64::from(step) / f64::from(STEPS);
        match self {
            Self::Climb => MAX_CLIMB_M_S * fraction,
            Self::Edgewise => MAX_EDGEWISE_M_S * fraction,
            Self::Speed => 1.0 - SPEED_SPAN + 2.0 * SPEED_SPAN * fraction,
        }
    }

    /// The rotor speed and wind at `value`, from the calibration speed.
    #[must_use]
    pub fn condition(self, value: f64, calibration_rad_s: f64) -> (f64, RelativeWind) {
        let still = RelativeWind {
            axial_m_s: 0.0,
            edgewise_m_s: 0.0,
        };
        match self {
            Self::Climb => (
                calibration_rad_s,
                RelativeWind {
                    axial_m_s: value,
                    ..still
                },
            ),
            Self::Edgewise => (
                calibration_rad_s,
                RelativeWind {
                    edgewise_m_s: value,
                    ..still
                },
            ),
            Self::Speed => (value * calibration_rad_s, still),
        }
    }
}

/// Every series' loads at one point of a sweep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweepPoint {
    /// The sweep's value.
    pub value: f64,
    /// Thrust of each series, N.
    pub thrust_n: [f64; SERIES],
    /// Torque of each series, N·m.
    pub torque_n_m: [f64; SERIES],
    /// Tier 3's H-force, N.
    pub h_force_n: f64,
    /// Whether the measured table was held at its first point.
    pub outside_measured: bool,
}

/// The whole study.
#[derive(Clone, Debug, PartialEq)]
pub struct RotorTiersStudy {
    /// The hover calibration.
    pub calibration: Calibration,
    /// Each series' loads at the calibration point.
    pub hover: SweepPoint,
    /// The sweeps, in the order of [`Sweep::ALL`].
    pub sweeps: Vec<(Sweep, Vec<SweepPoint>)>,
}

/// Why the study could not run.
#[derive(Clone, Debug, PartialEq)]
pub enum StudyError {
    /// The example airframe did not load.
    Airframe(String),
    /// A rotor model could not be built.
    Model(RotorModelError),
    /// A rotor model refused a condition.
    Rotor(RotorError),
}

impl core::fmt::Display for StudyError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Airframe(error) => f.write_str(error),
            Self::Model(error) => write!(f, "{error}"),
            Self::Rotor(error) => write!(f, "{error}"),
        }
    }
}

/// The example airframe and its first rotor.
fn example() -> Result<(Airframe, Rotor), StudyError> {
    let loaded = load_airframe("airframes/example-quadrotor.toml", EXAMPLE)
        .map_err(|error| StudyError::Airframe(error.to_string()))?;
    let rotor = loaded
        .airframe
        .rotors
        .first()
        .cloned()
        .ok_or_else(|| StudyError::Airframe("the example airframe has no rotors".to_owned()))?;
    Ok((loaded.airframe, rotor))
}

/// Tier 1 from the UIUC run at 4014 rpm.
///
/// # Errors
///
/// A [`RotorError`] only if the published run were malformed, which a test rules out.
pub fn measured_table() -> Result<AdvanceTable, RotorError> {
    let points: Vec<AdvancePoint> = RUNS
        .first()
        .map(|run| run.points)
        .unwrap_or_default()
        .iter()
        .map(|point| AdvancePoint {
            advance_ratio: point.advance_ratio,
            thrust_coefficient: point.thrust_coefficient,
            power_coefficient: point.power_coefficient,
        })
        .collect();
    AdvanceTable::new(&points, DIAMETER_M)
}

/// The five series' models.
fn models(airframe: &Airframe, rotor: &Rotor) -> Result<Vec<RotorModel>, StudyError> {
    let mut models = Vec::with_capacity(SERIES);
    for tier in RotorTier::ALL {
        let model = rotor_model(airframe, rotor, Some(tier)).map_err(StudyError::Model)?;
        let missing = RotorModelError::Missing {
            propeller: rotor.propeller.clone(),
            tier,
            field: "blade",
        };
        models.push(model.ok_or(StudyError::Model(missing))?);
    }
    models.push(RotorModel::Table(
        measured_table().map_err(StudyError::Rotor)?,
    ));
    Ok(models)
}

/// Every series at one condition.
fn point(
    models: &[RotorModel],
    rotor: &Rotor,
    value: f64,
    condition: (f64, RelativeWind),
) -> Result<SweepPoint, RotorError> {
    let air = sea_level();
    let mut point = SweepPoint {
        value,
        thrust_n: [0.0; SERIES],
        torque_n_m: [0.0; SERIES],
        h_force_n: 0.0,
        outside_measured: false,
    };
    let (speed_rad_s, wind) = condition;
    let slots = point.thrust_n.iter_mut().zip(point.torque_n_m.iter_mut());
    for (index, (model, (thrust, torque))) in models.iter().zip(slots).enumerate() {
        let loads = model.loads(speed_rad_s, wind, rotor.spin.sense(), &air)?;
        (*thrust, *torque) = (loads.thrust_n, loads.torque_n_m);
        if index == 3 {
            point.h_force_n = loads.h_force_n;
        }
        if index == 4 {
            point.outside_measured = loads.validity.outside_table;
        }
    }
    Ok(point)
}

/// The study: the calibration, the hover point and the three sweeps.
///
/// # Errors
///
/// A [`StudyError`] only if the example airframe or the published data were malformed, which
/// tests rule out.
pub fn rotor_tiers_study() -> Result<RotorTiersStudy, StudyError> {
    let (airframe, rotor) = example()?;
    let calibration = hover_calibration(&airframe, &rotor)
        .map_err(StudyError::Model)?
        .ok_or_else(|| StudyError::Airframe("the example rotor has no blades".to_owned()))?;
    let models = models(&airframe, &rotor)?;
    let speed = calibration.speed_rad_s;
    let hover = point(&models, &rotor, 0.0, Sweep::Climb.condition(0.0, speed))
        .map_err(StudyError::Rotor)?;
    let mut sweeps = Vec::with_capacity(Sweep::ALL.len());
    for sweep in Sweep::ALL {
        let points = (0..=STEPS)
            .map(|step| {
                let value = sweep.value(step);
                point(&models, &rotor, value, sweep.condition(value, speed))
            })
            .collect::<Result<Vec<_>, _>>()
            .map_err(StudyError::Rotor)?;
        sweeps.push((sweep, points));
    }
    Ok(RotorTiersStudy {
        calibration,
        hover,
        sweeps,
    })
}

/// Each series' relative difference from the calibration at hover: thrust and torque.
#[must_use]
pub fn hover_differences(study: &RotorTiersStudy) -> [(f64, f64); SERIES] {
    let reference = study.calibration.performance;
    let mut differences = [(0.0, 0.0); SERIES];
    let values = study.hover.thrust_n.iter().zip(study.hover.torque_n_m);
    for (slot, (thrust, torque)) in differences.iter_mut().zip(values) {
        *slot = (
            thrust / reference.thrust_n - 1.0,
            torque / reference.torque_n_m - 1.0,
        );
    }
    differences
}

/// True if tiers 0 to 3 agree with the calibration within [`TOLERANCE`].
#[must_use]
pub fn passed(study: &RotorTiersStudy) -> bool {
    hover_differences(study)
        .iter()
        .take(4)
        .all(|(thrust, torque)| thrust.abs() <= TOLERANCE && torque.abs() <= TOLERANCE)
}

/// The largest difference of each series' thrust from tier 3's over a sweep, as a fraction of
/// the calibration thrust.
#[must_use]
pub fn divergence(points: &[SweepPoint], hover_thrust_n: f64) -> [f64; SERIES] {
    let mut largest = [0.0_f64; SERIES];
    for point in points {
        let reference = point.thrust_n.get(3).copied().unwrap_or(f64::NAN);
        for (slot, thrust) in largest.iter_mut().zip(point.thrust_n) {
            *slot = slot.max(((thrust - reference) / hover_thrust_n).abs());
        }
    }
    largest
}

mod report;

pub use report::{markdown, svg};
