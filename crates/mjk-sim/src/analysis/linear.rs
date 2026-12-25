//! Small motions about a steady flight
//! ([#48](https://github.com/MatthewK84/MJKPhysics/issues/48)), Eqs. (LIN-1) to (LIN-3): the
//! linear model of a fixed-wing aircraft about a trim, and its longitudinal and lateral parts.

use libm::{cos, sin};
use mjk_aero::fixed_wing::Deflections;
use mjk_aero::propulsion::{MotorSpeed, PowerState};
use mjk_core::EngineError;
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState};
use mjk_math::{Body, DenseMatrix, EulerAngles, Rotation, Vec3};

use super::jacobian::{STEP, jacobian};
use super::rates::body_rates;
use super::trim::{SPEED_SCALE_RAD_S, Trim};
use crate::flight::fixed_wing::{FixedWingPlant, FixedWingState, HeldInputs, Servos, SpeedTier};

/// A state of the linear model, in body axes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StateName {
    /// Forward velocity, m/s.
    U,
    /// Velocity to the right, m/s.
    V,
    /// Velocity down, m/s.
    W,
    /// Roll rate, rad/s.
    P,
    /// Pitch rate, rad/s.
    Q,
    /// Yaw rate, rad/s.
    R,
    /// Roll, rad.
    Roll,
    /// Pitch, rad.
    Pitch,
    /// The propeller's speed, rad/s, where it is a state.
    Propeller,
}

/// Every state, in the order of the model's rows.
const STATES: [StateName; 9] = [
    StateName::U,
    StateName::V,
    StateName::W,
    StateName::P,
    StateName::Q,
    StateName::R,
    StateName::Roll,
    StateName::Pitch,
    StateName::Propeller,
];

/// The states of motion within the plane of symmetry, in the order of the literature.
const LONGITUDINAL: [StateName; 5] = [
    StateName::U,
    StateName::W,
    StateName::Q,
    StateName::Pitch,
    StateName::Propeller,
];

/// The states of motion out of it.
const LATERAL: [StateName; 4] = [StateName::V, StateName::P, StateName::R, StateName::Roll];

/// Elevator and throttle, by their places among `[δe, δa, δr, δt]`.
const LONGITUDINAL_INPUTS: [usize; 2] = [0, 3];

/// Aileron and rudder.
const LATERAL_INPUTS: [usize; 2] = [1, 2];

/// The rates' derivatives by the state and by the controls: `ẋ = A x + B u`.
#[derive(Clone, Debug, PartialEq)]
pub struct Linear {
    /// What each row and column of `a`, and each row of `b`, is.
    pub states: Vec<StateName>,
    /// The derivatives by the state.
    pub a: DenseMatrix,
    /// The derivatives by the controls.
    pub b: DenseMatrix,
}

/// The linear model of an aircraft about a trim, Eq. (LIN-1).
#[derive(Clone, Debug, PartialEq)]
pub struct LinearModel {
    /// The whole model, its controls elevator, aileron, rudder and throttle.
    pub whole: Linear,
    /// The part in the plane of symmetry, its controls elevator and throttle, Eq. (LIN-2).
    pub longitudinal: Linear,
    /// The part out of it, its controls aileron and rudder, Eq. (LIN-2).
    pub lateral: Linear,
    /// How much the two parts drive each other, Eq. (LIN-3): zero if they are independent.
    pub coupling: f64,
}

/// A row of numbers in the order of [`STATES`].
type Row = [f64; 9];

/// `values` at the start of a row of zeros.
fn row_of(values: &[f64]) -> Row {
    let mut row = [0.0; 9];
    for (slot, value) in row.iter_mut().zip(values) {
        *slot = *value;
    }
    row
}

/// The state with the velocity, rates, angles and propeller speed of `row`; none if it is short.
fn state_at(row: &Row) -> Option<FixedWingState> {
    let (velocity_b, rest) = row.split_first_chunk::<3>()?;
    let (omega_b, rest) = rest.split_first_chunk::<3>()?;
    let [roll_rad, pitch_rad, speed_rad_s] = *rest.first_chunk::<3>()?;
    let q_wb = Rotation::from_euler(EulerAngles {
        yaw_rad: 0.0,
        pitch_rad,
        roll_rad,
    });
    let velocity_b: Vec3<Body> = Vec3::from_array(*velocity_b);
    let mut body = RigidBodyState::at_rest(Vec3::zero(), q_wb);
    body.velocity_m_s = q_wb.rotate(velocity_b);
    body.omega_rad_s = Vec3::from_array(*omega_b);
    Some(FixedWingState {
        body: RigidBodyCoordinates::from(body),
        power: PowerState {
            speeds: [MotorSpeed { speed_rad_s }],
            ..PowerState::default()
        },
        servos: Servos::default(),
    })
}

/// The rates of `plant` with the state `row` and controls `[δe, δa, δr, δt]`, its surfaces where
/// the controls put them.
fn rates(plant: &FixedWingPlant, row: &Row, controls: [f64; 4]) -> Option<Vec<f64>> {
    let [elevator_rad, aileron_rad, rudder_rad, duty] = controls;
    let mut held = plant.clone();
    let surfaces_rad = held.mixer().surfaces(&Deflections {
        elevator_rad,
        aileron_rad,
        rudder_rad,
    });
    held.hold(&HeldInputs { duty, surfaces_rad });
    let mut state = state_at(row)?;
    state.servos = held.resting_servos(&surfaces_rad);
    let found = body_rates(&held, &state)?;
    let vectors = [found.velocity_m_s2, found.omega_rad_s2].map(Vec3::to_array);
    let mut all: Vec<f64> = vectors.iter().flatten().copied().collect();
    all.extend([found.roll_rad_s, found.pitch_rad_s, found.propeller_rad_s2]);
    Some(all)
}

/// The model's state at `at`, in the order of [`STATES`].
fn row_at(at: &Trim) -> Row {
    let (alpha, beta) = (at.alpha_rad, at.beta_rad);
    let speed = at.target.airspeed_m_s;
    let omega = at.state.body.angular_velocity;
    [
        speed * cos(alpha) * cos(beta),
        speed * sin(beta),
        speed * sin(alpha) * cos(beta),
        omega.x,
        omega.y,
        omega.z,
        at.attitude.roll_rad,
        at.attitude.pitch_rad,
        at.propeller_rad_s,
    ]
}

/// The entries of `matrix` in these rows and columns.
fn part(matrix: &DenseMatrix, rows: &[usize], columns: &[usize]) -> Option<DenseMatrix> {
    let cells = rows
        .iter()
        .flat_map(|row| columns.iter().map(move |column| (*row, *column)));
    let entries: Option<Vec<f64>> = cells.map(|(row, column)| matrix.get(row, column)).collect();
    DenseMatrix::from_rows(entries?, columns.len()).ok()
}

impl Linear {
    /// The part with the states and inputs named, those that the model has.
    fn restricted(&self, states: &[StateName], inputs: &[usize]) -> Option<Self> {
        let places: Vec<usize> = states
            .iter()
            .filter_map(|name| self.states.iter().position(|state| state == name))
            .collect();
        let kept = places.iter().filter_map(|place| self.states.get(*place));
        Some(Self {
            states: kept.copied().collect(),
            a: part(&self.a, &places, &places)?,
            b: part(&self.b, &places, inputs)?,
        })
    }

    /// The largest effect of the states of one part on another's rates, beside the largest within
    /// a part, Eq. (LIN-3).
    fn coupling(&self) -> f64 {
        let lateral = |place: usize| {
            let name = self.states.get(place);
            name.is_some_and(|state| LATERAL.contains(state))
        };
        let largest = |across: bool| {
            let rows = self.a.rows().enumerate();
            let entries = rows.flat_map(|(row, entries)| {
                let columns = entries.iter().enumerate();
                columns.map(move |(column, entry)| (row, column, entry.abs()))
            });
            entries
                .filter(|(row, column, _)| (lateral(*row) != lateral(*column)) == across)
                .fold(0.0, |most: f64, (_, _, entry)| most.max(entry))
        };
        largest(true) / largest(false)
    }
}

/// The linear model of `plant` about the steady flight `at`, Eqs. (LIN-1) to (LIN-3), its
/// surfaces following their commands at once. The propeller's speed is a state where it is one of
/// the plant's.
///
/// # Errors
///
/// [`EngineError::Numerical`] if a model gives no result next to the trim.
pub fn linearize(plant: &FixedWingPlant, at: &Trim) -> Result<LinearModel, EngineError> {
    let row = row_at(at);
    let count = match plant.propulsor().speed_tier() {
        SpeedTier::Dynamic => STATES.len(),
        SpeedTier::Steady => STATES.len() - 1,
    };
    let Deflections {
        elevator_rad,
        aileron_rad,
        rudder_rad,
    } = at.controls.deflections;
    let controls = [elevator_rad, aileron_rad, rudder_rad, at.controls.throttle];
    let kept = |all: Vec<f64>| all.into_iter().take(count).collect::<Vec<f64>>();
    let by_state = |x: &[f64]| rates(plant, &row_of(x), controls).map(kept);
    let by_control = |x: &[f64]| rates(plant, &row, *x.first_chunk()?).map(kept);
    let mut scales = [1.0; 9];
    if let Some(propeller) = scales.last_mut() {
        *propeller = SPEED_SCALE_RAD_S;
    }
    let point: Vec<f64> = row.iter().copied().take(count).collect();
    let whole = Linear {
        states: STATES.iter().copied().take(count).collect(),
        a: jacobian(by_state, &point, &scales, STEP)?,
        b: jacobian(by_control, &controls, &[1.0; 4], STEP)?,
    };
    let parts = whole
        .restricted(&LONGITUDINAL, &LONGITUDINAL_INPUTS)
        .zip(whole.restricted(&LATERAL, &LATERAL_INPUTS));
    let Some((longitudinal, lateral)) = parts else {
        return Err(EngineError::Numerical {
            sim_time_s: None,
            quantity: "a linear model's states",
            value: f64::NAN,
        });
    };
    Ok(LinearModel {
        coupling: whole.coupling(),
        whole,
        longitudinal,
        lateral,
    })
}
