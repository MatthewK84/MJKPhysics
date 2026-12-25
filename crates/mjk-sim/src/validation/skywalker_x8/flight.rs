//! The flight that the paper of 2025 publishes, in its wind: the steady state, the linear model
//! and the poles.
//!
//! The paper holds the wind constant in body axes, so the air sees the velocity through the air
//! while the turning of the axes acts on the velocity over the ground. The engine's linear model
//! is for calm air, where the two are the same. The one follows from the other exactly:
//! `v̇ = v̇_calm(v − v_w, …) − ω × v_w`.

use mjk_aero::fixed_wing::Deflections;
use mjk_aero::propulsion::PowerState;
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState};
use mjk_env::Atmosphere;
use mjk_math::{Body, Complex, DenseMatrix, EulerAngles, Rotation, Vec3, World, eigenvalues};

use super::{ANGLE_LIMIT_DEG, Entry, Pole, SkywalkerError, THROTTLE_LIMIT_PERCENT};
use crate::analysis::{BodyRates, Linear, Trim, TrimTarget, body_rates, linearize, trim};
use crate::config::Airframe;
use crate::flight::fixed_wing::{
    ControlInputs, FixedWingPlant, FixedWingState, HeldInputs, PropulsorChoice, SpeedTier,
};

/// The rows and state columns of the linear model.
pub const ROWS: [&str; 8] = ["u", "v", "w", "p", "q", "r", "φ", "θ"];

/// Its input columns.
pub const INPUTS: [&str; 6] = ["δe", "δa", "δt", "u_w", "v_w", "w_w"];

/// Equation 44 of the paper without its heading, which nothing depends on: `A`,
const PUBLISHED_A: [[f64; 8]; 8] = [
    [-0.59, -0.01, 0.92, 0.0, 0.61, -6.26, 0.0, -9.82],
    [0.02, -0.68, 0.0, -0.96, 0.0, -11.52, 9.82, 0.0],
    [-0.23, -0.02, -6.31, 6.26, 4.42, 0.0, 0.08, 0.19],
    [0.24, -5.45, 0.03, -16.81, 0.0, 1.80, 0.0, 0.0],
    [0.78, 0.0, -5.59, 0.0, -5.92, 0.0, 0.0, 0.0],
    [0.0, 0.53, 0.0, -1.62, 0.0, -2.10, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
];

/// and `B`.
const PUBLISHED_B: [[f64; 6]; 8] = [
    [4.26, 0.0, 19.43, 0.59, 0.01, -0.92],
    [0.0, 4.17, 0.0, -0.02, 0.68, 0.0],
    [-58.88, 0.0, 0.25, 0.23, 0.02, 6.31],
    [0.0, 92.93, -5.76, -0.24, 5.45, -0.03],
    [-101.91, 0.0, 0.0, -0.78, 0.0, 5.59],
    [0.0, 1.64, -0.42, 0.0, -0.53, 0.0],
    [0.0; 6],
    [0.0; 6],
];

/// The throttle's column of `B`, which has no limit: it depends on the battery's voltage, and the
/// paper does not print the one of this flight.
const THROTTLE: usize = 2;

/// Tables 10 and 11: the poles, those with an imaginary part once.
const LATERAL_POLES: [(&str, Complex); 3] = [
    ("Roll", pole(-17.50, 0.0)),
    ("Dutch roll", pole(-0.84, 3.73)),
    ("Spiral", pole(-0.42, 0.0)),
];
const LONGITUDINAL_POLES: [(&str, Complex); 2] = [
    ("Short period", pole(-6.19, 4.93)),
    ("Phugoid", pole(-0.22, 0.97)),
];

/// The states of each part of the model, by their places among [`ROWS`].
const LATERAL: [usize; 4] = [1, 3, 5, 6];
const LONGITUDINAL: [usize; 4] = [0, 2, 4, 7];

/// Equations 36 to 38: the velocity over the ground and the wind, body axes, m/s;
const GROUND_M_S: Vec3<Body> = Vec3::new(11.8, -6.26, -0.28);
const WIND_M_S: Vec3<Body> = Vec3::new(-5.93, -6.62, -2.75);
/// height, m;
const HEIGHT_M: f64 = 178.0;
/// roll and pitch, elevator and aileron, degrees, and the throttle, percent.
const ROLL_DEG: f64 = -0.47;
const PITCH_DEG: f64 = -1.11;
const ELEVATOR_DEG: f64 = -2.35;
const AILERON_DEG: f64 = -2.16;
const THROTTLE_PERCENT: f64 = 44.0;

/// The angle of attack and sideslip the paper gives with them, degrees.
const ALPHA_DEG: f64 = 7.9;
const BETA_DEG: f64 = 1.2;

/// The paper's gravity, m/s², from the entries of `A` that are nothing else.
const GRAVITY_M_S2: f64 = 9.82;

const fn pole(re: f64, im: f64) -> Complex {
    Complex { re, im }
}

/// One number of the steady flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SteadyValue {
    /// What it is, with its unit.
    pub name: &'static str,
    /// The paper's.
    pub published: f64,
    /// The engine's.
    pub found: f64,
    /// The most they may differ.
    pub limit: f64,
}

impl SteadyValue {
    /// True if the two agree.
    #[must_use]
    pub fn passed(&self) -> bool {
        (self.found - self.published).abs() <= self.limit
    }
}

/// The steady flight of the same airspeed and climb through the air.
#[derive(Clone, Debug, PartialEq)]
pub struct SteadyFlight {
    /// Airspeed, m/s, and climb through the air, degrees: what both flights share.
    pub airspeed_m_s: f64,
    /// Climb through the air, degrees.
    pub climb_deg: f64,
    /// The rest.
    pub values: Vec<SteadyValue>,
    /// The engine's accelerations in the paper's flight, which are zero in the paper: m/s²
    pub velocity_m_s2: Vec3<Body>,
    /// and rad/s².
    pub omega_rad_s2: Vec3<Body>,
}

/// The engine's aircraft in the published flight.
#[derive(Clone, Debug, PartialEq)]
pub struct PublishedFlight {
    /// The steady state.
    pub steady: SteadyFlight,
    /// The state matrix, by row, in the order of [`ROWS`].
    pub a: Vec<Vec<Entry>>,
    /// The input matrix, by row, in the order of [`ROWS`] and [`INPUTS`].
    pub b: Vec<Vec<Entry>>,
    /// The poles.
    pub poles: Vec<Pole>,
}

/// The published flight as the engine's state, through air that is still.
fn published_state(plant: &FixedWingPlant) -> Result<Trim, SkywalkerError> {
    let attitude = EulerAngles {
        yaw_rad: 0.0,
        pitch_rad: PITCH_DEG.to_radians(),
        roll_rad: ROLL_DEG.to_radians(),
    };
    let q_wb = Rotation::from_euler(attitude);
    let mut body = RigidBodyState::at_rest(Vec3::zero(), q_wb);
    body.velocity_m_s = q_wb.rotate(GROUND_M_S - WIND_M_S);
    let deflections = Deflections {
        elevator_rad: ELEVATOR_DEG.to_radians(),
        aileron_rad: AILERON_DEG.to_radians(),
        rudder_rad: 0.0,
    };
    let held = HeldInputs {
        duty: THROTTLE_PERCENT / 100.0,
        surfaces_rad: plant.mixer().surfaces(&deflections),
    };
    let mut ready = plant.clone();
    ready.hold(&held);
    let state = FixedWingState {
        body: RigidBodyCoordinates::from(body),
        power: PowerState::default(),
        servos: ready.resting_servos(&held.surfaces_rad),
    };
    let rates: BodyRates =
        body_rates(&ready, &state).ok_or(SkywalkerError::Missing("rate of the published state"))?;
    let loads = ready.loads(&state).ok_or(SkywalkerError::Missing("load"))?;
    Ok(Trim {
        target: TrimTarget::default(),
        state,
        controls: ControlInputs {
            deflections,
            throttle: THROTTLE_PERCENT / 100.0,
        },
        held,
        alpha_rad: loads.aero.air.alpha_rad,
        beta_rad: loads.aero.air.beta_rad,
        attitude,
        turn_rate_rad_s: 0.0,
        propeller_rad_s: loads.push.speed_rad_s,
        rates,
        iterations: 0,
    })
}

/// The steady flight beside the published one.
fn steady(plant: &FixedWingPlant, at: &Trim) -> Result<SteadyFlight, SkywalkerError> {
    let velocity_w = at.state.body.velocity;
    let airspeed_m_s = velocity_w.norm();
    let climb_rad = libm::asin(-velocity_w.z / airspeed_m_s);
    let target = TrimTarget {
        airspeed_m_s,
        climb_rad,
        turn_radius_m: None,
    };
    let found = trim(plant, target)?;
    let surfaces = found.controls.deflections;
    let degrees = |name, published, ours: f64| SteadyValue {
        name,
        published,
        found: ours.to_degrees(),
        limit: ANGLE_LIMIT_DEG,
    };
    Ok(SteadyFlight {
        airspeed_m_s,
        climb_deg: climb_rad.to_degrees(),
        values: vec![
            degrees("Angle of attack (°)", ALPHA_DEG, found.alpha_rad),
            degrees("Sideslip (°)", BETA_DEG, found.beta_rad),
            degrees("Roll (°)", ROLL_DEG, found.attitude.roll_rad),
            degrees("Pitch (°)", PITCH_DEG, found.attitude.pitch_rad),
            degrees("Elevator (°)", ELEVATOR_DEG, surfaces.elevator_rad),
            degrees("Aileron (°)", AILERON_DEG, surfaces.aileron_rad),
            SteadyValue {
                name: "Throttle (%)",
                published: THROTTLE_PERCENT,
                found: 100.0 * found.controls.throttle,
                limit: THROTTLE_LIMIT_PERCENT,
            },
        ],
        velocity_m_s2: at.rates.velocity_m_s2,
        omega_rad_s2: at.rates.omega_rad_s2,
    })
}

/// What `−ω × v_w` adds to a row of `A`: the effect of p, q and r on u̇, v̇ and ẇ.
fn turning(row: usize, column: usize) -> f64 {
    let Vec3 { x, y, z, .. } = WIND_M_S;
    match (row, column) {
        (0, 4) => -z,
        (0, 5) => y,
        (1, 3) => z,
        (1, 5) => -x,
        (2, 3) => -y,
        (2, 4) => x,
        _ => 0.0,
    }
}

/// The engine's `A` in the paper's wind.
fn state_matrix(calm: &Linear) -> Result<DenseMatrix, SkywalkerError> {
    let rows = calm.a.rows().enumerate();
    let entries = rows.flat_map(|(row, entries)| {
        let columns = entries.iter().enumerate();
        columns.map(move |(column, entry)| entry + turning(row, column))
    });
    DenseMatrix::from_rows(entries.collect(), ROWS.len())
        .map_err(|_| SkywalkerError::Missing("square state matrix"))
}

/// The engine's `B` in the paper's wind: the wind acts as the opposite velocity does, but for the
/// turning of the axes, which has no part in flight without rates.
fn input_row(controls: &[f64], states: &[f64]) -> Option<[f64; 6]> {
    let [elevator, aileron, _, throttle] = *controls.first_chunk::<4>()?;
    let [u, v, w] = *states.first_chunk::<3>()?;
    Some([elevator, aileron, throttle, -u, -v, -w])
}

/// The engine's numbers beside the published ones, all with a limit but those in the column
/// `reported`.
fn beside(published: &[f64], found: &[f64], reported: Option<usize>) -> Vec<Entry> {
    let pairs = published.iter().zip(found).enumerate();
    pairs
        .map(|(column, (theirs, ours))| Entry {
            published: *theirs,
            found: *ours,
            limited: Some(column) != reported,
        })
        .collect()
}

/// The poles of the part of `a` with these states beside the published ones, in their order.
fn poles(
    a: &DenseMatrix,
    places: [usize; 4],
    published: &[(&'static str, Complex)],
) -> Result<Vec<Pole>, SkywalkerError> {
    let cells = places
        .iter()
        .flat_map(|row| places.iter().map(|column| a.get(*row, *column)));
    let entries: Option<Vec<f64>> = cells.collect();
    let part = entries.and_then(|all| DenseMatrix::from_rows(all, places.len()).ok());
    let part = part.ok_or(SkywalkerError::Missing("part of the state matrix"))?;
    let mut values = eigenvalues(&part)?;
    values.retain(|value| value.im >= 0.0);
    if values.len() != published.len() {
        return Err(SkywalkerError::Missing("pole for each published one"));
    }
    let pairs = published.iter().zip(values);
    Ok(pairs
        .map(|((name, theirs), found)| Pole {
            name,
            published: *theirs,
            found,
        })
        .collect())
}

impl PublishedFlight {
    /// `airframe` in the published flight.
    ///
    /// # Errors
    ///
    /// A [`SkywalkerError`] if it is no aircraft, or cannot fly like that.
    pub fn fly(airframe: &Airframe) -> Result<Self, SkywalkerError> {
        let air = Atmosphere::standard()
            .at(HEIGHT_M)
            .map_err(SkywalkerError::Air)?;
        // The paper's linear model has neither the propeller's speed nor its angular momentum.
        let choice = PropulsorChoice {
            tier: None,
            speed: Some(SpeedTier::Steady),
        };
        let down: Vec3<World> = Vec3::new(0.0, 0.0, GRAVITY_M_S2);
        let plant = FixedWingPlant::from_airframe(airframe, choice, air, 1000)
            .map_err(SkywalkerError::Aircraft)?
            .with_gravity(down);
        let at = published_state(&plant)?;
        let calm = linearize(&plant, &at)?.whole;
        let a = state_matrix(&calm)?;
        let pairs = calm.b.rows().zip(calm.a.rows());
        let inputs: Option<Vec<[f64; 6]>> = pairs.map(|(b, by)| input_row(b, by)).collect();
        let inputs = inputs.ok_or(SkywalkerError::Missing("input"))?;
        let mut all = poles(&a, LATERAL, &LATERAL_POLES)?;
        all.extend(poles(&a, LONGITUDINAL, &LONGITUDINAL_POLES)?);
        Ok(Self {
            steady: steady(&plant, &at)?,
            a: PUBLISHED_A
                .iter()
                .zip(a.rows())
                .map(|(theirs, ours)| beside(theirs, ours, None))
                .collect(),
            b: PUBLISHED_B
                .iter()
                .zip(&inputs)
                .map(|(theirs, ours)| beside(theirs, ours, Some(THROTTLE)))
                .collect(),
            poles: all,
        })
    }
}
