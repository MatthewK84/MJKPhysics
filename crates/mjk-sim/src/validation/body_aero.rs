//! The body-aerodynamics study of [#24](https://github.com/MatthewK84/MJKPhysics/issues/24):
//! the example airframe falls with its rotors stopped and reaches the terminal speed of
//! quadratic drag, and its rotors near the ground carry Cheeseman and Bennett's thrust ratio.
//!
//! - **Free fall.** The example quadrotor, level, its rotors stopped, falls from rest 1 km up
//!   through the simulation loop, `World` with RKMK4 at 1 kHz. Gravity is standard and the air's
//!   density is held at sea level, so its speed and distance have closed forms, Eqs. (BODY-9)
//!   and (BODY-10). The drag is [`Multirotor::loads`] with the example's 300 cm² vertical drag
//!   area; its center of pressure lies on the vertical through the center of mass, so the fall
//!   has no moment.
//! - **Ground effect.** The example hovers at the speed where its blade element rotors carry its
//!   weight, with its hubs at heights from half a radius to five radii, still and moving forward.
//!   Its vertical force over its rotors' thrust with no ground is compared with Cheeseman and
//!   Bennett's ratio, Eq. (BODY-3). The blade element tier sees only the axial wind, so that
//!   thrust is the same still and moving forward; the ratio alone carries the forward speed.
//!
//! Each tolerance comes from an error estimate computed before the run, as in the analytic suite.
//! A table of the ratio from the model, with its held and flagged values below half a radius,
//! follows the checks.

use std::fmt;

use mjk_aero::body::{MIN_HEIGHT_RATIO, ground_effect, hover_induced_m_s};
use mjk_aero::rotor::RelativeWind;
use mjk_core::EngineError;
use mjk_dynamics::mass::MassProperties;
use mjk_dynamics::{
    IntegratorKind, LoadModel, Loads, RateError, RigidBodyCoordinates, RigidBodyState,
};
use mjk_env::{Air, G0_M_S2, Gravity};
use mjk_math::{Rotation, Vec3};

use super::analytic::bodies::{run, simulation};
use super::check::{Check, tolerance_from};
use crate::config::{Airframe, RotorModelError, hover_calibration, load_airframe, sea_level};
use crate::vehicle::{Multirotor, VehicleError};

/// The example airframe, as the book shows it.
const EXAMPLE: &str = include_str!("../../../../airframes/example-quadrotor.toml");

/// The physics rate.
pub const PHYSICS_HZ: u32 = 1000;

/// Where the fall starts, m above the ground.
pub const ALTITUDE_M: f64 = 1000.0;

/// Steps to the first look at the fall: 3 s.
pub const EARLY_STEPS: u32 = 3000;

/// Steps to the last look at the fall: 30 s, about twelve time constants `v_t/g`.
pub const LATE_STEPS: u32 = 30_000;

/// Heights over rotor radius in the ratio table; the first is below the validity range.
pub const TABLE_HEIGHTS: [f64; 8] = [0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 5.0];

/// Edgewise speeds over the hover induced velocity in the ratio table.
pub const TABLE_SPEEDS: [f64; 4] = [0.0, 0.5, 1.0, 2.0];

/// Heights over rotor radius and edgewise speeds over the hover induced velocity checked on
/// the whole airframe.
pub const CHECKED: [(f64, f64); 6] = [
    (0.5, 0.0),
    (1.0, 0.0),
    (2.0, 0.0),
    (5.0, 0.0),
    (1.0, 1.0),
    (1.0, 2.0),
];

const EPSILON: f64 = f64::EPSILON;

/// Why the study could not run. None of these happen with the example airframe.
#[derive(Clone, Debug)]
pub enum BodyAeroError {
    /// The example airframe could not be read.
    Config(EngineError),
    /// Its rotors could not be calibrated.
    Calibration(RotorModelError),
    /// Its loads could not be found.
    Vehicle(VehicleError),
    /// The physics rate is not usable.
    Rate(RateError),
}

impl fmt::Display for BodyAeroError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Config(error) => write!(f, "the example airframe is not usable: {error}"),
            Self::Calibration(error) => write!(f, "the example's rotors: {error}"),
            Self::Vehicle(error) => write!(f, "the example's loads: {error}"),
            Self::Rate(error) => write!(f, "the physics rate is not usable: {error}"),
        }
    }
}

impl std::error::Error for BodyAeroError {}

impl From<EngineError> for BodyAeroError {
    fn from(error: EngineError) -> Self {
        Self::Config(error)
    }
}

impl From<VehicleError> for BodyAeroError {
    fn from(error: VehicleError) -> Self {
        Self::Vehicle(error)
    }
}

impl From<RateError> for BodyAeroError {
    fn from(error: RateError) -> Self {
        Self::Rate(error)
    }
}

/// One row of the ratio table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundRow {
    /// The hub's height over the rotor radius.
    pub height_over_radius: f64,
    /// The ratio at each of [`TABLE_SPEEDS`].
    pub ratios: [f64; 4],
    /// The height is below the validity range, so the ratio is held.
    pub below_range: bool,
}

/// The study's results.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyAeroStudy {
    /// The checks against closed forms.
    pub checks: Vec<Check>,
    /// The terminal speed of the fall, `√(2mg/(ρ·C_D·A))`, m/s.
    pub terminal_m_s: f64,
    /// The hover induced velocity of one rotor, m/s.
    pub induced_m_s: f64,
    /// The rotor radius, m.
    pub radius_m: f64,
    /// The ratio table.
    pub table: Vec<GroundRow>,
}

/// The example airframe.
///
/// # Errors
///
/// [`BodyAeroError::Config`] if the committed file were not valid, which tests rule out.
pub fn example() -> Result<Airframe, BodyAeroError> {
    Ok(load_airframe("example-quadrotor.toml", EXAMPLE)?.airframe)
}

/// A multirotor with its rotors stopped, under standard gravity, in air of fixed density.
struct Falling {
    vehicle: Multirotor,
    stopped: Vec<f64>,
    air: Air,
}

impl LoadModel for Falling {
    fn loads(&self, _: f64, state: &RigidBodyState, props: &MassProperties) -> Loads {
        let weight_w = Gravity::Standard.acceleration_w(0.0) * props.mass_kg();
        let aero = self.vehicle.loads(state, &self.stopped, &self.air);
        aero.map_or(
            Loads {
                force_w: Vec3::new(f64::NAN, f64::NAN, f64::NAN),
                moment_b: Vec3::zero(),
            },
            |aero| Loads {
                force_w: weight_w + aero.loads.force_w,
                moment_b: aero.loads.moment_b,
            },
        )
    }
}

/// At rest, level, [`ALTITUDE_M`] above the ground.
fn aloft() -> RigidBodyCoordinates {
    let position = Vec3::new(0.0, 0.0, -ALTITUDE_M);
    RigidBodyCoordinates::from(RigidBodyState::at_rest(position, Rotation::identity()))
}

/// Speed and distance fallen at `t_s` from rest with terminal speed `terminal_m_s`, Eqs.
/// (BODY-9) and (BODY-10).
#[must_use]
pub fn fall_closed_form(terminal_m_s: f64, t_s: f64) -> (f64, f64) {
    let x = G0_M_S2 * t_s / terminal_m_s;
    let speed = terminal_m_s * libm::tanh(x);
    let distance = terminal_m_s * terminal_m_s / G0_M_S2 * libm::log(libm::cosh(x));
    (speed, distance)
}

/// The example falling from rest with its rotors stopped: its coordinates after
/// [`EARLY_STEPS`] and after [`LATE_STEPS`].
fn fall(
    airframe: &Airframe,
) -> Result<(RigidBodyCoordinates, RigidBodyCoordinates), BodyAeroError> {
    let vehicle = Multirotor::from_airframe(airframe, None)?;
    let stopped = vec![0.0; vehicle.rotors().len()];
    let loads = Falling {
        vehicle,
        stopped,
        air: sea_level(),
    };
    let method = IntegratorKind::Rkmk4;
    let mut sim = simulation(loads, airframe.mass, aloft(), PHYSICS_HZ, method)?;
    run(&mut sim, EARLY_STEPS);
    let early = *sim.current();
    run(&mut sim, LATE_STEPS - EARLY_STEPS);
    Ok((early, *sim.current()))
}

/// The tolerance for `value` integrated over `steps` steps, and the estimate behind it.
fn fall_tolerance(terminal_m_s: f64, steps: u32, value: f64, quantity: &str) -> (f64, String) {
    let estimate = f64::from(steps) * EPSILON * value.abs();
    let reason = format!(
        "RKMK4 integrates translation as RK4 does; its truncation, (T/τ)(h/τ)⁴/120 of the \
         motion with τ = v_t/g = {:.2} s, is below 10⁻¹² of it, so rounding over \
         N = {steps} steps sets the tolerance: N·ε·{quantity} = {estimate:.1e}.",
        terminal_m_s / G0_M_S2
    );
    (tolerance_from(estimate), reason)
}

/// The free fall's checks: speed and distance after [`EARLY_STEPS`], speed after
/// [`LATE_STEPS`], Eqs. (BODY-9) and (BODY-10).
fn free_fall(airframe: &Airframe, terminal_m_s: f64) -> Result<Vec<Check>, BodyAeroError> {
    let (early, late) = fall(airframe)?;
    let (early_speed, early_distance) = fall_closed_form(terminal_m_s, sim_time(EARLY_STEPS));
    let (late_speed, _) = fall_closed_form(terminal_m_s, sim_time(LATE_STEPS));
    let (speed_tolerance, speed_why) = fall_tolerance(terminal_m_s, EARLY_STEPS, early_speed, "v");
    let (distance_tolerance, distance_why) =
        fall_tolerance(terminal_m_s, EARLY_STEPS, early_distance, "x");
    let (late_tolerance, late_why) = fall_tolerance(terminal_m_s, LATE_STEPS, late_speed, "v");
    Ok(vec![
        Check::new(
            "Free fall: speed after 3 s",
            early_speed,
            early.velocity.z,
            "m/s",
        )
        .with_tolerance(speed_tolerance, speed_why),
        Check::new(
            "Free fall: distance fallen in 3 s",
            early_distance,
            early.position.z + ALTITUDE_M,
            "m",
        )
        .with_tolerance(distance_tolerance, distance_why),
        Check::new(
            "Free fall: terminal speed after 30 s",
            late_speed,
            late.velocity.z,
            "m/s",
        )
        .with_tolerance(late_tolerance, late_why),
    ])
}

/// The simulated time after `steps` steps, s.
fn sim_time(steps: u32) -> f64 {
    f64::from(steps) / f64::from(PHYSICS_HZ)
}

/// What every ground-effect point shares.
struct Hover<'a> {
    vehicle: &'a Multirotor,
    speeds: Vec<f64>,
    air: Air,
    radius_m: f64,
    hub_down_m: f64,
    induced_m_s: f64,
}

impl Hover<'_> {
    /// The vertical force with the hubs `height_over_radius` radii up, moving forward at
    /// `speed_over_induced` hover induced velocities, N.
    fn lift_n(
        &self,
        height_over_radius: f64,
        speed_over_induced: f64,
    ) -> Result<f64, VehicleError> {
        let down = -height_over_radius * self.radius_m - self.hub_down_m;
        let state = RigidBodyState {
            position_m: Vec3::new(0.0, 0.0, down),
            velocity_m_s: Vec3::new(speed_over_induced * self.induced_m_s, 0.0, 0.0),
            q_wb: Rotation::identity(),
            omega_rad_s: Vec3::zero(),
        };
        let loads = self.vehicle.loads(&state, &self.speeds, &self.air)?;
        Ok(-loads.loads.force_w.z)
    }

    /// The rotors' thrust with no ground, N: in hover, which is also their thrust moving
    /// edgewise, since the example's blade element tier sees only the axial wind.
    fn free_lift_n(&self) -> Result<f64, VehicleError> {
        let wind = RelativeWind {
            axial_m_s: 0.0,
            edgewise_m_s: 0.0,
        };
        let mut total = 0.0;
        for (index, (rotor, &speed)) in self.vehicle.rotors().iter().zip(&self.speeds).enumerate() {
            let loads = rotor
                .model
                .loads(speed, wind, rotor.spin, &self.air)
                .map_err(|error| VehicleError::Rotor { index, error })?;
            total += loads.thrust_n;
        }
        Ok(total)
    }

    /// Cheeseman and Bennett's ratio, Eq. (BODY-3).
    fn ratio(&self, height_over_radius: f64, speed_over_induced: f64) -> Result<f64, VehicleError> {
        let height = height_over_radius * self.radius_m;
        let edgewise = speed_over_induced * self.induced_m_s;
        let effect = ground_effect(self.radius_m, height, edgewise, self.induced_m_s, 0.0)
            .map_err(VehicleError::Body)?;
        Ok(effect.ratio)
    }
}

/// The hover setup of the example: its rotors at the calibration speed.
fn hover(airframe: &Airframe, vehicle: &Multirotor) -> Result<(Vec<f64>, f64), BodyAeroError> {
    let rotor =
        airframe
            .rotors
            .first()
            .ok_or(BodyAeroError::Vehicle(VehicleError::RotorCount {
                rotors: 0,
            }))?;
    let speed = hover_calibration(airframe, rotor)
        .map_err(BodyAeroError::Calibration)?
        .map_or(f64::NAN, |calibration| calibration.speed_rad_s);
    let first =
        vehicle
            .rotors()
            .first()
            .ok_or(BodyAeroError::Vehicle(VehicleError::RotorCount {
                rotors: 0,
            }))?;
    let still = RelativeWind {
        axial_m_s: 0.0,
        edgewise_m_s: 0.0,
    };
    let air = sea_level();
    let thrust = first
        .model
        .loads(speed, still, first.spin, &air)
        .map_err(|error| VehicleError::Rotor { index: 0, error })?
        .thrust_n;
    let induced = hover_induced_m_s(thrust, first.radius_m, air.density_kg_m3);
    Ok((vec![speed; vehicle.rotors().len()], induced))
}

/// The ground-effect checks on the whole airframe, and the ratio table.
fn ground(airframe: &Airframe) -> Result<(Vec<Check>, Vec<GroundRow>, f64), BodyAeroError> {
    let vehicle = Multirotor::from_airframe(airframe, None)?;
    let (speeds, induced_m_s) = hover(airframe, &vehicle)?;
    let first = vehicle.rotors().first().copied();
    let (radius_m, hub_down_m) = first.map_or((f64::NAN, f64::NAN), |rotor| {
        (rotor.radius_m, rotor.hub_b.z)
    });
    let at = Hover {
        vehicle: &vehicle,
        speeds,
        air: sea_level(),
        radius_m,
        hub_down_m,
        induced_m_s,
    };
    let estimate = 16.0 * EPSILON;
    let why = format!(
        "The airframe's vertical force is each rotor's thrust times the ratio, summed, so only \
         rounding in the products and the sum separates the quotient from the ratio: a few ε, \
         taken as 16ε = {estimate:.1e}."
    );
    let mut checks = Vec::with_capacity(CHECKED.len());
    for (height, speed) in CHECKED {
        let near = at.lift_n(height, speed)?;
        let free = at.free_lift_n()?;
        let wanted = cheeseman_bennett(height, speed);
        let name = if speed > 0.0 {
            format!("Ground effect: thrust ratio at z/R = {height}, V/v_h = {speed}")
        } else {
            format!("Ground effect: thrust ratio at z/R = {height}, hover")
        };
        let check = Check::new(&name, wanted, near / free, "1")
            .relative()
            .with_tolerance(tolerance_from(estimate), why.clone());
        checks.push(check);
    }
    let mut table = Vec::with_capacity(TABLE_HEIGHTS.len());
    for height in TABLE_HEIGHTS {
        let mut ratios = [0.0; TABLE_SPEEDS.len()];
        for (slot, speed) in ratios.iter_mut().zip(TABLE_SPEEDS) {
            *slot = at.ratio(height, speed)?;
        }
        table.push(GroundRow {
            height_over_radius: height,
            ratios,
            below_range: height < MIN_HEIGHT_RATIO,
        });
    }
    Ok((checks, table, induced_m_s))
}

/// Cheeseman and Bennett's ratio at `height_over_radius` radii and `speed_over_induced` hover
/// induced velocities, written out: `1/(1 − (R/4z)²/(1 + (V/v_h)²))`, Eq. (BODY-3).
#[must_use]
pub fn cheeseman_bennett(height_over_radius: f64, speed_over_induced: f64) -> f64 {
    let closeness = 1.0 / (4.0 * height_over_radius);
    let forward = 1.0 + speed_over_induced * speed_over_induced;
    1.0 / (1.0 - closeness * closeness / forward)
}

/// The terminal speed of the example falling level, m/s.
fn terminal_speed(airframe: &Airframe) -> f64 {
    let area_m2 = airframe.drag.map_or(f64::NAN, |drag| drag.area_m2[2]);
    let density = sea_level().density_kg_m3;
    (2.0 * airframe.mass.mass_kg() * G0_M_S2 / (density * area_m2)).sqrt()
}

/// The study: the free fall, then the ground effect.
///
/// # Errors
///
/// A [`BodyAeroError`] only if the example airframe were not usable, which tests rule out.
pub fn body_aero_study() -> Result<BodyAeroStudy, BodyAeroError> {
    let airframe = example()?;
    let terminal_m_s = terminal_speed(&airframe);
    let mut checks = free_fall(&airframe, terminal_m_s)?;
    let (ground_checks, table, induced_m_s) = ground(&airframe)?;
    checks.extend(ground_checks);
    let radius_m = airframe
        .propellers
        .values()
        .next()
        .map_or(f64::NAN, |propeller| 0.5 * propeller.diameter_m);
    Ok(BodyAeroStudy {
        checks,
        terminal_m_s,
        induced_m_s,
        radius_m,
        table,
    })
}

/// True if every check passed.
#[must_use]
pub fn passed(study: &BodyAeroStudy) -> bool {
    study.checks.iter().all(Check::passed)
}

/// The study as Markdown: the checks, then the ratio table.
#[must_use]
pub fn markdown(study: &BodyAeroStudy) -> String {
    let header = format!(
        "The example's terminal speed falling level, √(2mg/(ρ·C_D·A)) with its vertical drag \
         area at sea-level density, is {:.4} m/s. Its rotors' hover induced velocity is \
         v_h = {:.4} m/s, and their radius R = {:.4} m.\n\n",
        study.terminal_m_s, study.induced_m_s, study.radius_m
    );
    let rows: Vec<String> = study.table.iter().map(table_row).collect();
    let speeds: Vec<String> = TABLE_SPEEDS
        .iter()
        .map(|speed| format!(" V/v_h = {speed} |"))
        .collect();
    let rules: Vec<&str> = TABLE_SPEEDS.iter().map(|_| "---:|").collect();
    [
        header,
        super::check::markdown(&study.checks),
        "\n### Thrust ratio near the ground\n\n".to_owned(),
        "The model's ratio of thrust near the ground to thrust far from it at the same rotor \
         speed, Eq. (BODY-3). Below half a radius it is held at its value there and flagged.\n\n"
            .to_owned(),
        format!(
            "| z/R |{} Flag |\n|---:|{}---|\n",
            speeds.concat(),
            rules.concat()
        ),
        rows.concat(),
    ]
    .concat()
}

fn table_row(row: &GroundRow) -> String {
    let ratios: Vec<String> = row
        .ratios
        .iter()
        .map(|ratio| format!(" {ratio:.4} |"))
        .collect();
    let flag = if row.below_range {
        "held, below range"
    } else {
        "—"
    };
    format!(
        "| {} |{} {flag} |\n",
        row.height_over_radius,
        ratios.concat()
    )
}
