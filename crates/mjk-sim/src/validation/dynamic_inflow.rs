//! The dynamic-inflow study of [#109](https://github.com/MatthewK84/MJKPhysics/issues/109): a
//! rotor whose induced flow is a state, Eqs. (ROTF-15) to (ROTF-17), beside the quasi-steady solve
//! of tier 3, and its lag beside the time constant of the published theory, Eq. (ROTF-18).
//!
//! The rotors are the first of the example quadrotor and of the Holybro X500 V2, in sea-level
//! standard air. The induced flow is stepped at the physics rate, so the study also shows that
//! the fourth-order method follows it there.
//!
//! The pass criteria, set before the study was run: in hover, from 70 to 130 % of the hover
//! speed, the settled thrust and torque are within [`HOVER_LIMIT`] of the quasi-steady solve's,
//! a limit chosen after a trial of the model showed what the hover's inflow profile can do; and
//! after a 1 % step in rotor speed the time constant is within [`LAG_LIMIT`] of the theory's.
//! In climb, forward flight and braking the differences are reported, not judged.

mod report;

use core::f64::consts::PI;

use mjk_aero::rotor::{
    InducedFlow, InflowLoads, InflowProfile, Propeller, RelativeWind, RotorError, RotorLoads, Spin,
    UNIFORM_MASS, calibrate,
};
use mjk_dynamics::{DEFAULT_PHYSICS_HZ, Integrator, Rk4, System};
use mjk_env::Air;

use super::multirotor::MultirotorError;
use super::multirotor::vehicles::{self, Vehicle};
use crate::config::{bladed_propeller, hover_thrust_n, sea_level};

pub use report::{markdown, svg};

/// The largest difference of the settled thrust and torque from the quasi-steady solve's in
/// hover, as a fraction.
pub const HOVER_LIMIT: f64 = 0.01;

/// The largest difference of the measured time constant from the theory's, as a fraction.
pub const LAG_LIMIT: f64 = 0.05;

/// The hover's rotor speeds, over the calibrated hover speed.
pub const HOVER_SPEEDS: [f64; 5] = [0.7, 0.85, 1.0, 1.15, 1.3];

/// The rotor speeds of the time constants, over the calibrated hover speed.
pub const LAG_SPEEDS: [f64; 3] = [0.7, 1.0, 1.3];

/// The step in rotor speed that measures the time constant: small, so the response is linear.
pub const SMALL_STEP: f64 = 0.01;

/// The step in rotor speed that the plot shows.
pub const PLOTTED_STEP: f64 = 0.1;

/// Steps until the induced flow has settled: 0.3 s at the physics rate, over 30 time constants.
pub const SETTLE_STEPS: u32 = 300;

/// The plotted steps, four in each physics step.
pub const PLOTTED_STEPS: u32 = 80;

/// The change of angle of attack that gives a section's lift slope, rad.
const SLOPE_STEP_RAD: f64 = 1e-4;

/// One steady condition of a rotor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Condition {
    /// The rotor speed over the calibrated hover speed.
    pub speed: f64,
    /// The climb speed, m/s; negative in descent.
    pub climb_m_s: f64,
    /// The speed in the plane of rotation, m/s.
    pub edgewise_m_s: f64,
}

/// The conditions that are reported and not judged: a climb, forward flight up to the tier
/// mission's 11 m/s, a climbing leg, and braking at the end of one.
pub const MOVING: [Condition; 6] = [
    moving(1.0, 3.0, 0.0),
    moving(1.0, 0.0, 3.0),
    moving(1.0, 0.0, 6.0),
    moving(1.0, 0.0, 11.0),
    moving(1.15, 3.6, 8.0),
    moving(0.8, -3.0, 9.0),
];

const fn moving(speed: f64, climb_m_s: f64, edgewise_m_s: f64) -> Condition {
    Condition {
        speed,
        climb_m_s,
        edgewise_m_s,
    }
}

/// Both models at one condition.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Match {
    /// The condition.
    pub condition: Condition,
    /// The quasi-steady loads of tier 3.
    pub steady: RotorLoads,
    /// The loads with the induced flow settled.
    pub settled: InflowLoads,
}

/// A rotor's lag at one speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lag {
    /// The rotor speed before the step, over the calibrated hover speed.
    pub speed: f64,
    /// The time constant after a step of [`SMALL_STEP`], s.
    pub measured_s: f64,
    /// The theory's, Eq. (ROTF-18), s.
    pub theory_s: f64,
    /// The theory's were the thrust not to answer the inflow, s.
    pub fixed_thrust_s: f64,
}

/// The thrust some time after the plotted step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// The time since the step, s.
    pub time_s: f64,
    /// The thrust, N.
    pub thrust_n: f64,
}

/// The plotted step.
#[derive(Clone, Debug, PartialEq)]
pub struct Step {
    /// The quasi-steady thrust before it, N.
    pub before_n: f64,
    /// The quasi-steady thrust after it, N.
    pub after_n: f64,
    /// The thrust with dynamic inflow.
    pub samples: Vec<Sample>,
}

/// One rotor's results.
#[derive(Clone, Debug, PartialEq)]
pub struct RotorResults {
    /// The vehicle.
    pub vehicle: &'static str,
    /// The calibrated hover speed, rad/s.
    pub hover_rad_s: f64,
    /// In hover, at [`HOVER_SPEEDS`].
    pub hover: Vec<Match>,
    /// At [`MOVING`].
    pub moving: Vec<Match>,
    /// At [`LAG_SPEEDS`].
    pub lags: Vec<Lag>,
    /// The step of [`PLOTTED_STEP`].
    pub step: Step,
}

/// The whole study.
#[derive(Clone, Debug, PartialEq)]
pub struct DynamicInflowStudy {
    /// One entry per rotor.
    pub rotors: Vec<RotorResults>,
}

/// A rotor and its hover.
struct Bench {
    propeller: Propeller,
    profile: InflowProfile,
    hover_rad_s: f64,
    air: Air,
}

/// A rotor at one condition: the system the integrator steps.
struct Held<'a> {
    bench: &'a Bench,
    speed_rad_s: f64,
    wind: RelativeWind,
}

impl Held<'_> {
    fn loads(&self, flow: &InducedFlow) -> Result<InflowLoads, RotorError> {
        let Bench {
            propeller,
            profile,
            air,
            ..
        } = self.bench;
        let spin = Spin::CounterClockwise;
        propeller.solve_with_inflow(self.speed_rad_s, self.wind, spin, air, profile, flow)
    }

    /// The induced flow after `steps` physics steps from `flow`.
    fn stepped(&self, flow: InducedFlow, steps: u32) -> InducedFlow {
        let dt_s = 1.0 / f64::from(DEFAULT_PHYSICS_HZ);
        (0..steps).fold(flow, |now, _| Rk4.step(self, 0.0, &now, dt_s))
    }
}

impl System for Held<'_> {
    type Coordinates = InducedFlow;

    /// A condition the solver refuses has no rate; the loads asked for at the end name the error.
    fn rate(&self, _time_s: f64, flow: &InducedFlow) -> InducedFlow {
        self.loads(flow)
            .map_or(InducedFlow::even(f64::NAN), |loads| loads.rate)
    }
}

impl Bench {
    fn of(vehicle: &Vehicle) -> Result<Self, MultirotorError> {
        let airframe = &vehicle.airframe;
        let rotor = airframe
            .rotors
            .first()
            .ok_or(MultirotorError::Missing("rotor"))?;
        let propeller = airframe
            .propellers
            .get(&rotor.propeller)
            .ok_or(MultirotorError::Missing("propeller"))?;
        let bladed = bladed_propeller(propeller)
            .map_err(MultirotorError::Rotor)?
            .ok_or(MultirotorError::Missing("blade"))?;
        let air = sea_level();
        let hover_rad_s = calibrate(&bladed, hover_thrust_n(airframe), &air)
            .map_err(MultirotorError::Rotor)?
            .speed_rad_s;
        let profile = bladed
            .inflow_profile(hover_rad_s, &air)
            .map_err(MultirotorError::Rotor)?;
        Ok(Self {
            propeller: bladed,
            profile,
            hover_rad_s,
            air,
        })
    }

    /// The rotor held at `condition`.
    fn at(&self, condition: Condition) -> Held<'_> {
        Held {
            bench: self,
            speed_rad_s: condition.speed * self.hover_rad_s,
            wind: RelativeWind {
                axial_m_s: condition.climb_m_s,
                edgewise_m_s: condition.edgewise_m_s,
            },
        }
    }

    /// Both models at `condition`, the induced flow settled from the hover's.
    fn compare(&self, condition: Condition) -> Result<Match, RotorError> {
        let held = self.at(condition);
        let spin = Spin::CounterClockwise;
        let steady = self
            .propeller
            .solve_oblique(held.speed_rad_s, held.wind, spin, &self.air)?;
        let settled = held.loads(&held.stepped(self.profile.hover(), SETTLE_STEPS))?;
        Ok(Match {
            condition,
            steady,
            settled,
        })
    }

    /// The lag of a rotor hovering at `speed` times its hover speed.
    fn lag(&self, speed: f64) -> Lag {
        let before = self
            .at(moving(speed, 0.0, 0.0))
            .stepped(self.profile.hover(), SETTLE_STEPS);
        let after = self.at(moving(speed * (1.0 + SMALL_STEP), 0.0, 0.0));
        let last_m_s = after.stepped(before, SETTLE_STEPS).uniform_m_s;
        let left = |flow: InducedFlow| last_m_s - flow.uniform_m_s;
        // One physics step's decay: the response to a small step is one exponential.
        let decay = libm::log(left(before) / left(after.stepped(before, 1)));
        let (feedback_m_s, own_m_s) = (self.feedback_m_s(&after, last_m_s), 4.0 * last_m_s);
        let radius_m = self.propeller.blade().radius_m();
        Lag {
            speed,
            measured_s: 1.0 / (decay * f64::from(DEFAULT_PHYSICS_HZ)),
            theory_s: UNIFORM_MASS * radius_m / (own_m_s + feedback_m_s),
            fixed_thrust_s: UNIFORM_MASS * radius_m / own_m_s,
        }
    }

    /// How fast the thrust over `ρA` falls with the induced velocity, m/s: the linearized blade
    /// element's `½BΩ Σ a c r s Δr / A`, Eq. (ROTF-18), at the induced velocity `uniform_m_s`.
    fn feedback_m_s(&self, held: &Held<'_>, uniform_m_s: f64) -> f64 {
        let blade = self.propeller.blade();
        let disk_m2 = PI * blade.radius_m() * blade.radius_m();
        let per_blade: f64 = blade
            .annuli()
            .zip(self.profile.ratios())
            .map(|(annulus, ratio)| {
                let blade_m_s = held.speed_rad_s * annulus.radius_m;
                let alpha_rad = annulus.twist_rad - libm::atan2(ratio * uniform_m_s, blade_m_s);
                let reynolds = self.air.density_kg_m3 * blade_m_s * annulus.chord_m
                    / self.air.dynamic_viscosity_pa_s;
                let lift = |alpha: f64| self.propeller.polar().coefficients(alpha, reynolds).lift;
                let slope = (lift(alpha_rad) - lift(alpha_rad - SLOPE_STEP_RAD)) / SLOPE_STEP_RAD;
                slope * annulus.chord_m * blade_m_s * ratio * annulus.width_m
            })
            .sum();
        0.5 * f64::from(blade.blades()) * per_blade / disk_m2
    }

    /// The thrust after a step of [`PLOTTED_STEP`] from the hover.
    fn step(&self) -> Result<Step, RotorError> {
        let (before, after) = (
            self.at(moving(1.0, 0.0, 0.0)),
            self.at(moving(1.0 + PLOTTED_STEP, 0.0, 0.0)),
        );
        let steady_n = |held: &Held<'_>| -> Result<f64, RotorError> {
            Ok(self
                .propeller
                .solve(held.speed_rad_s, 0.0, &self.air)?
                .thrust_n)
        };
        let dt_s = 0.25 / f64::from(DEFAULT_PHYSICS_HZ);
        let mut flow = self.profile.hover();
        let samples = (0..=PLOTTED_STEPS)
            .map(|index| {
                if index > 0 {
                    flow = Rk4.step(&after, 0.0, &flow, dt_s);
                }
                Ok(Sample {
                    time_s: f64::from(index) * dt_s,
                    thrust_n: after.loads(&flow)?.loads.thrust_n,
                })
            })
            .collect::<Result<Vec<_>, RotorError>>()?;
        Ok(Step {
            before_n: steady_n(&before)?,
            after_n: steady_n(&after)?,
            samples,
        })
    }

    fn results(&self, vehicle: &'static str) -> Result<RotorResults, RotorError> {
        let hover = HOVER_SPEEDS
            .into_iter()
            .map(|speed| self.compare(moving(speed, 0.0, 0.0)))
            .collect::<Result<Vec<_>, RotorError>>()?;
        let compared = MOVING
            .into_iter()
            .map(|condition| self.compare(condition))
            .collect::<Result<Vec<_>, RotorError>>()?;
        Ok(RotorResults {
            vehicle,
            hover_rad_s: self.hover_rad_s,
            hover,
            moving: compared,
            lags: LAG_SPEEDS
                .into_iter()
                .map(|speed| self.lag(speed))
                .collect(),
            step: self.step()?,
        })
    }
}

impl Match {
    /// The settled thrust over the quasi-steady one, less 1.
    #[must_use]
    pub fn thrust(&self) -> f64 {
        self.settled.loads.thrust_n / self.steady.thrust_n - 1.0
    }

    /// The settled torque over the quasi-steady one, less 1.
    #[must_use]
    pub fn torque(&self) -> f64 {
        self.settled.loads.torque_n_m / self.steady.torque_n_m - 1.0
    }

    /// The settled H-force over the quasi-steady one, less 1; none with no edgewise speed.
    #[must_use]
    pub fn h_force(&self) -> Option<f64> {
        (self.condition.edgewise_m_s > 0.0)
            .then(|| self.settled.loads.h_force_n / self.steady.h_force_n - 1.0)
    }
}

impl Lag {
    /// The measured time constant over the theory's, less 1.
    #[must_use]
    pub fn difference(&self) -> f64 {
        self.measured_s / self.theory_s - 1.0
    }
}

/// The study: every condition, time constant and step of the two rotors.
///
/// # Errors
///
/// A [`MultirotorError`] only if a committed airframe were not valid, which tests rule out.
pub fn dynamic_inflow_study() -> Result<DynamicInflowStudy, MultirotorError> {
    let [example, _, x500] = vehicles::all()?;
    let rotors = [example, x500]
        .iter()
        .map(|vehicle| {
            Bench::of(vehicle)?
                .results(vehicle.name)
                .map_err(MultirotorError::Rotor)
        })
        .collect::<Result<Vec<_>, MultirotorError>>()?;
    Ok(DynamicInflowStudy { rotors })
}

/// The largest difference of thrust or torque in hover, as a fraction. A difference that is not
/// a number counts as infinite.
#[must_use]
pub fn largest_hover_difference(study: &DynamicInflowStudy) -> f64 {
    let points = study.rotors.iter().flat_map(|rotor| &rotor.hover);
    largest(points.flat_map(|point| [point.thrust(), point.torque()]))
}

/// The largest difference of a time constant from the theory's, as a fraction. A difference that
/// is not a number counts as infinite.
#[must_use]
pub fn largest_lag_difference(study: &DynamicInflowStudy) -> f64 {
    let lags = study.rotors.iter().flat_map(|rotor| &rotor.lags);
    largest(lags.map(Lag::difference))
}

fn largest(differences: impl Iterator<Item = f64>) -> f64 {
    differences
        .map(|value| {
            if value.is_nan() {
                f64::INFINITY
            } else {
                value.abs()
            }
        })
        .fold(0.0, f64::max)
}

/// True if both criteria hold.
#[must_use]
pub fn passed(study: &DynamicInflowStudy) -> bool {
    largest_hover_difference(study) <= HOVER_LIMIT && largest_lag_difference(study) <= LAG_LIMIT
}
