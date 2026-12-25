//! The engine flying what the reference has flown.

use mjk_aero::fixed_wing::Deflections;
use mjk_dynamics::{Rkmk4, World};
use mjk_env::Air;
use mjk_math::{Complex, DenseMatrix, Vec3, World as WorldFrame, eigenvalues};

use super::reference::{Doublet, Flight, Row};
use super::{AerosondeError, LIMIT};
use crate::analysis::{Trim, TrimTarget, linearize, trim};
use crate::config::{load_airframe, sea_level};
use crate::flight::fixed_wing::{
    ControlInputs, FixedWingPlant, FixedWingState, OpenLoopWing, PropulsorChoice,
};

/// Air density and gravity of the reference's parameters.
const DENSITY_KG_M3: f64 = 1.2682;
const GRAVITY_M_S2: f64 = 9.81;

const HZ: u32 = 1000;

/// Ticks from one sample of a doublet to the next.
const SAMPLE_TICKS: usize = 100;
/// The time between samples, s.
pub const SAMPLE_S: f64 = 0.1;

/// The sample at which a doublet begins, turns around and ends.
const BEGIN: usize = 10;
const AROUND: usize = 20;
const END: usize = 30;

/// Below this size a number's difference is taken as a share of this instead of itself: the
/// smallest effects are the difference of much larger ones.
const SMALLEST: f64 = 1e-3;

/// How far `found` is from `wanted`, as a share of it.
fn gap(found: f64, wanted: f64) -> f64 {
    let apart = (found - wanted).abs() / wanted.abs().max(SMALLEST);
    if apart.is_nan() { f64::INFINITY } else { apart }
}

/// The largest gap between numbers in pairs; infinite if there are not as many of both.
fn largest(found: &[f64], wanted: &[f64]) -> f64 {
    if found.len() != wanted.len() {
        return f64::INFINITY;
    }
    let pairs = found.iter().zip(wanted);
    pairs.fold(0.0, |most, (one, other)| gap(*one, *other).max(most))
}

/// The textbook's aircraft in its own air and gravity.
///
/// # Errors
///
/// An [`AerosondeError`] if the airframe's file does not make an aircraft.
pub fn textbook_plant() -> Result<FixedWingPlant, AerosondeError> {
    let text = include_str!("../../../../../airframes/aerosonde.toml");
    let airframe = load_airframe("aerosonde.toml", text)?.airframe;
    let air = Air {
        density_kg_m3: DENSITY_KG_M3,
        ..sea_level()
    };
    let down: Vec3<WorldFrame> = Vec3::new(0.0, 0.0, GRAVITY_M_S2);
    let plant = FixedWingPlant::from_airframe(&airframe, PropulsorChoice::default(), air, HZ);
    Ok(plant.map_err(AerosondeError::Aircraft)?.with_gravity(down))
}

/// The state in the reference's order; none if it has no attitude.
fn row(y: &FixedWingState) -> Option<Row> {
    let state = y.body.to_state()?;
    let velocity = state.q_wb.inverse().rotate(state.velocity_m_s);
    let (omega, angles) = (state.omega_rad_s, state.q_wb.to_euler());
    Some([
        velocity.x,
        velocity.y,
        velocity.z,
        omega.x,
        omega.y,
        omega.z,
        angles.roll_rad,
        angles.pitch_rad,
    ])
}

/// The largest gap between the eigenvalues found and those of the reference, each beside the one
/// nearest to it, as a share of its size. Those of a real matrix come in pairs `a ± bi`, so the size of
/// `b` says as much as `b`.
fn eigenvalue_gap(found: &[Complex], wanted: &[[f64; 2]]) -> f64 {
    if found.len() != wanted.len() {
        return f64::INFINITY;
    }
    let nearest = |[re, im]: &[f64; 2]| {
        let apart = found
            .iter()
            .map(|own| libm::hypot(own.re - re, own.im.abs() - im.abs()) / libm::hypot(*re, *im));
        apart.fold(f64::INFINITY, f64::min)
    };
    wanted.iter().map(nearest).fold(0.0, f64::max)
}

/// One steady flight beside the reference's: the largest difference of each kind, as a share.
#[derive(Clone, Debug, PartialEq)]
pub struct FlightCheck {
    /// The reference's numbers.
    pub reference: Flight,
    /// The engine's trim.
    pub trim: Trim,
    /// Of the state's numbers.
    pub state: f64,
    /// Of the controls'.
    pub controls: f64,
    /// Of the entries of `A`.
    pub a: f64,
    /// Of the entries of `B`.
    pub b: f64,
    /// Of the eigenvalues.
    pub eigenvalues: f64,
}

impl FlightCheck {
    /// The engine's own trim and linear model where the reference has its flight.
    ///
    /// # Errors
    ///
    /// [`AerosondeError::Engine`] if the engine finds no trim there.
    pub fn run(plant: &FixedWingPlant, flight: &Flight) -> Result<Self, AerosondeError> {
        let target = TrimTarget {
            airspeed_m_s: flight.airspeed_m_s,
            climb_rad: flight.climb_deg.to_radians(),
            turn_radius_m: flight.turn_radius_m,
        };
        let at = trim(plant, target)?;
        let model = linearize(plant, &at)?.whole;
        let state = row(&at.state).ok_or(AerosondeError::Missing("attitude in a trim"))?;
        let surfaces = at.controls.deflections;
        let controls = [
            surfaces.elevator_rad,
            surfaces.aileron_rad,
            surfaces.rudder_rad,
            at.controls.throttle,
        ];
        let (a, b) = (model.a.rows().flatten(), model.b.rows().flatten());
        Ok(Self {
            state: largest(&state, &flight.state),
            controls: largest(&controls, &flight.controls),
            a: largest(&a.copied().collect::<Vec<f64>>(), flight.a.as_flattened()),
            b: largest(&b.copied().collect::<Vec<f64>>(), flight.b.as_flattened()),
            eigenvalues: eigenvalue_gap(&eigenvalues(&model.a)?, &flight.eigenvalues),
            reference: flight.clone(),
            trim: at,
        })
    }

    /// The largest difference of all.
    #[must_use]
    pub fn largest(&self) -> f64 {
        [self.state, self.controls, self.a, self.b, self.eigenvalues]
            .into_iter()
            .fold(0.0, f64::max)
    }

    /// True if every difference is within [`LIMIT`].
    #[must_use]
    pub fn passed(&self) -> bool {
        self.largest() <= LIMIT
    }
}

/// A yaw damper's gain and the pole of its washout for the level flight, as the textbook computes
/// them from the linear model, beside the numbers it prints.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct YawDamper {
    /// The gain from the yaw rate to the rudder, s.
    pub gain_s: f64,
    /// The pole of the washout, rad/s: a tenth of the Dutch roll's natural frequency.
    pub washout_rad_s: f64,
}

impl YawDamper {
    /// What the authors print for this aircraft.
    pub const PRINTED: Self = Self {
        gain_s: 0.196,
        washout_rad_s: 0.45,
    };

    /// Half of the last digit of what they print.
    pub const ROUNDING: Self = Self {
        gain_s: 0.0005,
        washout_rad_s: 0.005,
    };

    /// The textbook's gain, which gives the Dutch roll a damping ratio of 1/√2, from the engine's
    /// linear model of `level`.
    ///
    /// # Errors
    ///
    /// [`AerosondeError::Engine`] if the aircraft does not linearize.
    pub fn of(plant: &FixedWingPlant, level: &FlightCheck) -> Result<Self, AerosondeError> {
        let model = linearize(plant, &level.trim)?.whole;
        let entry = |matrix: &DenseMatrix, row: usize, column: usize| {
            let own = matrix.rows().nth(row).and_then(|row| row.get(column));
            own.copied().ok_or(AerosondeError::Missing("such entry"))
        };
        let (y_v, y_r, y_d) = (
            entry(&model.a, 1, 1)?,
            entry(&model.a, 1, 5)?,
            entry(&model.b, 1, 2)?,
        );
        let (n_v, n_r, n_d) = (
            entry(&model.a, 5, 1)?,
            entry(&model.a, 5, 5)?,
            entry(&model.b, 5, 2)?,
        );
        let half = (n_r * n_d + y_d * n_v) / (n_d * n_d);
        let rest = (y_v * y_v + n_r * n_r + 2.0 * y_r * n_v) / (n_d * n_d);
        Ok(Self {
            gain_s: (half * half - rest).sqrt() - half,
            washout_rad_s: 0.1 * (y_v * n_r - y_r * n_v).sqrt(),
        })
    }

    /// True if both round to what the authors print.
    #[must_use]
    pub fn passed(&self) -> bool {
        (self.gain_s - Self::PRINTED.gain_s).abs() <= Self::ROUNDING.gain_s
            && (self.washout_rad_s - Self::PRINTED.washout_rad_s).abs()
                <= Self::ROUNDING.washout_rad_s
    }
}

/// The answer to a doublet beside the reference's.
#[derive(Clone, Debug, PartialEq)]
pub struct DoubletCheck {
    /// The reference's numbers.
    pub reference: Doublet,
    /// The engine's states at the same times.
    pub states: Vec<Row>,
}

/// The controls of `level` with the one called `name` moved by `by`.
fn moved(level: ControlInputs, name: &str, by: f64) -> Result<ControlInputs, AerosondeError> {
    let push = match name {
        "Elevator" => [by, 0.0, 0.0],
        "Aileron" => [0.0, by, 0.0],
        "Rudder" => [0.0, 0.0, by],
        _ => return Err(AerosondeError::Missing("such control")),
    };
    let [elevator, aileron, rudder] = push;
    let own = level.deflections;
    Ok(ControlInputs {
        deflections: Deflections {
            elevator_rad: own.elevator_rad + elevator,
            aileron_rad: own.aileron_rad + aileron,
            rudder_rad: own.rudder_rad + rudder,
        },
        throttle: level.throttle,
    })
}

impl DoubletCheck {
    /// The engine's flight from its own trim in `level`.
    ///
    /// # Errors
    ///
    /// [`AerosondeError::Missing`] if the doublet's name is not a control's.
    pub fn run(
        plant: &FixedWingPlant,
        level: &FlightCheck,
        doublet: &Doublet,
    ) -> Result<Self, AerosondeError> {
        let at = &level.trim;
        let flown = OpenLoopWing::new(plant.clone(), at.controls);
        let mut world = World::new(flown, Rkmk4, at.state, HZ).map_err(AerosondeError::World)?;
        let mut states = Vec::with_capacity(doublet.states.len());
        for sample in 0..doublet.states.len() {
            states.push(row(world.current()).ok_or(AerosondeError::Missing("attitude"))?);
            let by = match sample {
                BEGIN..AROUND => doublet.size_rad,
                AROUND..END => -doublet.size_rad,
                _ => 0.0,
            };
            let controls = moved(at.controls, &doublet.name, by)?;
            world.model_mut().command(controls);
            (0..SAMPLE_TICKS).for_each(|_| world.step());
        }
        Ok(Self {
            reference: doublet.clone(),
            states,
        })
    }

    /// The largest difference of the velocities, the rates and the angles, each as a share of the
    /// largest motion of its kind in the reference.
    #[must_use]
    pub fn gaps(&self) -> [f64; 3] {
        [0..3, 3..6, 6..8].map(|kind| {
            let part = |own: &Row| own.get(kind.clone()).map(<[f64]>::to_vec);
            let all = |rows: &[Row]| rows.iter().filter_map(part).collect::<Vec<Vec<f64>>>();
            let (found, wanted) = (all(&self.states), all(&self.reference.states));
            let still = vec![wanted.first().cloned().unwrap_or_default(); wanted.len()];
            farthest(&found, &wanted) / farthest(&wanted, &still)
        })
    }

    /// True if every difference is within [`LIMIT`].
    #[must_use]
    pub fn passed(&self) -> bool {
        self.states.len() == self.reference.states.len()
            && self.gaps().iter().all(|gap| *gap <= LIMIT)
    }
}

/// The largest difference between the numbers of `rows` and `others`; infinite if one is not a
/// number.
fn farthest(rows: &[Vec<f64>], others: &[Vec<f64>]) -> f64 {
    let pairs = rows.iter().flatten().zip(others.iter().flatten());
    pairs.fold(0.0, |most, (one, other)| {
        let apart = (one - other).abs();
        if apart.is_nan() {
            f64::INFINITY
        } else {
            apart.max(most)
        }
    })
}
