//! A multirotor's aerodynamic loads on its body ([#24](https://github.com/MatthewK84/MJKPhysics/issues/24)),
//! Eqs. (BODY-6) to (BODY-8): every rotor's loads at its hub, with the ground effect, placed on
//! the body, and the airframe's drag, summed about the center of mass. In wind
//! ([#54](https://github.com/MatthewK84/MJKPhysics/issues/54)) every rotor and the drag meet the air
//! at their own point, Eq. (VEH-9).
//!
//! [`Multirotor::loads`] is a pure function of the rigid-body state, the rotor speeds and the
//! air; gravity is left to the caller. The motors and the battery that turn the rotors join it
//! in the vehicle plant ([`crate::flight::plant`],
//! [#114](https://github.com/MatthewK84/MJKPhysics/issues/114)).

mod loading;

use std::fmt;

use mjk_aero::body::{BodyError, GroundEffect, ParasiteDrag, ground_effect, hover_induced_m_s};
use mjk_aero::rotor::{
    InflowProfile, ObliqueValidity, Propeller, RelativeWind, RotorError, RotorLoads, RotorModel,
    Spin,
};
use mjk_dynamics::{Loads, RigidBodyState};
use mjk_env::Air;
use mjk_env::wind::WindSample;
use mjk_math::{Body, Rotation, Vec3, World};

use crate::config::{Airframe, RotorChoice, RotorModelError, inflow_profile, rotor_model};
use crate::rotor_inflow::{DiskAxes, RotorInflow};

pub use loading::RotorLoading;

/// The most rotors a multirotor has.
pub const MAX_ROTORS: usize = 8;

/// One rotor as the body sees it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleRotor {
    /// The hub, from the center of mass, body axes, m.
    pub hub_b: Vec3<Body>,
    /// The unit direction of thrust, body axes.
    pub axis_b: Vec3<Body>,
    /// Which way it turns about its axis.
    pub spin: Spin,
    /// Its tip radius, m.
    pub radius_m: f64,
    /// Its loads model.
    pub model: RotorModel,
    /// The spread of its induced flow, if that is a state; its model is then tier 3.
    pub inflow: Option<InflowProfile>,
}

impl VehicleRotor {
    /// The blades and the spread of the induced flow, if that is a state.
    const fn dynamic(&self) -> Option<(&Propeller, &InflowProfile)> {
        match (&self.model, &self.inflow) {
            (RotorModel::BemtOblique(propeller), Some(profile)) => Some((propeller, profile)),
            _ => None,
        }
    }
}

/// Why a multirotor's loads could not be found.
#[derive(Clone, Debug, PartialEq)]
pub enum VehicleError {
    /// Not 1 to [`MAX_ROTORS`] rotors.
    RotorCount {
        /// How many there were.
        rotors: usize,
    },
    /// A rotor's axis is not a unit vector, or its hub or radius is not finite and positive.
    Geometry {
        /// The rotor, counted from 0.
        index: usize,
    },
    /// A rotor's induced flow is a state, but its model is not tier 3.
    Inflow {
        /// The rotor, counted from 0.
        index: usize,
    },
    /// Not one speed per rotor.
    Speeds {
        /// The rotors.
        expected: usize,
        /// The speeds.
        found: usize,
    },
    /// A rotor has no model at the tier asked for.
    NoModel {
        /// The rotor, counted from 0.
        index: usize,
    },
    /// The airframe's data could not be made into rotor models.
    Model(RotorModelError),
    /// A rotor model refused its inputs.
    Rotor {
        /// The rotor, counted from 0.
        index: usize,
        /// What it refused.
        error: RotorError,
    },
    /// The drag or ground-effect model refused its inputs.
    Body(BodyError),
}

impl fmt::Display for VehicleError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::RotorCount { rotors } => write!(
                f,
                "a multirotor has 1 to {MAX_ROTORS} rotors; found {rotors}"
            ),
            Self::Geometry { index } => write!(
                f,
                "rotor {index} needs a unit axis, a finite hub and a positive radius"
            ),
            Self::Inflow { index } => write!(
                f,
                "rotor {index} needs the `bemt-oblique` model for dynamic inflow"
            ),
            Self::Speeds { expected, found } => {
                write!(f, "expected {expected} rotor speeds; found {found}")
            }
            Self::NoModel { index } => write!(f, "rotor {index} has no rotor model"),
            Self::Model(error) => write!(f, "{error}"),
            Self::Rotor { index, error } => write!(f, "rotor {index}: {error}"),
            Self::Body(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for VehicleError {}

/// One rotor's share of the loads, and its flags.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RotorShare {
    /// Its force on the body, body axes, N.
    pub force_b: Vec3<Body>,
    /// Its moment about the center of mass, body axes, N·m.
    pub moment_b: Vec3<Body>,
    /// The torque it takes from its motor in steady state, its aerodynamic torque `Q`, N·m.
    pub torque_n_m: f64,
    /// Its ground effect.
    pub ground: GroundEffect,
    /// The rotor model's flags.
    pub validity: ObliqueValidity,
    /// The rate of its induced flow, if that is a state.
    pub inflow_rate: RotorInflow,
    /// The air did not pass down through the disk, so its wake was held, Eq. (ROTF-17).
    pub inflow_held: bool,
}

impl RotorShare {
    /// Leaves the share `left` of the loads.
    fn scale(&mut self, left: f64) {
        self.force_b = self.force_b * left;
        self.moment_b = self.moment_b * left;
        self.torque_n_m *= left;
    }
}

/// A multirotor's aerodynamic loads at one state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleLoads {
    /// The sum about the center of mass, without gravity.
    pub loads: Loads,
    /// The airframe's drag, body axes, N.
    pub drag_b: Vec3<Body>,
    /// Each rotor's share, in the order of the rotors; entries past the last rotor are zero.
    pub rotors: [RotorShare; MAX_ROTORS],
}

/// The rotors and drag of a multirotor.
#[derive(Clone, Debug, PartialEq)]
pub struct Multirotor {
    rotors: Vec<VehicleRotor>,
    drag: Option<ParasiteDrag>,
    /// The share of its loads that each rotor still gives.
    left: [f64; MAX_ROTORS],
    /// The share that faults leave of that, Eq. (FLT-2).
    unharmed: [f64; MAX_ROTORS],
}

/// How far from one a rotor axis's length may be: 2⁻⁴⁰, about 9·10⁻¹³.
pub const UNIT_TOLERANCE: f64 = 1.0 / 1_099_511_627_776.0;

/// True when `value` is a unit vector to within [`UNIT_TOLERANCE`].
fn is_unit(value: Vec3<Body>) -> bool {
    value.is_finite() && (value.norm() - 1.0).abs() <= UNIT_TOLERANCE
}

impl Multirotor {
    /// A multirotor of `rotors` with the airframe drag `drag`, if any.
    ///
    /// # Errors
    ///
    /// A [`VehicleError`] for no rotors or more than [`MAX_ROTORS`], or a rotor without a unit
    /// axis, a finite hub or a positive radius, or with a spread of its induced flow at a tier
    /// other than 3.
    pub fn new(
        rotors: Vec<VehicleRotor>,
        drag: Option<ParasiteDrag>,
    ) -> Result<Self, VehicleError> {
        if !(1..=MAX_ROTORS).contains(&rotors.len()) {
            return Err(VehicleError::RotorCount {
                rotors: rotors.len(),
            });
        }
        let bad = rotors.iter().position(|rotor| {
            let radius = rotor.radius_m.is_finite() && rotor.radius_m > 0.0;
            !(radius && rotor.hub_b.is_finite() && is_unit(rotor.axis_b))
        });
        if let Some(index) = bad {
            return Err(VehicleError::Geometry { index });
        }
        let unusable = rotors
            .iter()
            .position(|rotor| rotor.inflow.is_some() && rotor.dynamic().is_none());
        if let Some(index) = unusable {
            return Err(VehicleError::Inflow { index });
        }
        Ok(Self {
            rotors,
            drag,
            left: [1.0; MAX_ROTORS],
            unharmed: [1.0; MAX_ROTORS],
        })
    }

    /// Leaves each rotor the share `left` of its loads, Eq. (CRA-4): 1 for a whole propeller, 0 for
    /// none.
    pub const fn set_left(&mut self, left: [f64; MAX_ROTORS]) {
        self.left = left;
    }

    /// Leaves `rotor` the share `remaining` of the loads that it still gives, Eq. (FLT-2).
    pub fn damage(&mut self, rotor: usize, remaining: f64) {
        if let Some(own) = self.unharmed.get_mut(rotor) {
            *own *= remaining;
        }
    }

    /// Measures the hubs and the drag from a center of mass that has moved by `by_m`.
    pub fn recenter(&mut self, by_m: Vec3<Body>) {
        for rotor in &mut self.rotors {
            rotor.hub_b -= by_m;
        }
        if let Some(drag) = &mut self.drag {
            drag.recenter(by_m);
        }
    }

    /// The airframe's multirotor, every rotor with the tier and inflow of `choice`, or else those
    /// its propeller names.
    ///
    /// # Errors
    ///
    /// A [`VehicleError`] if a rotor has no model at that tier or its model cannot be built, or
    /// as [`Multirotor::new`].
    pub fn from_airframe(
        airframe: &Airframe,
        choice: impl Into<RotorChoice>,
    ) -> Result<Self, VehicleError> {
        let choice = choice.into();
        let cg_m = airframe.mass.cg_m();
        let mut rotors = Vec::with_capacity(airframe.rotors.len());
        for (index, rotor) in airframe.rotors.iter().enumerate() {
            let model = rotor_model(airframe, rotor, choice.tier)
                .map_err(VehicleError::Model)?
                .ok_or(VehicleError::NoModel { index })?;
            let inflow = inflow_profile(airframe, rotor, choice).map_err(VehicleError::Model)?;
            let diameter_m = airframe
                .propellers
                .get(&rotor.propeller)
                .map_or(f64::NAN, |propeller| propeller.diameter_m);
            rotors.push(VehicleRotor {
                hub_b: rotor.position_m - cg_m,
                axis_b: rotor.axis,
                spin: rotor.spin.sense(),
                radius_m: 0.5 * diameter_m,
                model,
                inflow,
            });
        }
        let drag = airframe
            .drag
            .map(|drag| {
                let center = drag.center_of_pressure_m.unwrap_or(cg_m);
                ParasiteDrag::new(drag.area_m2, center - cg_m)
            })
            .transpose()
            .map_err(VehicleError::Body)?;
        Self::new(rotors, drag)
    }

    /// The rotors.
    #[must_use]
    pub fn rotors(&self) -> &[VehicleRotor] {
        &self.rotors
    }

    /// The airframe drag.
    #[must_use]
    pub const fn drag(&self) -> Option<&ParasiteDrag> {
        self.drag.as_ref()
    }

    /// The aerodynamic loads in `state`, the rotors turning at `speeds_rad_s` in the order of
    /// [`Multirotor::rotors`], in `air` that is still relative to the ground, Eq. (BODY-8). A
    /// rotor at zero speed is stopped and carries nothing. The induced flow is quasi-steady even
    /// for a rotor that has it as a state; [`Multirotor::loads_in`] takes the states.
    ///
    /// # Errors
    ///
    /// A [`VehicleError`] for a speed count that does not match the rotors, or a rotor, drag or
    /// ground-effect model that refuses its inputs, such as a negative rotor speed.
    pub fn loads(
        &self,
        state: &RigidBodyState,
        speeds_rad_s: &[f64],
        air: &Air,
    ) -> Result<VehicleLoads, VehicleError> {
        self.loads_in(state, speeds_rad_s, &[], air, None)
    }

    /// True if any rotor's induced flow is a state.
    #[must_use]
    pub fn has_inflow_states(&self) -> bool {
        self.rotors.iter().any(|rotor| rotor.inflow.is_some())
    }

    /// As [`Multirotor::loads`], with the rotors' induced flow `inflow` in the order of
    /// [`Multirotor::rotors`], Eqs. (VEH-7) and (VEH-8), and in `wind`, still air if none, Eq.
    /// (VEH-9). A rotor without the state, or past the end of `inflow`, is quasi-steady.
    ///
    /// # Errors
    ///
    /// As [`Multirotor::loads`].
    pub fn loads_in(
        &self,
        state: &RigidBodyState,
        speeds_rad_s: &[f64],
        inflow: &[RotorInflow],
        air: &Air,
        wind: Option<&WindSample>,
    ) -> Result<VehicleLoads, VehicleError> {
        if speeds_rad_s.len() != self.rotors.len() {
            return Err(VehicleError::Speeds {
                expected: self.rotors.len(),
                found: speeds_rad_s.len(),
            });
        }
        let q_bw = state.q_wb.inverse();
        let at = Hub {
            state,
            velocity_b: q_bw.rotate(state.velocity_m_s),
            air,
            wind,
        };
        let mut total = VehicleLoads {
            loads: Loads::default(),
            drag_b: Vec3::zero(),
            rotors: [RotorShare::default(); MAX_ROTORS],
        };
        let mut force_b = Vec3::zero();
        let slots = total.rotors.iter_mut().zip(&self.rotors).zip(speeds_rad_s);
        let shares = self.left.iter().zip(&self.unharmed);
        for (index, (((slot, rotor), &speed), (left, unharmed))) in slots.zip(shares).enumerate() {
            *slot = at
                .share(rotor, speed, inflow.get(index))
                .map_err(|error| match error {
                    ShareError::Rotor(error) => VehicleError::Rotor { index, error },
                    ShareError::Body(error) => VehicleError::Body(error),
                })?;
            slot.scale(left * unharmed);
            force_b += slot.force_b;
            total.loads.moment_b += slot.moment_b;
        }
        if let Some(drag) = &self.drag {
            let through_b = at.through_air_b(at.velocity_b, drag.lever_m());
            total.drag_b = drag.force_b(through_b, air.density_kg_m3);
            force_b += total.drag_b;
            total.loads.moment_b += drag.moment_b(total.drag_b);
        }
        total.loads.force_w = state.q_wb.rotate(force_b);
        Ok(total)
    }
}

/// Why one rotor's share could not be found.
enum ShareError {
    Rotor(RotorError),
    Body(BodyError),
}

/// What every rotor shares: the body's state, its velocity in body axes, and the air.
struct Hub<'a> {
    state: &'a RigidBodyState,
    velocity_b: Vec3<Body>,
    air: &'a Air,
    wind: Option<&'a WindSample>,
}

/// The rotor's axes in body axes and its relative wind, Eq. (BODY-6): `z` along the thrust,
/// `x` along the hub's motion through the air in the disk plane, `y = z × x`. With no motion in the disk plane
/// every tier gives no in-plane force or hub moment, so `x` and `y` are left zero.
pub(crate) fn rotor_axes(
    axis_b: Vec3<Body>,
    hub_velocity_b: Vec3<Body>,
) -> ([Vec3<Body>; 3], RelativeWind) {
    let axial_m_s = hub_velocity_b.dot(axis_b);
    let in_plane = hub_velocity_b - axis_b * axial_m_s;
    let edgewise_m_s = in_plane.norm();
    let x = if edgewise_m_s > 0.0 {
        in_plane / edgewise_m_s
    } else {
        Vec3::zero()
    };
    let wind = RelativeWind {
        axial_m_s,
        edgewise_m_s,
    };
    ([x, axis_b.cross(x), axis_b], wind)
}

/// Any two directions across the disk, for a hub with no motion in its plane: the rotor's loads
/// are then the same whichever they are.
pub(crate) fn still_axes(axis_b: Vec3<Body>) -> DiskAxes {
    let along = if axis_b.x.abs() < 0.5 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let across = along - axis_b * along.dot(axis_b);
    let x = across / across.norm();
    DiskAxes {
        x,
        y: axis_b.cross(x),
    }
}

/// A rotor's loads in rotor axes, with the rate of its induced flow in body axes.
struct Turning {
    loads: RotorLoads,
    rate: RotorInflow,
    held: bool,
}

impl Hub<'_> {
    /// The velocity through the air of a point `lever_b` from the center of mass that moves at
    /// `velocity_b` over the ground, body axes, Eq. (VEH-9).
    fn through_air_b(&self, velocity_b: Vec3<Body>, lever_b: Vec3<Body>) -> Vec3<Body> {
        let q_wb = self.state.q_wb;
        self.wind.map_or(velocity_b, |wind| {
            velocity_b - q_wb.inverse().rotate(wind.at(q_wb.rotate(lever_b)))
        })
    }

    /// The rotor's force and moment on the body at `speed_rad_s`, Eq. (BODY-7), in the induced
    /// flow `inflow` if that is a state.
    fn share(
        &self,
        rotor: &VehicleRotor,
        speed_rad_s: f64,
        inflow: Option<&RotorInflow>,
    ) -> Result<RotorShare, ShareError> {
        let ground_b = self.velocity_b + self.state.omega_rad_s.cross(rotor.hub_b);
        let hub_velocity_b = self.through_air_b(ground_b, rotor.hub_b);
        let ([x, y, z], wind) = rotor_axes(rotor.axis_b, hub_velocity_b);
        let dynamic = rotor.dynamic().zip(inflow);
        let axes = if dynamic.is_some() && wind.edgewise_m_s <= 0.0 {
            still_axes(z)
        } else {
            DiskAxes { x, y }
        };
        if speed_rad_s.to_bits() == 0.0_f64.to_bits() {
            let inflow_rate =
                dynamic.map_or_else(RotorInflow::default, |((blades, profile), now)| {
                    let harmonics = now.harmonics(&axes, rotor.spin);
                    let rate = blades.stopped_inflow_rate(wind, profile, &harmonics);
                    RotorInflow::from_harmonics(&rate, &axes, rotor.spin)
                });
            return Ok(RotorShare {
                inflow_rate,
                ..RotorShare::default()
            });
        }
        let turning = self.turning(rotor, speed_rad_s, inflow, (&axes, wind))?;
        let loads = &turning.loads;
        let ground = self.ground(rotor, loads, wind.edgewise_m_s)?;
        let force_b = z * (loads.thrust_n * ground.ratio) - axes.x * loads.h_force_n
            + axes.y * loads.side_force_n;
        let reaction = match rotor.spin {
            Spin::CounterClockwise => -loads.torque_n_m,
            Spin::Clockwise => loads.torque_n_m,
        };
        let moment_b = rotor.hub_b.cross(force_b)
            + z * reaction
            + axes.x * loads.roll_moment_n_m
            + axes.y * loads.pitch_moment_n_m;
        Ok(RotorShare {
            force_b,
            moment_b,
            torque_n_m: loads.torque_n_m,
            ground,
            validity: loads.validity,
            inflow_rate: turning.rate,
            inflow_held: turning.held,
        })
    }

    /// The loads of a turning rotor in `wind`, with the harmonics of its induced flow about
    /// `axes`, Eqs. (VEH-7) and (VEH-8).
    fn turning(
        &self,
        rotor: &VehicleRotor,
        speed_rad_s: f64,
        inflow: Option<&RotorInflow>,
        (axes, wind): (&DiskAxes, RelativeWind),
    ) -> Result<Turning, ShareError> {
        let Some(((blades, profile), now)) = rotor.dynamic().zip(inflow) else {
            let loads = rotor
                .model
                .loads(speed_rad_s, wind, rotor.spin, self.air)
                .map_err(ShareError::Rotor)?;
            return Ok(Turning {
                loads,
                rate: RotorInflow::default(),
                held: false,
            });
        };
        let harmonics = now.harmonics(axes, rotor.spin);
        let solved = blades
            .solve_with_inflow(speed_rad_s, wind, rotor.spin, self.air, profile, &harmonics)
            .map_err(ShareError::Rotor)?;
        Ok(Turning {
            loads: solved.loads,
            rate: RotorInflow::from_harmonics(&solved.rate, axes, rotor.spin),
            held: solved.held,
        })
    }

    /// The ground effect at the rotor's hub over flat ground at Down = 0, Eqs. (BODY-3) to
    /// (BODY-5).
    fn ground(
        &self,
        rotor: &VehicleRotor,
        loads: &RotorLoads,
        edgewise_m_s: f64,
    ) -> Result<GroundEffect, ShareError> {
        let q_wb: Rotation<World, Body> = self.state.q_wb;
        let hub_w = self.state.position_m + q_wb.rotate(rotor.hub_b);
        let up = -q_wb.rotate(rotor.axis_b).z;
        let tilt_rad = libm::acos(up.clamp(-1.0, 1.0));
        let induced = hover_induced_m_s(loads.thrust_n, rotor.radius_m, self.air.density_kg_m3);
        ground_effect(rotor.radius_m, -hub_w.z, edgewise_m_s, induced, tilt_rad)
            .map_err(ShareError::Body)
    }
}
