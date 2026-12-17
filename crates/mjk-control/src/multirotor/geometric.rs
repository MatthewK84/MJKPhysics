//! The geometric tracking controller on SE(3) of Lee et al. (2010), Eqs. (MRC-14) to
//! (MRC-17), with the desired body rates and angular acceleration fed forward from the flat
//! outputs (Mellinger and Kumar). One loop holds position and attitude together; its gains are
//! in acceleration units, scaled by the vehicle's mass and inertia.
//!
//! Three changes from the 2010 paper let it recover from any attitude on a vehicle whose motors
//! lag: the attitude error is the large-angle form of Lee (2012), which grows as `sin(θ/2)` rather
//! than shrinking as `sin θ` past a quarter turn; the rate the attitude error asks for is capped,
//! as the cascade's is, so the vehicle never spins faster than its lagging rotors can stop; and
//! the commanded attitude's tilt is capped, so the large position errors of a start do not ask
//! for a tumble. Within the caps the law is Lee's. The vehicle's own attitude is not capped.

use mjk_dynamics::RigidBodyState;
use mjk_math::{Body, Rotation, Vec3, World};

use super::cascade::VehicleLimits;
use super::flat::{FlatOutput, axes_for, flat_state};
use super::gains::{GainError, GainKind};
use super::modes::Setpoint;
use crate::allocation::Wrench;

/// The smallest commanded thrust per unit mass, m/s², that sets the attitude; below it the last
/// attitude setpoint is kept.
const MIN_COMMANDED_THRUST: f64 = 1e-6;

/// The smallest `1 + tr(R_dᵀR)` the attitude error divides by: it is zero only a half-turn from
/// the setpoint, where the error has no direction.
const MIN_HALF_TURN_DISTANCE: f64 = 1e-12;

/// The geometric controller's gains, in acceleration units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeometricGains {
    /// Acceleration, m/s², per meter of position error, `k_x / m`, 1/s².
    pub position_k: f64,
    /// Acceleration, m/s², per m/s of velocity error, `k_v / m`, 1/s.
    pub velocity_k: f64,
    /// Angular acceleration, rad/s², per unit of attitude error, `J⁻¹ k_R`, 1/s².
    pub attitude_k: f64,
    /// Angular acceleration, rad/s², per rad/s of rate error, `J⁻¹ k_Ω`, 1/s.
    pub rate_k: f64,
    /// The largest tilt of the commanded attitude from the vertical, rad.
    pub max_tilt_rad: f64,
    /// The largest body rate the attitude error asks for, rad/s.
    pub max_rate_rad_s: f64,
}

impl Default for GeometricGains {
    /// Gains that fly the documented figure-eight and recovery on the example quadrotor.
    fn default() -> Self {
        Self {
            position_k: 6.25,
            velocity_k: 4.5,
            attitude_k: 150.0,
            rate_k: 30.0,
            max_tilt_rad: 35.0_f64.to_radians(),
            max_rate_rad_s: 4.0,
        }
    }
}

/// A geometric gain's name in the airframe file and its kind.
pub const GEOMETRIC_GAIN_NAMES: [(&str, GainKind); 6] = [
    ("position_k", GainKind::PerSecondSquared),
    ("velocity_k", GainKind::PerSecond),
    ("attitude_k", GainKind::PerSecondSquared),
    ("rate_k", GainKind::PerSecond),
    ("max_tilt", GainKind::Angle),
    ("max_rate", GainKind::AngularRate),
];

/// The kind of the geometric gain named `name`, if there is one.
#[must_use]
pub fn geometric_gain_kind(name: &str) -> Option<GainKind> {
    GEOMETRIC_GAIN_NAMES
        .iter()
        .find(|(known, _)| *known == name)
        .map(|(_, kind)| *kind)
}

impl GeometricGains {
    /// These gains with the one named `name` set to `value`, in SI units.
    ///
    /// # Errors
    ///
    /// A [`GainError`] for a name that is not in [`GEOMETRIC_GAIN_NAMES`], or a value that is
    /// negative or not finite.
    pub fn with(mut self, name: &str, value: f64) -> Result<Self, GainError> {
        if !(value.is_finite() && value >= 0.0) {
            return Err(GainError::Value {
                name: name.to_owned(),
                value,
            });
        }
        let slot = match name {
            "position_k" => &mut self.position_k,
            "velocity_k" => &mut self.velocity_k,
            "attitude_k" => &mut self.attitude_k,
            "rate_k" => &mut self.rate_k,
            "max_tilt" => &mut self.max_tilt_rad,
            "max_rate" => &mut self.max_rate_rad_s,
            _ => return Err(GainError::Unknown(name.to_owned())),
        };
        *slot = value;
        Ok(self)
    }
}

/// The reference the geometric controller tracks for `setpoint` with the vehicle in `state`:
/// a position held, a velocity flown from where the vehicle is, or a trajectory. `None` for the
/// pilot's modes (acro, angle and altitude hold), which the cascade flies.
#[must_use]
pub fn reference_for(setpoint: &Setpoint, state: &RigidBodyState) -> Option<FlatOutput> {
    match *setpoint {
        Setpoint::Position {
            position_m,
            yaw_rad,
        } => Some(FlatOutput::hold(position_m, yaw_rad)),
        Setpoint::Velocity {
            velocity_m_s,
            yaw_rad,
        } => Some(FlatOutput {
            velocity_m_s,
            ..FlatOutput::hold(state.position_m, yaw_rad)
        }),
        Setpoint::Track(reference) => Some(reference),
        Setpoint::Acro { .. } | Setpoint::Angle { .. } | Setpoint::AltitudeHold { .. } => None,
    }
}

/// True if the geometric controller flies `setpoint`: a position, a velocity or a trajectory,
/// not the pilot's modes.
#[must_use]
pub const fn tracks(setpoint: &Setpoint) -> bool {
    matches!(
        setpoint,
        Setpoint::Position { .. } | Setpoint::Velocity { .. } | Setpoint::Track(_)
    )
}

/// The geometric controller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geometric {
    gains: GeometricGains,
    attitude_setpoint: Option<Rotation<World, Body>>,
}

impl Geometric {
    /// A controller with `gains`, with no attitude asked for yet.
    #[must_use]
    pub const fn new(gains: GeometricGains) -> Self {
        Self {
            gains,
            attitude_setpoint: None,
        }
    }

    /// The gains.
    #[must_use]
    pub const fn gains(&self) -> &GeometricGains {
        &self.gains
    }

    /// The attitude asked for on the last update.
    #[must_use]
    pub const fn attitude_setpoint(&self) -> Option<Rotation<World, Body>> {
        self.attitude_setpoint
    }

    /// The wrench that flies the vehicle in `state` along `reference`, Eqs. (MRC-14) to
    /// (MRC-17).
    pub fn update(
        &mut self,
        reference: &FlatOutput,
        state: &RigidBodyState,
        limits: &VehicleLimits,
    ) -> Wrench {
        let g = limits.gravity_m_s2;
        // Eq. (MRC-14): the thrust per unit mass, as a vector, that drives the errors to zero.
        let position_error = state.position_m - reference.position_m;
        let velocity_error = state.velocity_m_s - reference.velocity_m_s;
        let wanted = position_error * self.gains.position_k
            + velocity_error * self.gains.velocity_k
            + Vec3::<World>::new(0.0, 0.0, g)
            - reference.acceleration_m_s2;
        // Eq. (MRC-15): the collective thrust is its part along the body's axis.
        let b3 = state.q_wb.rotate(Vec3::<Body>::new(0.0, 0.0, 1.0));
        let along = limits.mass_kg * wanted.dot(b3);
        let thrust_n = if along.is_nan() {
            0.0
        } else {
            along.min(limits.max_thrust_n).max(0.0)
        };
        let commanded = desired_attitude(
            tilt_capped(wanted, self.gains.max_tilt_rad),
            reference.yaw_rad,
        );
        if commanded.is_some() {
            self.attitude_setpoint = commanded;
        }
        let setpoint = self.attitude_setpoint.unwrap_or(state.q_wb);
        let alpha = self.angular_acceleration(reference, state, setpoint, g);
        let inertia = limits.inertia_kg_m2;
        let omega = state.omega_rad_s;
        Wrench {
            thrust_n,
            moment_b: inertia * alpha + omega.cross(inertia * omega),
        }
    }

    /// The angular acceleration toward `setpoint`, Eqs. (MRC-16) and (MRC-17):
    /// `α = −k_Ω (Ω − RᵀR_d Ω_d − Ω_e) − Ω × RᵀR_d Ω_d + RᵀR_d Ω̇_d`, where the rate the attitude
    /// error asks for, `Ω_e = −(k_R / k_Ω) e_R`, is held to its largest magnitude; the desired
    /// rates and angular acceleration come from the flat outputs of `reference`.
    fn angular_acceleration(
        &self,
        reference: &FlatOutput,
        state: &RigidBodyState,
        setpoint: Rotation<World, Body>,
        gravity_m_s2: f64,
    ) -> Vec3<Body> {
        let (rates_d, acceleration_d) = flat_state(reference, gravity_m_s2)
            .map_or((Vec3::zero(), Vec3::zero()), |flat| {
                (flat.rates_rad_s, flat.angular_acceleration_rad_s2)
            });
        let to_body = state.q_wb.inverse() * setpoint;
        let rates_ff = to_body.rotate(rates_d);
        let omega = state.omega_rad_s;
        let correcting = correction_rate(
            attitude_error(state.q_wb, setpoint),
            self.gains.attitude_k,
            self.gains.rate_k,
            self.gains.max_rate_rad_s,
        );
        (omega - rates_ff - correcting) * (-self.gains.rate_k) - omega.cross(rates_ff)
            + to_body.rotate(acceleration_d)
    }
}

/// The body rate that corrects `attitude_error`, Eq. (MRC-17): `−(k_R / k_Ω) e_R`, held to
/// `max_rate_rad_s`; none if `rate_k` is zero.
#[must_use]
pub fn correction_rate(
    attitude_error: Vec3<Body>,
    attitude_k: f64,
    rate_k: f64,
    max_rate_rad_s: f64,
) -> Vec3<Body> {
    if rate_k.is_nan() || rate_k <= 0.0 {
        return Vec3::zero();
    }
    let wanted = attitude_error * (-attitude_k / rate_k);
    let length = wanted.norm();
    let most = max_rate_rad_s.max(0.0);
    if length > most {
        return wanted * (most / length);
    }
    wanted
}

/// `wanted`, thrust per unit mass, world axes, with its horizontal part cut so that it tilts at
/// most `max_tilt_rad` from the vertical, Eq. (MRC-15); straight up if it does not point up.
#[must_use]
pub fn tilt_capped(wanted: Vec3<World>, max_tilt_rad: f64) -> Vec3<World> {
    let up = wanted.z;
    if up.is_nan() || up <= MIN_COMMANDED_THRUST {
        return Vec3::new(0.0, 0.0, 1.0);
    }
    let horizontal = libm::hypot(wanted.x, wanted.y);
    let most = up * libm::tan(max_tilt_rad.clamp(0.0, core::f64::consts::FRAC_PI_2));
    if horizontal > most {
        let scale = most / horizontal;
        return Vec3::new(wanted.x * scale, wanted.y * scale, up);
    }
    wanted
}

/// The attitude whose thrust axis lies along `wanted`, thrust per unit mass, world axes, with
/// the nose toward `yaw_rad`, Eq. (MRC-10); `None` if `wanted` is too short or lies along the
/// heading.
#[must_use]
pub fn desired_attitude(wanted: Vec3<World>, yaw_rad: f64) -> Option<Rotation<World, Body>> {
    let length = wanted.norm();
    if !(length.is_finite() && length > MIN_COMMANDED_THRUST) {
        return None;
    }
    axes_for(wanted * (1.0 / length), yaw_rad)?.rotation()
}

/// The attitude error of `current` from `setpoint`, Eq. (MRC-16), Lee's large-angle form scaled
/// to one radian per radian near the setpoint: `e_R = (R_dᵀR − RᵀR_d)^∨ / √(1 + tr R_dᵀR)`, body
/// axes. Its length is `2 sin(θ/2)` for an angle `θ` between them; a half-turn away, where the
/// error has no direction, it is zero.
#[must_use]
pub fn attitude_error(
    current: Rotation<World, Body>,
    setpoint: Rotation<World, Body>,
) -> Vec3<Body> {
    let m = (setpoint.inverse() * current).matrix();
    let at = |row: usize, column: usize| {
        m.get(row)
            .and_then(|values| values.get(column))
            .copied()
            .unwrap_or(0.0)
    };
    let distance = 1.0 + at(0, 0) + at(1, 1) + at(2, 2);
    let scale = 1.0 / distance.max(MIN_HALF_TURN_DISTANCE).sqrt();
    Vec3::new(
        scale * (at(2, 1) - at(1, 2)),
        scale * (at(0, 2) - at(2, 0)),
        scale * (at(1, 0) - at(0, 1)),
    )
}
