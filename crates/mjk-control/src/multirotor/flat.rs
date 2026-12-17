//! Differential flatness, Eqs. (MRC-9) to (MRC-12): a multirotor's position and heading, with
//! their derivatives, fix its attitude, its thrust, its body rates and its angular acceleration
//! (Mellinger and Kumar). The geometric controller feeds them forward.
//!
//! World axes are north, east, down; the thrust acts along body `−z`; the heading `ψ` turns the
//! nose from north toward east.

use mjk_math::{Body, Rotation, Vec3, World};

/// The smallest thrust per unit mass, m/s², for which the attitude is defined: below it the
/// vehicle is in free fall and any attitude will do.
const MIN_SPECIFIC_THRUST: f64 = 1e-9;

/// The smallest `b1 · b1c` for which the heading fixes the yaw rate: at zero the nose points
/// straight up or down.
const MIN_HEADING_PROJECTION: f64 = 1e-9;

/// A point on a trajectory in the flat outputs: position and its derivatives up to snap, and
/// heading and its derivatives up to the second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlatOutput {
    /// Position, world axes, m.
    pub position_m: Vec3<World>,
    /// Velocity, m/s.
    pub velocity_m_s: Vec3<World>,
    /// Acceleration, m/s².
    pub acceleration_m_s2: Vec3<World>,
    /// Jerk, m/s³.
    pub jerk_m_s3: Vec3<World>,
    /// Snap, m/s⁴.
    pub snap_m_s4: Vec3<World>,
    /// Heading, rad.
    pub yaw_rad: f64,
    /// Heading rate, rad/s.
    pub yaw_rate_rad_s: f64,
    /// Heading acceleration, rad/s².
    pub yaw_acceleration_rad_s2: f64,
}

impl FlatOutput {
    /// At rest at `position_m`, facing `yaw_rad`.
    #[must_use]
    pub const fn hold(position_m: Vec3<World>, yaw_rad: f64) -> Self {
        Self {
            position_m,
            velocity_m_s: Vec3::new(0.0, 0.0, 0.0),
            acceleration_m_s2: Vec3::new(0.0, 0.0, 0.0),
            jerk_m_s3: Vec3::new(0.0, 0.0, 0.0),
            snap_m_s4: Vec3::new(0.0, 0.0, 0.0),
            yaw_rad,
            yaw_rate_rad_s: 0.0,
            yaw_acceleration_rad_s2: 0.0,
        }
    }
}

/// The body's axes in world axes, and the heading's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axes {
    /// Body `x`, the nose.
    pub b1: Vec3<World>,
    /// Body `y`, the right.
    pub b2: Vec3<World>,
    /// Body `z`, down through the body; the thrust acts along `−b3`.
    pub b3: Vec3<World>,
    /// The heading's direction, level: `(cos ψ, sin ψ, 0)`.
    pub heading: Vec3<World>,
    /// The heading's level right: `(−sin ψ, cos ψ, 0)`.
    pub heading_right: Vec3<World>,
}

impl Axes {
    /// The attitude these axes are.
    #[must_use]
    pub fn rotation(&self) -> Option<Rotation<World, Body>> {
        let Self { b1, b2, b3, .. } = *self;
        Rotation::from_matrix([[b1.x, b2.x, b3.x], [b1.y, b2.y, b3.y], [b1.z, b2.z, b3.z]])
    }
}

/// The axes whose `b3` is `b3`, a unit vector, and whose nose points as near heading `yaw_rad`
/// as that allows, Eq. (MRC-10): `b2 = b3 × b1c / ‖b3 × b1c‖`, `b1 = b2 × b3`. `None` if `b3`
/// lies along the heading.
#[must_use]
pub fn axes_for(b3: Vec3<World>, yaw_rad: f64) -> Option<Axes> {
    let (sin, cos) = (libm::sin(yaw_rad), libm::cos(yaw_rad));
    let heading = Vec3::<World>::new(cos, sin, 0.0);
    let b2 = b3.cross(heading).normalized()?;
    Some(Axes {
        b1: b2.cross(b3),
        b2,
        b3,
        heading,
        heading_right: Vec3::new(-sin, cos, 0.0),
    })
}

/// What the flat outputs fix: the attitude, the thrust, the body rates and the angular
/// acceleration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlatState {
    /// The attitude's axes.
    pub axes: Axes,
    /// Thrust per unit mass, m/s².
    pub specific_thrust_m_s2: f64,
    /// Body rates, rad/s.
    pub rates_rad_s: Vec3<Body>,
    /// Angular acceleration, body axes, rad/s².
    pub angular_acceleration_rad_s2: Vec3<Body>,
}

/// The thrust axis's first two derivatives, `ḃ3` and `b̈3`, across `b3`: their parts along
/// `b1` and `b2`, body x and y, with z zero. `ḃ3` has no part along `b3`, and `b̈3`'s part along
/// it, `−‖ḃ3‖²`, fixes neither the rates nor the angular acceleration.
struct ThrustAxis {
    b3_dot_b: Vec3<Body>,
    b3_ddot_b: Vec3<Body>,
}

/// The state that flies `reference` under `gravity_m_s2`, Eqs. (MRC-9) to (MRC-12); `None` in
/// free fall, with the nose straight up or down, or for values that are not finite.
#[must_use]
pub fn flat_state(reference: &FlatOutput, gravity_m_s2: f64) -> Option<FlatState> {
    // Eq. (MRC-9): c b3 = g e3 − a.
    let thrust_w = Vec3::<World>::new(0.0, 0.0, gravity_m_s2) - reference.acceleration_m_s2;
    let c = thrust_w.norm();
    // A NaN or infinite `c` passes here and makes `b3` NaN, which `axes_for` refuses.
    if c <= MIN_SPECIFIC_THRUST {
        return None;
    }
    let axes = axes_for(thrust_w * (1.0 / c), reference.yaw_rad)?;
    let projection = axes.b1.dot(axes.heading);
    if projection.is_nan() || projection.abs() <= MIN_HEADING_PROJECTION {
        return None;
    }
    let thrust = thrust_axis(reference, &axes, c);
    let rates = rates(reference, &axes, &thrust, projection);
    let angular_acceleration = angular_acceleration(reference, &axes, &thrust, rates, projection);
    let state = FlatState {
        axes,
        specific_thrust_m_s2: c,
        rates_rad_s: rates,
        angular_acceleration_rad_s2: angular_acceleration,
    };
    let finite = rates.is_finite() && angular_acceleration.is_finite();
    finite.then_some(state)
}

/// Eq. (MRC-11) and its derivative, across `b3`: `ċ b3 + c ḃ3 = −j` gives `ċ = −j·b3` and
/// `ḃ3 = −j⊥ / c`; `c̈ b3 + 2ċ ḃ3 + c b̈3 = −s` gives `b̈3⊥ = (−s⊥ − 2ċ ḃ3) / c`.
fn thrust_axis(reference: &FlatOutput, axes: &Axes, c: f64) -> ThrustAxis {
    let across = |v: Vec3<World>| Vec3::<Body>::new(v.dot(axes.b1), v.dot(axes.b2), 0.0);
    let (jerk, snap) = (reference.jerk_m_s3, reference.snap_m_s4);
    let c_rate = -jerk.dot(axes.b3);
    let b3_rate = across(-jerk) * (1.0 / c);
    let b3_accel = (across(-snap) - b3_rate * (2.0 * c_rate)) * (1.0 / c);
    ThrustAxis {
        b3_dot_b: b3_rate,
        b3_ddot_b: b3_accel,
    }
}

/// The body rates, Eq. (MRC-11): `ḃ3 = q b1 − p b2`, and the heading's constraint `b2·b1c = 0`
/// differentiated once gives `r = (p b3·b1c + ψ̇ b2·b1c⊥) / b1·b1c`.
fn rates(reference: &FlatOutput, axes: &Axes, thrust: &ThrustAxis, projection: f64) -> Vec3<Body> {
    let (p, q) = (-thrust.b3_dot_b.y, thrust.b3_dot_b.x);
    let r = (p * axes.b3.dot(axes.heading)
        + reference.yaw_rate_rad_s * axes.b2.dot(axes.heading_right))
        / projection;
    Vec3::new(p, q, r)
}

/// The angular acceleration, Eq. (MRC-12): `Rᵀb̈3 = ω̇ × e3 + ω × (ω × e3)` gives `ṗ` and `q̇`;
/// the heading's constraint differentiated twice gives `ṙ`.
fn angular_acceleration(
    reference: &FlatOutput,
    axes: &Axes,
    thrust: &ThrustAxis,
    rates: Vec3<Body>,
    projection: f64,
) -> Vec3<Body> {
    let e3 = Vec3::<Body>::new(0.0, 0.0, 1.0);
    let tilt = thrust.b3_ddot_b - rates.cross(rates.cross(e3));
    let (p_dot, q_dot) = (-tilt.y, tilt.x);
    let (p, q, r) = (rates.x, rates.y, rates.z);
    let up_heading = axes.b3.dot(axes.heading);
    // `R (ω × (ω × e2)) · b1c`: the `b2` part drops out, as `b2 ⊥ b1c`.
    let centripetal = q * (p * projection + r * up_heading);
    // `ḃ2 = p b3 − r b1`, and `ḃ1c = ψ̇ b1c⊥`.
    let b2_dot = axes.b3 * p - axes.b1 * r;
    let heading_turn = 2.0 * reference.yaw_rate_rad_s * b2_dot.dot(axes.heading_right);
    // `b2 · b̈1c = b2 · (ψ̈ b1c⊥ − ψ̇² b1c)`; the second term drops out, as `b2 ⊥ b1c`.
    let heading_accel = reference.yaw_acceleration_rad_s2 * axes.b2.dot(axes.heading_right);
    let r_dot = (p_dot * up_heading + centripetal + heading_turn + heading_accel) / projection;
    Vec3::new(p_dot, q_dot, r_dot)
}
