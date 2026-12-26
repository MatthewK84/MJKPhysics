//! Multirotor body aerodynamics and ground effect
//! ([#24](https://github.com/MatthewK84/MJKPhysics/issues/24)), Eqs. (BODY-1) to (BODY-5).
//!
//! - [`ParasiteDrag`]: drag of the airframe with a drag area along each body axis, applied at a
//!   center of pressure, so that an offset from the center of mass gives a moment.
//! - [`ground_effect`]: Cheeseman and Bennett's ratio of a rotor's thrust near the ground to its
//!   thrust far from it, in hover and forward flight, with its validity range flagged.
//!
//! The book's *Body aerodynamics and ground effect* page gives the equations and the study.

use core::f64::consts::PI;
use std::fmt;

use mjk_math::{Body, Vec3};

/// The lowest height over rotor radius at which the ground effect is evaluated; below it the
/// ratio is held at this height and flagged, Eq. (BODY-4).
pub const MIN_HEIGHT_RATIO: f64 = 0.5;

/// The largest tilt of a rotor's axis from the vertical within the ground effect's validity, rad.
pub const MAX_TILT_RAD: f64 = PI / 6.0;

/// Why a body-aerodynamics model refused its inputs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BodyError {
    /// A value outside its allowed range.
    Parameter {
        /// What the value is.
        name: &'static str,
        /// The value.
        value: f64,
    },
}

impl fmt::Display for BodyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Parameter { name, value } => {
                write!(f, "{name} must be finite and in range; found {value}")
            }
        }
    }
}

impl std::error::Error for BodyError {}

/// `value` if it is finite and not negative.
fn not_negative(name: &'static str, value: f64) -> Result<f64, BodyError> {
    if value.is_finite() && value >= 0.0 {
        return Ok(value);
    }
    Err(BodyError::Parameter { name, value })
}

/// Drag of the airframe, Eqs. (BODY-1) and (BODY-2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParasiteDrag {
    area_m2: [f64; 3],
    lever_m: Vec3<Body>,
}

impl ParasiteDrag {
    /// Drag areas `C_D·A` along the body axes, m², applied at a center of pressure `lever_m`
    /// from the center of mass, body axes.
    ///
    /// # Errors
    ///
    /// A [`BodyError`] if an area is negative or not finite, or the lever is not finite.
    pub fn new(area_m2: [f64; 3], lever_m: Vec3<Body>) -> Result<Self, BodyError> {
        for area in area_m2 {
            not_negative("a drag area", area)?;
        }
        if !lever_m.is_finite() {
            return Err(BodyError::Parameter {
                name: "the center of pressure",
                value: lever_m.norm(),
            });
        }
        Ok(Self { area_m2, lever_m })
    }

    /// Measures the center of pressure from a center of mass that has moved by `by_m`.
    pub fn recenter(&mut self, by_m: Vec3<Body>) {
        self.lever_m -= by_m;
    }

    /// The drag areas along the body axes, m².
    #[must_use]
    pub const fn area_m2(&self) -> [f64; 3] {
        self.area_m2
    }

    /// The center of pressure from the center of mass, body axes, m.
    #[must_use]
    pub const fn lever_m(&self) -> Vec3<Body> {
        self.lever_m
    }

    /// The drag on a body moving at `airspeed_b` through air of density `density_kg_m3`, body
    /// axes: `F_i = −½ρ·(C_D·A)_i·|v|·v_i`, Eq. (BODY-1).
    #[must_use]
    pub fn force_b(&self, airspeed_b: Vec3<Body>, density_kg_m3: f64) -> Vec3<Body> {
        let scale = -0.5 * density_kg_m3 * airspeed_b.norm();
        let [ax, ay, az] = self.area_m2;
        Vec3::new(
            scale * ax * airspeed_b.x,
            scale * ay * airspeed_b.y,
            scale * az * airspeed_b.z,
        )
    }

    /// The moment of `force_b` about the center of mass, `r × F`, Eq. (BODY-2).
    #[must_use]
    pub fn moment_b(&self, force_b: Vec3<Body>) -> Vec3<Body> {
        self.lever_m.cross(force_b)
    }
}

/// A rotor's ground effect at one point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundEffect {
    /// Thrust near the ground over thrust far from it, at the same rotor speed.
    pub ratio: f64,
    /// The rotor was lower than [`MIN_HEIGHT_RATIO`] radii, so the ratio there is held.
    pub below_range: bool,
    /// The rotor's axis was tilted more than [`MAX_TILT_RAD`] from the vertical.
    pub tilted: bool,
}

impl Default for GroundEffect {
    /// Far from the ground: a ratio of one and no flags.
    fn default() -> Self {
        Self {
            ratio: 1.0,
            below_range: false,
            tilted: false,
        }
    }
}

impl GroundEffect {
    /// True when the point is within the model's validity range.
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        !(self.below_range || self.tilted)
    }
}

/// The hover induced velocity of a rotor of radius `radius_m` carrying `thrust_n` in air of
/// density `density_kg_m3`, `v_h = √(T/(2ρπR²))`, and zero for no thrust, Eq. (BODY-5).
#[must_use]
pub fn hover_induced_m_s(thrust_n: f64, radius_m: f64, density_kg_m3: f64) -> f64 {
    let disk_m2 = PI * radius_m * radius_m;
    (thrust_n.max(0.0) / (2.0 * density_kg_m3 * disk_m2)).sqrt()
}

/// Cheeseman and Bennett's ground effect on a rotor of radius `radius_m` whose hub is
/// `height_m` above the ground, moving edgewise at `edgewise_m_s` with induced velocity
/// `induced_m_s`, its axis tilted `tilt_rad` from the vertical, Eqs. (BODY-3) and (BODY-4).
///
/// # Errors
///
/// A [`BodyError`] if the radius is not positive and finite, the height is not finite, or the
/// edgewise speed, induced velocity or tilt is negative or not finite.
pub fn ground_effect(
    radius_m: f64,
    height_m: f64,
    edgewise_m_s: f64,
    induced_m_s: f64,
    tilt_rad: f64,
) -> Result<GroundEffect, BodyError> {
    if !(radius_m.is_finite() && radius_m > 0.0) {
        return Err(BodyError::Parameter {
            name: "the rotor radius",
            value: radius_m,
        });
    }
    if !height_m.is_finite() {
        return Err(BodyError::Parameter {
            name: "the rotor height",
            value: height_m,
        });
    }
    let edgewise = not_negative("the edgewise speed", edgewise_m_s)?;
    let induced = not_negative("the induced velocity", induced_m_s)?;
    let tilt = not_negative("the rotor tilt", tilt_rad)?;
    let below_range = height_m < MIN_HEIGHT_RATIO * radius_m;
    let height = height_m.max(MIN_HEIGHT_RATIO * radius_m);
    let closeness = radius_m / (4.0 * height);
    let flow = induced * induced + edgewise * edgewise;
    let forward = if flow > 0.0 {
        induced * induced / flow
    } else {
        1.0
    };
    Ok(GroundEffect {
        ratio: 1.0 / (1.0 - closeness * closeness * forward),
        below_range,
        tilted: tilt > MAX_TILT_RAD,
    })
}
