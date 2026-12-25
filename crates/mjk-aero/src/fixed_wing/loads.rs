//! The force and moment of the air on a fixed-wing aircraft
//! ([#44](https://github.com/MatthewK84/MJKPhysics/issues/44)), Eqs. (FWA-1) to (FWA-9).

use core::f64::consts::PI;
use std::fmt;

use mjk_math::{Body, Vec3};

use super::coefficients::{
    Coefficients, DragTerms, ForceAxes, Lateral, Longitudinal, Reference, Stall,
};

/// Below this airspeed, in m/s, the rates are made nondimensional with it instead of the airspeed,
/// Eq. (FWA-2): every coefficient then stays finite and the loads fade to nothing at rest.
pub const MIN_RATE_AIRSPEED_M_S: f64 = 1.0;

/// Why the model refused its data.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FixedWingError {
    /// A value outside its allowed range.
    Parameter {
        /// What the value is.
        name: &'static str,
        /// The value.
        value: f64,
    },
}

impl fmt::Display for FixedWingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Parameter { name, value } => {
                write!(f, "{name} must be finite and in range; found {value}")
            }
        }
    }
}

impl std::error::Error for FixedWingError {}

/// Airspeed and the angles of the air, Eq. (CONV-2).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AirData {
    /// Airspeed, m/s.
    pub airspeed_m_s: f64,
    /// Angle of attack, rad: from −π to π, and zero at rest.
    pub alpha_rad: f64,
    /// Sideslip, rad: from −π/2 to π/2, and zero at rest.
    pub beta_rad: f64,
}

impl AirData {
    /// The air data of a body moving at `velocity_b` through the air, body axes.
    #[must_use]
    pub fn from_velocity(velocity_b: Vec3<Body>) -> Self {
        let forward = libm::hypot(velocity_b.x, velocity_b.z);
        Self {
            airspeed_m_s: libm::hypot(forward, velocity_b.y),
            alpha_rad: libm::atan2(velocity_b.z, velocity_b.x),
            beta_rad: libm::atan2(velocity_b.y, forward),
        }
    }
}

/// Deflections of the controls the coefficients know, rad, with the signs of the conventions.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Deflections {
    /// Positive pitches the nose down.
    pub elevator_rad: f64,
    /// Positive rolls the right wing down.
    pub aileron_rad: f64,
    /// Positive yaws the nose left.
    pub rudder_rad: f64,
}

/// What the loads depend on at one instant.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightPoint {
    /// Velocity of the center of mass relative to the air, body axes, m/s.
    pub air_velocity_b: Vec3<Body>,
    /// Angular velocity, body axes, rad/s.
    pub rates_b: Vec3<Body>,
    /// The controls.
    pub deflections: Deflections,
    /// The propeller's thrust coefficient `T/(ρn²D⁴)`, for a drag that depends on it.
    pub thrust_coefficient: f64,
    /// Density of the air, kg/m³.
    pub density_kg_m3: f64,
}

/// The rates made nondimensional, Eq. (FWA-2).
#[derive(Clone, Copy, Debug, PartialEq)]
struct Rates {
    roll: f64,
    pitch: f64,
    yaw: f64,
}

/// The coefficients at one flight point.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Totals {
    /// `C_L`.
    pub lift: f64,
    /// `C_D`.
    pub drag: f64,
    /// `C_Y`.
    pub side_force: f64,
    /// `C_l`.
    pub roll: f64,
    /// `C_m`.
    pub pitch: f64,
    /// `C_n`.
    pub yaw: f64,
}

/// The force and moment of the air.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AeroLoads {
    /// Airspeed and angles.
    pub air: AirData,
    /// The coefficients.
    pub totals: Totals,
    /// Force, body axes, N.
    pub force_b: Vec3<Body>,
    /// Moment about the center of mass, body axes, N·m.
    pub moment_b: Vec3<Body>,
}

/// The aerodynamics of a fixed-wing aircraft.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FixedWingAero {
    reference: Reference,
    coefficients: Coefficients,
}

fn positive(name: &'static str, value: f64) -> Result<(), FixedWingError> {
    if value.is_finite() && value > 0.0 {
        return Ok(());
    }
    Err(FixedWingError::Parameter { name, value })
}

/// `1/(1 + e^(−x))`: a smooth step from 0 to 1 that no argument overflows.
fn step(x: f64) -> f64 {
    1.0 / (1.0 + libm::exp(-x))
}

impl Stall {
    /// How far the flow has separated at `alpha_rad`: 0 for the linear lift, 1 for a flat plate,
    /// Eq. (FWA-4).
    #[must_use]
    pub fn blend(&self, alpha_rad: f64) -> f64 {
        let below = step(self.sharpness_per_rad * (self.angle_rad - alpha_rad));
        let above = step(self.sharpness_per_rad * (self.angle_rad + alpha_rad));
        1.0 - below * above
    }
}

/// The lift coefficient of a flat plate, Eq. (FWA-5).
fn flat_plate(alpha_rad: f64) -> f64 {
    let (sin, cos) = (libm::sin(alpha_rad), libm::cos(alpha_rad));
    2.0 * sin * sin.abs() * cos
}

impl Longitudinal {
    /// The part that follows the angle of attack.
    fn steady(&self, alpha_rad: f64) -> f64 {
        self.zero + self.alpha * alpha_rad
    }

    /// The part that follows the pitch rate and the elevator.
    fn unsteady(&self, rates: &Rates, deflections: &Deflections) -> f64 {
        self.pitch_rate * rates.pitch + self.elevator * deflections.elevator_rad
    }
}

impl Lateral {
    /// Eq. (FWA-7).
    fn total(&self, beta_rad: f64, rates: &Rates, deflections: &Deflections) -> f64 {
        self.zero
            + self.beta * beta_rad
            + self.roll_rate * rates.roll
            + self.yaw_rate * rates.yaw
            + self.aileron * deflections.aileron_rad
            + self.rudder * deflections.rudder_rad
    }
}

impl DragTerms {
    /// Eq. (FWA-6) without the induced drag, at a total lift coefficient of `lift`.
    fn polar(&self, air: &AirData, rates: &Rates, point: &FlightPoint, lift: f64) -> f64 {
        let (alpha, beta) = (air.alpha_rad, air.beta_rad);
        let elevator = point.deflections.elevator_rad;
        self.zero
            + alpha * (self.alpha + self.alpha_squared * alpha)
            + beta * (self.beta + self.beta_squared * beta)
            + self.pitch_rate * rates.pitch
            + elevator * (self.elevator + self.elevator_squared * elevator)
            + lift * (self.lift + self.lift_squared * lift)
            + self.thrust * point.thrust_coefficient
    }
}

impl FixedWingAero {
    /// The aerodynamics given by `coefficients`, made nondimensional with `reference`.
    ///
    /// # Errors
    ///
    /// A [`FixedWingError`] if a reference length or area, Oswald's efficiency or a number of the
    /// stall is not positive and finite.
    pub fn new(reference: Reference, coefficients: Coefficients) -> Result<Self, FixedWingError> {
        positive("the wing area", reference.area_m2)?;
        positive("the chord", reference.chord_m)?;
        positive("the span", reference.span_m)?;
        if let Some(efficiency) = coefficients.drag.oswald_efficiency {
            positive("Oswald's efficiency", efficiency)?;
        }
        if let Some(stall) = coefficients.stall {
            positive("the stall angle", stall.angle_rad)?;
            positive("the stall's sharpness", stall.sharpness_per_rad)?;
        }
        Ok(Self {
            reference,
            coefficients,
        })
    }

    /// What the coefficients are made nondimensional with.
    #[must_use]
    pub const fn reference(&self) -> &Reference {
        &self.reference
    }

    /// The coefficients.
    #[must_use]
    pub const fn coefficients(&self) -> &Coefficients {
        &self.coefficients
    }

    /// The lift coefficient at `alpha_rad` with no rates and the elevator centered: linear, and
    /// past the stall a flat plate's, Eq. (FWA-3).
    #[must_use]
    pub fn steady_lift(&self, alpha_rad: f64) -> f64 {
        let linear = self.coefficients.lift.steady(alpha_rad);
        self.coefficients.stall.map_or(linear, |stall| {
            let blend = stall.blend(alpha_rad);
            (1.0 - blend) * linear + blend * flat_plate(alpha_rad)
        })
    }

    /// The coefficients at `point`, whose air data are `air`, Eqs. (FWA-2) to (FWA-7).
    #[must_use]
    pub fn totals(&self, air: &AirData, point: &FlightPoint) -> Totals {
        let c = &self.coefficients;
        let rates = self.rates(air, point);
        let deflections = &point.deflections;
        let lift = self.steady_lift(air.alpha_rad) + c.lift.unsteady(&rates, deflections);
        let beta = air.beta_rad;
        Totals {
            lift,
            drag: c.drag.polar(air, &rates, point, lift) + self.induced_drag(air.alpha_rad),
            side_force: c.side_force.total(beta, &rates, deflections),
            roll: c.roll.total(beta, &rates, deflections),
            pitch: c.pitch.steady(air.alpha_rad) + c.pitch.unsteady(&rates, deflections),
            yaw: c.yaw.total(beta, &rates, deflections),
        }
    }

    /// The force and moment of the air at `point`, Eqs. (FWA-1) to (FWA-9). At rest both are
    /// exactly zero.
    #[must_use]
    pub fn loads(&self, point: &FlightPoint) -> AeroLoads {
        let air = AirData::from_velocity(point.air_velocity_b);
        let totals = self.totals(&air, point);
        let pressure_pa = 0.5 * point.density_kg_m3 * air.airspeed_m_s * air.airspeed_m_s;
        let scale_n = pressure_pa * self.reference.area_m2;
        let span_n_m = scale_n * self.reference.span_m;
        AeroLoads {
            air,
            totals,
            force_b: self.direction(&air, &totals) * scale_n,
            moment_b: Vec3::new(
                span_n_m * totals.roll,
                scale_n * self.reference.chord_m * totals.pitch,
                span_n_m * totals.yaw,
            ),
        }
    }

    /// Eq. (FWA-2).
    fn rates(&self, air: &AirData, point: &FlightPoint) -> Rates {
        let twice_speed = 2.0 * air.airspeed_m_s.max(MIN_RATE_AIRSPEED_M_S);
        let (span, chord) = (self.reference.span_m, self.reference.chord_m);
        Rates {
            roll: point.rates_b.x * span / twice_speed,
            pitch: point.rates_b.y * chord / twice_speed,
            yaw: point.rates_b.z * span / twice_speed,
        }
    }

    /// The drag induced by the lift of the linear model at this angle of attack alone, the last
    /// term of Eq. (FWA-6).
    fn induced_drag(&self, alpha_rad: f64) -> f64 {
        let lift = self.coefficients.lift.steady(alpha_rad);
        let aspect = self.reference.aspect_ratio();
        self.coefficients
            .drag
            .oswald_efficiency
            .map_or(0.0, |efficiency| lift * lift / (PI * efficiency * aspect))
    }

    /// Drag, side force and lift turned to body axes, Eq. (FWA-8) or (FWA-9).
    fn direction(&self, air: &AirData, totals: &Totals) -> Vec3<Body> {
        let (sin_a, cos_a) = (libm::sin(air.alpha_rad), libm::cos(air.alpha_rad));
        // Drag and side force in the stability plane: turned by the sideslip for wind axes.
        let (forward, side) = match self.coefficients.force_axes {
            ForceAxes::Stability => (-totals.drag, totals.side_force),
            ForceAxes::Wind => {
                let (sin_b, cos_b) = (libm::sin(air.beta_rad), libm::cos(air.beta_rad));
                (
                    -totals.drag * cos_b - totals.side_force * sin_b,
                    -totals.drag * sin_b + totals.side_force * cos_b,
                )
            }
        };
        Vec3::new(
            forward * cos_a + totals.lift * sin_a,
            side,
            forward * sin_a - totals.lift * cos_a,
        )
    }
}
