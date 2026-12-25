//! A motor that turns its propeller at the steady speed at every instant: the textbook's model
//! ([#46](https://github.com/MatthewK84/MJKPhysics/issues/46)), Eqs. (FWP-3) and (FWP-4).

use core::f64::consts::TAU;

use super::MotorError;
use super::motor::check;
use crate::rotor::AdvancePropeller;

/// A motor without inertia and the propeller it turns.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SteadyMotor {
    kv_rad_s_v: f64,
    resistance_ohm: f64,
    no_load_current_a: f64,
    propeller: AdvancePropeller,
}

impl SteadyMotor {
    /// A motor with speed constant `kv_rad_s_v`, winding resistance `resistance_ohm` and no-load
    /// current `no_load_current_a` that turns `propeller`.
    ///
    /// # Errors
    ///
    /// A [`MotorError`] if the speed constant or resistance is not positive and finite, the
    /// no-load current is negative or not finite, or the propeller's torque has a cubic term, for
    /// which the balance has no closed form.
    pub fn new(
        kv_rad_s_v: f64,
        resistance_ohm: f64,
        no_load_current_a: f64,
        propeller: AdvancePropeller,
    ) -> Result<Self, MotorError> {
        let [.., cubic] = propeller.polynomials().torque;
        if cubic.abs() > 0.0 {
            return Err(MotorError {
                name: "the torque's cubic coefficient, which must be zero for a steady speed,",
                value: cubic,
                zero_allowed: true,
            });
        }
        Ok(Self {
            kv_rad_s_v: check("the speed constant", kv_rad_s_v, false)?,
            resistance_ohm: check("the resistance", resistance_ohm, false)?,
            no_load_current_a: check("the no-load current", no_load_current_a, true)?,
            propeller,
        })
    }

    /// Speed constant, rad/(s·V).
    #[must_use]
    pub const fn kv_rad_s_v(&self) -> f64 {
        self.kv_rad_s_v
    }

    /// Winding resistance, Ω.
    #[must_use]
    pub const fn resistance_ohm(&self) -> f64 {
        self.resistance_ohm
    }

    /// No-load current, A.
    #[must_use]
    pub const fn no_load_current_a(&self) -> f64 {
        self.no_load_current_a
    }

    /// The propeller.
    #[must_use]
    pub const fn propeller(&self) -> &AdvancePropeller {
        &self.propeller
    }

    /// The speed at which the motor's torque at `voltage_v` equals the propeller's at
    /// `airspeed_m_s` in air of `density_kg_m3`, rad/s: the positive root of Eq. (FWP-3), or zero
    /// where the motor's friction holds the propeller still.
    #[must_use]
    pub fn speed_rad_s(&self, voltage_v: f64, airspeed_m_s: f64, density_kg_m3: f64) -> f64 {
        let [c0, c1, c2, _] = self.propeller.polynomials().torque;
        let diameter = self.propeller.diameter_m();
        let scale = density_kg_m3 * diameter * diameter * diameter;
        let step = diameter / TAU;
        let conductance = 1.0 / (self.kv_rad_s_v * self.resistance_ohm);
        // Eq. (FWP-3): a·Ω² + b·Ω + c = 0.
        let a = scale * c0 * step * step;
        let b = scale * c1 * step * airspeed_m_s + conductance / self.kv_rad_s_v;
        let c = scale * c2 * airspeed_m_s * airspeed_m_s - voltage_v * conductance
            + self.no_load_current_a / self.kv_rad_s_v;
        if c >= 0.0 {
            return 0.0;
        }
        // Eq. (FWP-4): the root without cancellation; `a > 0` and `c < 0` make it positive.
        -2.0 * c / (b + (b * b - 4.0 * a * c).sqrt())
    }

    /// The winding current at `speed_rad_s` with `voltage_v` applied, A.
    #[must_use]
    pub fn current_a(&self, speed_rad_s: f64, voltage_v: f64) -> f64 {
        (voltage_v - speed_rad_s / self.kv_rad_s_v) / self.resistance_ohm
    }
}
