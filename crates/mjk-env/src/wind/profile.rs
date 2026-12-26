//! The steady wind and its growth with height, Eqs. (WIND-1) to (WIND-3).

use mjk_math::{Vec3, World};

use super::error::{WindError, checked};
use super::scales::FT_M;

/// The height above which the steady wind no longer grows, m: 1000 ft, the top of the
/// specification's shear layer.
pub const SHEAR_TOP_M: f64 = 1000.0 * FT_M;

/// How the steady wind grows with height.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Profile {
    /// The same speed at every height.
    Uniform,
    /// The logarithmic law of a surface layer over ground of roughness `roughness_m`, Eq.
    /// (WIND-1). The specification uses 0.15 ft near an airfield and 2.0 ft elsewhere.
    Log {
        /// The roughness length, m.
        roughness_m: f64,
    },
    /// A power of the height, Eq. (WIND-2).
    Power {
        /// The exponent; 1/7 is the usual value over open ground.
        exponent: f64,
    },
}

/// A wind that does not change with time: horizontal, from one direction, growing with height.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SteadyWind {
    speed_m_s: f64,
    from_rad: f64,
    reference_m: f64,
    profile: Profile,
    toward_w: Vec3<World>,
}

impl SteadyWind {
    /// A wind of `speed_m_s` at `reference_m` above the ground, blowing *from* `from_rad`,
    /// clockwise from north as a weather report gives it.
    ///
    /// # Errors
    ///
    /// A [`WindError`] for a number that is not finite, a negative speed, a height that is not
    /// positive, a roughness not between zero and the reference height, or an exponent outside
    /// 0 to 1.
    pub fn new(
        speed_m_s: f64,
        from_rad: f64,
        reference_m: f64,
        profile: Profile,
    ) -> Result<Self, WindError> {
        checked("wind speed", speed_m_s, speed_m_s >= 0.0, "zero or more")?;
        checked("wind direction", from_rad, true, "finite")?;
        checked(
            "reference height",
            reference_m,
            reference_m > 0.0,
            "positive",
        )?;
        match profile {
            Profile::Uniform => {}
            Profile::Log { roughness_m } => {
                let ok = roughness_m > 0.0 && roughness_m < reference_m;
                let need = "positive and below the reference height";
                checked("roughness length", roughness_m, ok, need)?;
            }
            Profile::Power { exponent } => {
                let ok = (0.0..=1.0).contains(&exponent);
                checked("wind profile exponent", exponent, ok, "from 0 to 1")?;
            }
        }
        // Eq. (WIND-3): the air moves away from where the wind comes from.
        let toward_w = Vec3::new(-libm::cos(from_rad), -libm::sin(from_rad), 0.0);
        Ok(Self {
            speed_m_s,
            from_rad,
            reference_m,
            profile,
            toward_w,
        })
    }

    /// No wind; turbulence laid over it has its long axis along north.
    #[must_use]
    pub const fn calm() -> Self {
        Self {
            speed_m_s: 0.0,
            from_rad: 0.0,
            reference_m: 1.0,
            profile: Profile::Uniform,
            toward_w: Vec3::new(-1.0, 0.0, 0.0),
        }
    }

    /// The direction the air moves toward, a horizontal unit vector.
    #[must_use]
    pub const fn toward_w(&self) -> Vec3<World> {
        self.toward_w
    }

    /// The speed at `height_m` above the ground, Eqs. (WIND-1) and (WIND-2). It is zero at and
    /// below the roughness length, or below the ground, and does not grow above
    /// [`SHEAR_TOP_M`].
    #[must_use]
    pub fn speed_m_s(&self, height_m: f64) -> f64 {
        let height_m = height_m.min(SHEAR_TOP_M);
        let growth = match self.profile {
            Profile::Uniform => 1.0,
            Profile::Log { roughness_m } => {
                libm::log(height_m.max(roughness_m) / roughness_m)
                    / libm::log(self.reference_m / roughness_m)
            }
            Profile::Power { exponent } => {
                libm::pow(height_m.max(0.0) / self.reference_m, exponent)
            }
        };
        self.speed_m_s * growth
    }

    /// The air's velocity at `height_m` above the ground, Eq. (WIND-3).
    #[must_use]
    pub fn velocity_m_s(&self, height_m: f64) -> Vec3<World> {
        self.toward_w * self.speed_m_s(height_m)
    }
}
