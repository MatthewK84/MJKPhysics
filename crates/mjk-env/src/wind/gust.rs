//! Discrete gusts, Eqs. (WIND-18) and (WIND-19).

use core::f64::consts::PI;

use mjk_math::{StateHash, StateHasher, Vec3, World};

use super::error::{WindError, checked};
use super::turbulence::{MAX_AIRSPEED_M_S, MIN_AIRSPEED_M_S};

/// What a gust does once it has risen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GustShape {
    /// It stays, as the specification's does.
    Step,
    /// It falls as it rose, and is over at twice its length.
    Pulse,
}

/// A gust that rises as `1 − cos` over a length of air.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gust {
    start_s: f64,
    peak_m_s: Vec3<World>,
    length_m: f64,
    shape: GustShape,
    /// The air crossed since the start, m.
    crossed_m: f64,
}

impl Gust {
    /// A gust met at `start_s` that reaches `peak_m_s` after `length_m` of air.
    ///
    /// # Errors
    ///
    /// A [`WindError`] for a start that is negative, a peak that is not finite, or a length that
    /// is not positive.
    pub fn new(
        start_s: f64,
        peak_m_s: Vec3<World>,
        length_m: f64,
        shape: GustShape,
    ) -> Result<Self, WindError> {
        checked("gust start", start_s, start_s >= 0.0, "zero or more")?;
        checked("gust speed", peak_m_s.norm(), true, "finite")?;
        checked("gust length", length_m, length_m > 0.0, "positive")?;
        Ok(Self {
            start_s,
            peak_m_s,
            length_m,
            shape,
            crossed_m: 0.0,
        })
    }

    /// When it is met, s.
    #[must_use]
    pub const fn start_s(&self) -> f64 {
        self.start_s
    }

    /// Its velocity at its peak, m/s.
    #[must_use]
    pub const fn peak_m_s(&self) -> Vec3<World> {
        self.peak_m_s
    }

    /// The air from its start to its peak, m.
    #[must_use]
    pub const fn length_m(&self) -> f64 {
        self.length_m
    }

    /// What it does once it has risen.
    #[must_use]
    pub const fn shape(&self) -> GustShape {
        self.shape
    }

    /// The air crossed since its start, m; 0 before it.
    #[must_use]
    pub const fn crossed_m(&self) -> f64 {
        self.crossed_m
    }

    /// The gust's velocity after `crossed_m` of its air, Eqs. (WIND-18) and (WIND-19).
    #[must_use]
    pub fn velocity_m_s(&self, crossed_m: f64) -> Vec3<World> {
        let lengths = (crossed_m / self.length_m).max(0.0);
        let lengths = match self.shape {
            GustShape::Step => lengths.min(1.0),
            GustShape::Pulse => lengths.min(2.0),
        };
        self.peak_m_s * (0.5 * (1.0 - libm::cos(PI * lengths)))
    }

    /// The gust's velocity at `time_s`, and `dt_s` more of its air crossed for the next step at
    /// `airspeed_m_s`, or at [`MIN_AIRSPEED_M_S`] if that is faster.
    pub(super) fn step(&mut self, time_s: f64, dt_s: f64, airspeed_m_s: f64) -> Vec3<World> {
        if time_s < self.start_s {
            return Vec3::zero();
        }
        let velocity = self.velocity_m_s(self.crossed_m);
        self.crossed_m += dt_s * airspeed_m_s.clamp(MIN_AIRSPEED_M_S, MAX_AIRSPEED_M_S);
        velocity
    }
}

impl StateHash for Gust {
    fn hash_state(&self, hasher: &mut StateHasher) {
        hasher.write_f64(self.crossed_m);
    }
}
