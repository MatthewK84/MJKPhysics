//! The wind along one aircraft's flight, all parts together, Eqs. (WIND-20) to (WIND-22).

use mjk_math::{StateHash, StateHasher, Vec3, World};

use super::gust::Gust;
use super::profile::SteadyWind;
use super::scales::{MAX_HEIGHT_M, MIN_HEIGHT_M};
use super::turbulence::{Gusts, Turbulence};

/// The wind at an aircraft, held for a physics step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WindSample {
    steady: SteadyWind,
    height_m: f64,
    /// The gusts' velocity at the center of mass, m/s.
    pub gust_m_s: Vec3<World>,
    /// The gusts' variation across the aircraft, as the rigid rotation of the air that turns
    /// and rolls it alike, rad/s.
    pub rotation_rad_s: Vec3<World>,
    /// False where the turbulence is outside the range its model holds in: too slow for the
    /// gusts to count as frozen, or too low or too high for the published intensities.
    pub in_range: bool,
}

impl WindSample {
    /// Still air.
    #[must_use]
    pub const fn calm() -> Self {
        Self::steady(SteadyWind::calm(), 0.0)
    }

    /// The wind `steady` alone, at an aircraft `height_m` above the ground.
    #[must_use]
    pub const fn steady(steady: SteadyWind, height_m: f64) -> Self {
        Self {
            steady,
            height_m,
            gust_m_s: Vec3::zero(),
            rotation_rad_s: Vec3::zero(),
            in_range: true,
        }
    }

    /// The air's velocity at the point `offset_w` from the center of mass, world axes, Eq.
    /// (WIND-22): the steady wind at that point's own height, the gust, and its rotation.
    #[must_use]
    pub fn at(&self, offset_w: Vec3<World>) -> Vec3<World> {
        self.steady.velocity_m_s(self.height_m - offset_w.z)
            + self.gust_m_s
            + self.rotation_rad_s.cross(offset_w)
    }
}

/// The wind along the flight of one aircraft.
#[derive(Clone, Debug, PartialEq)]
pub struct WindField {
    steady: SteadyWind,
    turbulence: Option<Turbulence>,
    gusts: Vec<Gust>,
    dt_s: f64,
}

/// The unit vector along the horizontal part of `direction`, or `None` if it has none.
fn level(direction: Vec3<World>) -> Option<Vec3<World>> {
    Vec3::new(direction.x, direction.y, 0.0).normalized()
}

/// The horizontal unit vector to the right of the horizontal unit vector `ahead`.
fn right_of(ahead: Vec3<World>) -> Vec3<World> {
    Vec3::new(-ahead.y, ahead.x, 0.0)
}

impl WindField {
    /// The steady wind `steady` with `turbulence` and `gusts` laid over it, stepped every
    /// `dt_s`.
    #[must_use]
    pub const fn new(
        steady: SteadyWind,
        turbulence: Option<Turbulence>,
        gusts: Vec<Gust>,
        dt_s: f64,
    ) -> Self {
        Self {
            steady,
            turbulence,
            gusts,
            dt_s,
        }
    }

    /// The discrete gusts, in the order they were given.
    #[must_use]
    pub fn gusts(&self) -> &[Gust] {
        &self.gusts
    }

    /// The steady wind.
    #[must_use]
    pub const fn steady(&self) -> &SteadyWind {
        &self.steady
    }

    /// The wind for the step that starts at `time_s`, met by an aircraft `height_m` above the
    /// ground that moves at `velocity_m_s` over it. It crosses the gusts at its velocity through
    /// the steady wind.
    pub fn step(&mut self, time_s: f64, height_m: f64, velocity_m_s: Vec3<World>) -> WindSample {
        let through_m_s = velocity_m_s - self.steady.velocity_m_s(height_m);
        let airspeed_m_s = through_m_s.norm();
        let mut gust_m_s = Vec3::zero();
        for gust in &mut self.gusts {
            gust_m_s += gust.step(time_s, self.dt_s, airspeed_m_s);
        }
        let mut sample = WindSample::steady(self.steady, height_m);
        sample.gust_m_s = gust_m_s;
        if let Some(turbulence) = &mut self.turbulence {
            let gusts = turbulence.step(height_m, airspeed_m_s);
            sample.gust_m_s += self.in_world(gusts.velocity_m_s);
            sample.rotation_rad_s = self.rotation(&gusts, through_m_s);
            let low = (MIN_HEIGHT_M..=MAX_HEIGHT_M).contains(&height_m);
            sample.in_range = gusts.frozen && low;
        }
        sample
    }

    /// Components along the wind, to its right and down, in world axes, Eq. (WIND-20).
    fn in_world(&self, [along, across, down]: [f64; 3]) -> Vec3<World> {
        let ahead = self.steady.toward_w();
        ahead * along + right_of(ahead) * across + Vec3::new(0.0, 0.0, down)
    }

    /// The gusts' variation as a rotation of the air, Eq. (WIND-21), about axes along the
    /// flight through the air, to its right and down. An aircraft that drifts with the wind
    /// takes the direction against the wind.
    fn rotation(&self, gusts: &Gusts, through_m_s: Vec3<World>) -> Vec3<World> {
        let ahead = level(through_m_s).unwrap_or(-self.steady.toward_w());
        let right = right_of(ahead);
        let slope = self.in_world(gusts.slope_1_s);
        ahead * gusts.roll_rad_s - right * slope.z + Vec3::new(0.0, 0.0, slope.dot(right))
    }
}

impl StateHash for WindField {
    /// The gusts' progress, and the turbulence.
    fn hash_state(&self, hasher: &mut StateHasher) {
        for gust in &self.gusts {
            gust.hash_state(hasher);
        }
        if let Some(turbulence) = &self.turbulence {
            turbulence.hash_state(hasher);
        }
    }
}
