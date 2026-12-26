//! Turbulence met along a flight, Eqs. (WIND-13) to (WIND-17): three gust velocities, their
//! slopes along the flight, and the rolling gusts, from four random streams.

use core::f64::consts::PI;

use mjk_math::{StateHash, StateHasher, Xoshiro256StarStar};

use super::error::{WindError, checked};
use super::scales::Scales;
use super::shaping::{
    DRYDEN_ACROSS, DRYDEN_ALONG, KARMAN_ACROSS, KARMAN_ALONG, Lagged, Shaped, Shaper,
};
use super::spectrum::Spectrum;

/// The least physics rate the filters accept, Hz.
pub const MIN_PHYSICS_HZ: u32 = 1000;

/// The smallest span the filters accept, m: a smaller aircraft at [`MAX_AIRSPEED_M_S`] crosses
/// the air it averages over in less than a step.
pub const MIN_SPAN_M: f64 = 0.1;

/// The airspeed below which the filters run as if at this one, m/s. An aircraft at rest in the
/// air would otherwise meet a gust that never changes.
pub const MIN_AIRSPEED_M_S: f64 = 1.0;

/// The airspeed above which the filters run as if at this one, m/s.
pub const MAX_AIRSPEED_M_S: f64 = 100.0;

/// What turbulence is made from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurbulenceData {
    /// The form of the spectrum.
    pub spectrum: Spectrum,
    /// The wind at 20 ft that sets the intensity, m/s: 15 kt is light, 30 kt moderate and 45 kt
    /// severe turbulence.
    pub w20_m_s: f64,
    /// The aircraft's span, m: gusts smaller than it average out across the wing.
    pub span_m: f64,
    /// The physics rate, Hz.
    pub physics_hz: u32,
    /// The run's master seed.
    pub seed: u64,
}

/// The turbulence at the aircraft, in axes along the wind, to its right and down.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Gusts {
    /// The air's velocity, m/s.
    pub velocity_m_s: [f64; 3],
    /// How fast each velocity changes along the flight, (m/s)/m.
    pub slope_1_s: [f64; 3],
    /// The rolling gust, rad/s.
    pub roll_rad_s: f64,
    /// False where the aircraft is too slow for the gusts to count as frozen while it flies
    /// through them: below [`MIN_AIRSPEED_M_S`] or three times the intensity along the wind.
    pub frozen: bool,
}

/// One random stream for each filter.
#[derive(Clone, Debug, PartialEq)]
struct Streams {
    along: Xoshiro256StarStar,
    across: Xoshiro256StarStar,
    down: Xoshiro256StarStar,
    roll: Xoshiro256StarStar,
}

impl Streams {
    /// One standard normal draw from each stream.
    fn next(&mut self) -> [f64; 4] {
        [
            self.along.next_gaussian(),
            self.across.next_gaussian(),
            self.down.next_gaussian(),
            self.roll.next_gaussian(),
        ]
    }
}

/// Turbulence along the flight of one aircraft.
#[derive(Clone, Debug, PartialEq)]
pub struct Turbulence {
    data: TurbulenceData,
    dt_s: f64,
    streams: Streams,
    along: Shaper<2>,
    across: Shaper<3>,
    down: Shaper<3>,
    roll: Lagged,
}

/// `N` standard normal draws, in order.
fn draws<const N: usize>(stream: &mut Xoshiro256StarStar) -> [f64; N] {
    core::array::from_fn(|_| stream.next_gaussian())
}

impl Turbulence {
    /// The turbulence of `data`, started as if it had always been there.
    ///
    /// # Errors
    ///
    /// A [`WindError`] for a wind that is negative or not finite, a span below [`MIN_SPAN_M`],
    /// or a physics rate below [`MIN_PHYSICS_HZ`].
    pub fn new(data: TurbulenceData) -> Result<Self, WindError> {
        let w20_m_s = data.w20_m_s;
        checked("wind at 20 ft", w20_m_s, w20_m_s >= 0.0, "zero or more")?;
        let wide = data.span_m >= MIN_SPAN_M;
        checked("span", data.span_m, wide, "at least 0.1 m")?;
        if data.physics_hz < MIN_PHYSICS_HZ {
            return Err(WindError::Rate {
                physics_hz: data.physics_hz,
            });
        }
        let named = |name| Xoshiro256StarStar::named(data.seed, name);
        let mut streams = Streams {
            along: named("wind/along"),
            across: named("wind/across"),
            down: named("wind/down"),
            roll: named("wind/roll"),
        };
        let (along, across) = match data.spectrum {
            Spectrum::Dryden => (DRYDEN_ALONG, DRYDEN_ACROSS),
            Spectrum::VonKarman => (KARMAN_ALONG, KARMAN_ACROSS),
        };
        Ok(Self {
            data,
            dt_s: 1.0 / f64::from(data.physics_hz),
            along: Shaper::<2>::started(along, draws(&mut streams.along)),
            across: Shaper::<3>::started(across, draws(&mut streams.across)),
            down: Shaper::<3>::started(across, draws(&mut streams.down)),
            roll: Lagged::started(streams.roll.next_gaussian()),
            streams,
        })
    }

    /// What the turbulence is made from.
    #[must_use]
    pub const fn data(&self) -> &TurbulenceData {
        &self.data
    }

    /// The scale lengths and intensities at `height_m` above the ground.
    #[must_use]
    pub fn scales(&self, height_m: f64) -> Scales {
        Scales::at(height_m, self.data.w20_m_s, self.data.spectrum.aloft_m())
    }

    /// The gusts one physics step further along a flight at `height_m` above the ground and
    /// `airspeed_m_s` through the air.
    pub fn step(&mut self, height_m: f64, airspeed_m_s: f64) -> Gusts {
        let scales = self.scales(height_m);
        let speed = airspeed_m_s.clamp(MIN_AIRSPEED_M_S, MAX_AIRSPEED_M_S);
        // The time to cross what the wing averages over, Eq. (WIND-12).
        let crossing_s = |spans: f64| spans * self.data.span_m / (PI * speed);
        let (yaw_lag_s, pitch_lag_s) = (crossing_s(3.0), crossing_s(4.0));
        let horizontal_s = scales.horizontal_m / speed;
        let vertical_s = scales.vertical_m / speed;
        let dt_s = self.dt_s;
        let [first, second, third, fourth] = self.streams.next();
        let along = self.along.step(dt_s, horizontal_s, yaw_lag_s, first);
        let across = self.across.step(dt_s, horizontal_s, yaw_lag_s, second);
        let down = self.down.step(dt_s, vertical_s, pitch_lag_s, third);
        let roll = self.roll.step(dt_s, pitch_lag_s, fourth);
        let (level, up) = (scales.horizontal_m_s, scales.vertical_m_s);
        let slope = |gust: Shaped, sigma: f64| sigma * gust.rate_1_s / speed;
        Gusts {
            velocity_m_s: [level * along.value, level * across.value, up * down.value],
            slope_1_s: [slope(along, level), slope(across, level), slope(down, up)],
            roll_rad_s: roll * roll_intensity(&scales, self.data.span_m),
            frozen: airspeed_m_s >= MIN_AIRSPEED_M_S.max(3.0 * level),
        }
    }
}

/// The standard deviation of the rolling gusts, rad/s, Eq. (WIND-17): the integral of (WIND-11).
fn roll_intensity(scales: &Scales, span_m: f64) -> f64 {
    let ratio = PI * scales.vertical_m / (4.0 * span_m);
    let variance = 0.1 * PI * PI * libm::cbrt(ratio) / (scales.vertical_m * span_m);
    scales.vertical_m_s * libm::sqrt(variance)
}

impl StateHash for Turbulence {
    /// The filters and the random streams.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.along.hash_state(hasher);
        self.across.hash_state(hasher);
        self.down.hash_state(hasher);
        self.roll.hash_state(hasher);
        self.streams.along.hash_state(hasher);
        self.streams.across.hash_state(hasher);
        self.streams.down.hash_state(hasher);
        self.streams.roll.hash_state(hasher);
    }
}
