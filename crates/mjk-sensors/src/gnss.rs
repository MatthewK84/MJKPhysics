//! A satellite navigation receiver ([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)),
//! Eqs. (SNS-1) to (SNS-4), and where on the earth the world's origin is.

use std::collections::VecDeque;

use mjk_dynamics::{Clock, Rate};
use mjk_env::gravity::wgs84::{ECCENTRICITY_SQUARED, SEMI_MAJOR_AXIS_M};
use mjk_math::{StateHash, StateHasher, Vec3, World, Xoshiro256StarStar};

use crate::error::{SensorError, check, check_size};
use crate::gauge::rate;
use crate::magnetic::check_year;
use crate::noise::Process;

/// The longest latency, s.
const MAX_LATENCY_S: f64 = 2.0;

/// The most fixes a second.
const MAX_RATE_HZ: u32 = 50;

/// How many fixes can be on their way: two seconds of them, and the one just taken.
const COMING: usize = 101;

/// A place on the earth.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Geodetic {
    /// The WGS-84 latitude, rad.
    pub latitude_rad: f64,
    /// The longitude, rad, from −π to π.
    pub longitude_rad: f64,
    /// The altitude, m. Mean sea level and the ellipsoid count as one.
    pub altitude_m: f64,
}

/// The middle of the years that the magnetic model is for.
const YEAR: f64 = 2027.5;

/// Where the world's origin is, with the earth's curvature there, and when.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Home {
    place: Geodetic,
    year: f64,
    /// What a meter north adds to the latitude, rad/m.
    north_rad_m: f64,
    /// What a meter east adds to the longitude, rad/m.
    east_rad_m: f64,
}

impl Home {
    /// The origin at `place`, in the middle of 2027.
    ///
    /// # Errors
    ///
    /// A [`SensorError`] for a latitude beyond ±89°, where a meter east is no small turn, a
    /// longitude beyond ±180° or an altitude outside the atmosphere's range.
    pub fn new(place: Geodetic) -> Result<Self, SensorError> {
        let latitude_deg = place.latitude_rad.to_degrees();
        let longitude_deg = place.longitude_rad.to_degrees();
        let altitude_m = place.altitude_m;
        let off_the_poles = latitude_deg.abs() <= 89.0;
        check(
            "latitude",
            latitude_deg,
            off_the_poles,
            "from -89 to 89 degrees",
        )?;
        let around = longitude_deg.abs() <= 180.0;
        check(
            "longitude",
            longitude_deg,
            around,
            "from -180 to 180 degrees",
        )?;
        let in_air = (-1000.0..=10_000.0).contains(&altitude_m);
        check("altitude", altitude_m, in_air, "from -1000 to 10000 m")?;
        let sin = libm::sin(place.latitude_rad);
        // Eq. (SNS-3).
        let left = 1.0 - ECCENTRICITY_SQUARED * sin * sin;
        let across_m = SEMI_MAJOR_AXIS_M / libm::sqrt(left);
        let along_m = across_m * (1.0 - ECCENTRICITY_SQUARED) / left;
        Ok(Self {
            place,
            year: YEAR,
            north_rad_m: 1.0 / (along_m + altitude_m),
            east_rad_m: 1.0 / ((across_m + altitude_m) * libm::cos(place.latitude_rad)),
        })
    }

    /// The same origin in `year`, whose fraction tells the part of the year.
    ///
    /// # Errors
    ///
    /// A [`SensorError`] for a year outside the magnetic model's, 2025 to 2030.
    pub fn dated(self, year: f64) -> Result<Self, SensorError> {
        check_year(year)?;
        Ok(Self { year, ..self })
    }

    /// The year.
    #[must_use]
    pub const fn year(&self) -> f64 {
        self.year
    }

    /// Where the origin is.
    #[must_use]
    pub const fn place(&self) -> Geodetic {
        self.place
    }

    /// The altitude of `position_m`, Eq. (SNS-2), m.
    #[must_use]
    pub fn altitude_m(&self, position_m: Vec3<World>) -> f64 {
        self.place.altitude_m - position_m.z
    }

    /// Where on the earth `position_m` is, Eq. (SNS-2): the flat world laid on the ellipsoid.
    #[must_use]
    pub fn geodetic(&self, position_m: Vec3<World>) -> Geodetic {
        Geodetic {
            latitude_rad: self.place.latitude_rad + position_m.x * self.north_rad_m,
            longitude_rad: self.place.longitude_rad + position_m.y * self.east_rad_m,
            altitude_m: self.altitude_m(position_m),
        }
    }
}

/// A satellite navigation receiver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssData {
    /// Fixes a second, which must divide the physics rate.
    pub rate_hz: u32,
    /// How long after the moment it is for a fix comes out, s.
    pub latency_s: f64,
    /// The standard deviation of the position error north, and that east, m.
    pub horizontal_m: f64,
    /// The standard deviation of the position error down, m.
    pub vertical_m: f64,
    /// How long the position error remembers, s.
    pub correlation_s: f64,
    /// The standard deviation of the velocity error along each axis, m/s.
    pub velocity_m_s: f64,
    /// The share of the time without a fix.
    pub dropout_share: f64,
    /// How long a dropout lasts on average, s.
    pub dropout_s: f64,
}

impl GnssData {
    /// Refuses what the model does not hold for at `physics_hz` steps a second.
    ///
    /// # Errors
    ///
    /// A [`SensorError`] for a number that is not finite or outside what the model accepts.
    pub fn check(&self, physics_hz: u32) -> Result<(), SensorError> {
        rate(physics_hz, self.rate_hz)?;
        let slow = self.rate_hz <= MAX_RATE_HZ;
        check("rate", f64::from(self.rate_hz), slow, "at most 50")?;
        let latency = (0.0..=MAX_LATENCY_S).contains(&self.latency_s);
        check("latency", self.latency_s, latency, "from 0 to 2 s")?;
        check_size("horizontal error", self.horizontal_m)?;
        check_size("vertical error", self.vertical_m)?;
        let memory_s = self.correlation_s;
        check("correlation time", memory_s, memory_s > 0.0, "positive")?;
        check_size("velocity error", self.velocity_m_s)?;
        let share = self.dropout_share;
        check(
            "dropout share",
            share,
            (0.0..=0.5).contains(&share),
            "from 0 to 0.5",
        )?;
        // Shorter than a fix would leave no chance to end within one.
        let long_enough = self.dropout_s * f64::from(self.rate_hz) >= 1.0;
        check(
            "dropout length",
            self.dropout_s,
            long_enough,
            "at least one fix long",
        )
    }
}

/// A fix.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Fix {
    /// The moment it is for, s.
    pub time_s: f64,
    /// Where on the earth the receiver says it is.
    pub place: Geodetic,
    /// The same in world axes, m.
    pub position_m: Vec3<World>,
    /// The velocity over the ground, world axes, m/s.
    pub velocity_m_s: Vec3<World>,
}

/// What a receiver says.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GnssReading {
    /// The fixes that have come out.
    pub fixes: u64,
    /// The last of them.
    pub fix: Fix,
    /// True while there are none.
    pub lost: bool,
}

/// A satellite navigation receiver.
#[derive(Clone, Debug, PartialEq)]
pub struct Gnss {
    rate: Rate,
    /// The latency less half a tick, so that rounding cannot make a fix a tick late, s.
    latency_s: f64,
    home: Home,
    stream: Xoshiro256StarStar,
    position: [Process; 3],
    velocity_m_s: f64,
    /// The chances that a dropout begins and that it ends, at each fix.
    begins: f64,
    ends: f64,
    dropped: bool,
    /// True while something keeps the satellites' signals away.
    is_denied: bool,
    /// The fixes on their way, with the moment each is for; none for one that is lost.
    coming: VecDeque<(f64, Option<Fix>)>,
    reading: GnssReading,
}

impl Gnss {
    /// A receiver for `physics_hz` steps a second in a world whose origin is at `home`, with the
    /// random numbers of `seed`.
    ///
    /// # Errors
    ///
    /// As [`GnssData::check`].
    pub fn new(
        data: &GnssData,
        home: Home,
        physics_hz: u32,
        seed: u64,
    ) -> Result<Self, SensorError> {
        data.check(physics_hz)?;
        let mut stream = Xoshiro256StarStar::named(seed, "gnss");
        let dt_s = 1.0 / f64::from(data.rate_hz);
        let sizes = [data.horizontal_m, data.horizontal_m, data.vertical_m];
        let position = sizes
            .map(|sigma| Process::started(sigma, data.correlation_s, dt_s, stream.next_gaussian()));
        // Eq. (SNS-4).
        let ends = dt_s / data.dropout_s;
        Ok(Self {
            rate: rate(physics_hz, data.rate_hz)?,
            latency_s: data.latency_s - 0.5 / f64::from(physics_hz),
            home,
            stream,
            position,
            velocity_m_s: data.velocity_m_s,
            begins: ends * data.dropout_share / (1.0 - data.dropout_share),
            ends,
            dropped: false,
            is_denied: false,
            coming: VecDeque::with_capacity(COMING),
            reading: GnssReading::default(),
        })
    }

    /// Keeps the satellites' signals away, or lets them through again. The errors of later fixes are the
    /// same either way.
    pub const fn deny(&mut self, is_denied: bool) {
        self.is_denied = is_denied;
    }

    /// Takes a fix at `position_m` and `velocity_m_s` if one is due now, and gives out the
    /// one that is ready.
    pub fn step(&mut self, clock: &Clock, position_m: Vec3<World>, velocity_m_s: Vec3<World>) {
        let now_s = clock.time_s();
        if self.rate.is_due(clock.tick()) {
            let fix = self.take(now_s, position_m, velocity_m_s);
            self.coming.push_back((now_s, fix));
        }
        let latency_s = self.latency_s;
        let ready = |(taken_s, _): &mut (f64, _)| now_s - *taken_s >= latency_s;
        let Some((_, given)) = self.coming.pop_front_if(ready) else {
            return;
        };
        self.reading.lost = given.is_none();
        if let Some(fix) = given {
            self.reading.fix = fix;
            self.reading.fixes += 1;
        }
    }

    /// The fix for this moment, Eq. (SNS-1), or none in a dropout and while it is denied.
    fn take(
        &mut self,
        time_s: f64,
        position_m: Vec3<World>,
        velocity_m_s: Vec3<World>,
    ) -> Option<Fix> {
        let stream = &mut self.stream;
        for axis in &mut self.position {
            axis.step(stream.next_gaussian());
        }
        let white = [(); 3].map(|()| self.velocity_m_s * stream.next_gaussian());
        let chance = if self.dropped { self.ends } else { self.begins };
        self.dropped ^= stream.next_f64() < chance;
        let errors = self.position.map(|axis| axis.value());
        let read_m = position_m + Vec3::from_array(errors);
        (!self.dropped && !self.is_denied).then(|| Fix {
            time_s,
            place: self.home.geodetic(read_m),
            position_m: read_m,
            velocity_m_s: velocity_m_s + Vec3::from_array(white),
        })
    }

    /// What the receiver says now.
    #[must_use]
    pub const fn reading(&self) -> &GnssReading {
        &self.reading
    }
}

impl StateHash for Gnss {
    /// Everything a later fix depends on, and the last one.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.stream.hash_state(hasher);
        for axis in &self.position {
            axis.value().hash_state(hasher);
        }
        u64::from(self.dropped).hash_state(hasher);
        for (at, fix) in &self.coming {
            at.hash_state(hasher);
            hash_fix(&fix.unwrap_or_default(), hasher);
        }
        self.reading.fixes.hash_state(hasher);
        hash_fix(&self.reading.fix, hasher);
    }
}

/// The parts of a fix that its other parts follow from.
fn hash_fix(fix: &Fix, hasher: &mut StateHasher) {
    fix.time_s.hash_state(hasher);
    fix.position_m.hash_state(hasher);
    fix.velocity_m_s.hash_state(hasher);
}
