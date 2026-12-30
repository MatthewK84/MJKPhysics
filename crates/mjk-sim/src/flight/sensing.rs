//! What the aircraft's sensors read in flight
//! ([#72](https://github.com/MatthewK84/MJKPhysics/issues/72),
//! [#73](https://github.com/MatthewK84/MJKPhysics/issues/73)), Eqs. (IMU-13) to (IMU-15).
//!
//! Everything that pushes the aircraft over a step, the ground and a rope included, is in how
//! its velocity changed, so the specific force is taken from that. Unbalanced propellers shake
//! the sensors, but not the aircraft: its flight is the same with and without them.

use core::f64::consts::{PI, TAU};

use mjk_aero::rotor::Spin;
use mjk_contact::Ray;
use mjk_dynamics::mass::MassProperties;
use mjk_dynamics::{Clock, RigidBodyCoordinates, RigidBodyState};
use mjk_env::atmosphere::{Air, Atmosphere};
use mjk_math::{Body, Mat3, StateHash, StateHasher, Vec3, World, Xoshiro256StarStar};
use mjk_sensors::SensorError;
use mjk_sensors::air::{Airspeed, AirspeedReading, Airstream, Barometer};
use mjk_sensors::gnss::{Gnss, GnssReading, Home};
use mjk_sensors::inertial::{Imu, ImuData, ImuReading, Motion, specific_force};
use mjk_sensors::magnetic::{Magnetometer, field_t};
use mjk_sensors::rangefinder::Rangefinder;

use super::contacts::Contacts;
use super::malfunctions::Malfunctions;
use crate::config::{
    Airframe, Failing, Sensor, SensorFault, Sensors, hover_calibration, hover_thrust_n,
};

/// What the sensors read after a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Readings {
    /// The inertial sensors.
    pub imu: ImuReading,
    /// The satellite navigation receiver, if there is one.
    pub gnss: Option<GnssReading>,
    /// The barometer's pressure, if there is one, Pa.
    pub pressure_pa: Option<f64>,
    /// The airspeed sensor, if there is one.
    pub airspeed: Option<AirspeedReading>,
    /// The magnetometer's field, body axes, if there is one, T.
    pub magnetic_t: Option<Vec3<Body>>,
    /// The rangefinder's distance, m; none without one, and with nothing in its range.
    pub range_m: Option<f64>,
    /// How many readings each sensor has given out.
    pub samples: Samples,
}

/// The readings that each sensor has given out, which grow when it gives out one; zero for a sensor that
/// the aircraft lacks. The inertial sensors read every step, and a receiver counts its fixes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Samples {
    /// The accelerometer's.
    pub accelerometer: u64,
    /// The gyro's.
    pub gyro: u64,
    /// The barometer's.
    pub barometer: u64,
    /// The airspeed sensor's.
    pub airspeed: u64,
    /// The magnetometer's.
    pub magnetometer: u64,
    /// The rangefinder's, those with nothing in range too.
    pub rangefinder: u64,
}

/// The aircraft at the end of a step, as the sensors find it.
#[derive(Clone, Copy, Debug)]
pub struct Instant<'a> {
    /// The run's clock.
    pub clock: &'a Clock,
    /// The body.
    pub body: &'a RigidBodyCoordinates,
    /// Gravity, world axes, m/s².
    pub gravity_w: Vec3<World>,
    /// The air that it flies in.
    pub air: &'a Air,
    /// Its velocity through the air, world axes, m/s.
    pub through_air_w: Vec3<World>,
    /// The speed of each rotor, rad/s.
    pub speeds_rad_s: &'a [f64],
    /// The current that the battery gives, A; not a number if the motors do not tell.
    pub current_a: f64,
    /// What it can touch, if anything.
    pub contacts: Option<&'a Contacts>,
}

/// A propeller whose mass is not centered on its axis, Eq. (IMU-14).
#[derive(Clone, Copy, Debug, PartialEq)]
struct Shaker {
    imbalance_kg_m: f64,
    /// The hub, from the center of mass, m.
    hub_m: Vec3<Body>,
    /// Two directions across the axis, the second a quarter turn after the first.
    across: [Vec3<Body>; 2],
    /// Where the heavy side is, rad.
    angle_rad: f64,
}

/// A sum of what the propellers do to the body.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Shake {
    force_n: Vec3<Body>,
    moment_n_m: Vec3<Body>,
    /// The integral of the moment over time.
    swing_n_m_s: Vec3<Body>,
}

impl Shaker {
    /// Turns the propeller at `speed_rad_s` for `dt_s`, and adds its pull to `shake`.
    fn turn(&mut self, speed_rad_s: f64, dt_s: f64, shake: &mut Shake) {
        self.angle_rad = libm::fmod(self.angle_rad + speed_rad_s * dt_s, TAU);
        let [first, second] = self.across;
        let (sin, cos) = (libm::sin(self.angle_rad), libm::cos(self.angle_rad));
        let momentum = self.imbalance_kg_m * speed_rad_s;
        let force = (first * cos + second * sin) * (momentum * speed_rad_s);
        let impulse = (first * sin - second * cos) * momentum;
        shake.force_n += force;
        shake.moment_n_m += self.hub_m.cross(force);
        shake.swing_n_m_s += self.hub_m.cross(impulse);
    }
}

/// The unbalanced propellers of `airframe`, by the place of their rotor, with their heavy sides
/// where the run's `seed` puts them.
fn shakers(airframe: &Airframe, seed: u64) -> Vec<Option<Shaker>> {
    let mut places = Xoshiro256StarStar::named(seed, "propellers/heavy-side");
    let cg_m = airframe.mass.cg_m();
    airframe
        .rotors
        .iter()
        .map(|rotor| {
            let angle_rad = TAU * places.next_f64();
            let propeller = airframe.propellers.get(&rotor.propeller)?;
            let imbalance_kg_m = propeller.imbalance_kg_m.unwrap_or(0.0);
            let across = |aside: Vec3<Body>| rotor.axis.cross(aside).normalized();
            let first =
                across(Vec3::new(1.0, 0.0, 0.0)).or_else(|| across(Vec3::new(0.0, 1.0, 0.0)))?;
            let second = match rotor.spin.sense() {
                Spin::CounterClockwise => rotor.axis.cross(first),
                Spin::Clockwise => first.cross(rotor.axis),
            };
            Some(Shaker {
                imbalance_kg_m,
                hub_m: rotor.position_m - cg_m,
                across: [first, second],
                angle_rad,
            })
        })
        .collect()
}

/// What the square of each rotor's speed adds to the induced dynamic pressure, Pa·s²/rad²,
/// Eq. (SNS-7): its share of the weight in hover, at its speed there. Zero for a propeller
/// without blades to tell them by.
fn induced(airframe: &Airframe) -> Vec<f64> {
    let rotors = airframe.rotors.iter().map(|_| 1.0).sum::<f64>();
    let each = airframe.rotors.iter().map(|rotor| {
        let hover = hover_calibration(airframe, rotor).ok().flatten()?;
        let propeller = airframe.propellers.get(&rotor.propeller)?;
        let disk_m2 = 0.25 * PI * propeller.diameter_m * propeller.diameter_m;
        let square = hover.speed_rad_s * hover.speed_rad_s;
        Some(hover_thrust_n(airframe) / (4.0 * disk_m2 * square * rotors))
    });
    each.map(Option::unwrap_or_default).collect()
}

/// The sensors of an aircraft in flight.
#[derive(Clone, Debug, PartialEq)]
pub struct Sensing {
    imu: Imu,
    gnss: Option<Gnss>,
    barometer: Option<Barometer>,
    airspeed: Option<Airspeed>,
    magnetometer: Option<Magnetometer>,
    rangefinder: Option<Rangefinder>,
    /// The earth's field at the origin, which holds for the whole flight, T.
    field_t: Vec3<World>,
    /// Where the rangefinder is, from the center of mass, m.
    finder_m: Vec3<Body>,
    home: Home,
    /// What [`induced`] says of each rotor.
    induced: Vec<f64>,
    shakers: Vec<Option<Shaker>>,
    mass_kg: f64,
    /// What turns a moment into an angular acceleration.
    turned: Mat3<Body>,
    dt_s: f64,
    /// The aircraft at the start of the step.
    before: Option<RigidBodyCoordinates>,
    malfunctions: Malfunctions,
    /// The steps that have been read.
    steps: u64,
    readings: Readings,
}

impl Sensing {
    /// `sensors` on `airframe`, in a world whose origin is at `home`, for `physics_hz` steps a
    /// second, with the random numbers of `seed`.
    ///
    /// # Errors
    ///
    /// A [`SensorError`] for a number that a sensor does not accept, which loading the airframe
    /// rules out at the built-in rate.
    pub fn new(
        sensors: &Sensors,
        airframe: &Airframe,
        home: Home,
        (physics_hz, seed): (u32, u64),
    ) -> Result<Self, SensorError> {
        let props: &MassProperties = &airframe.mass;
        let data = ImuData {
            offset_m: sensors.imu.offset_m - props.cg_m(),
            ..sensors.imu
        };
        let gnss = sensors.gnss.as_ref();
        let gnss = gnss.map(|own| Gnss::new(own, home, physics_hz, seed));
        let barometer = sensors.barometer.as_ref();
        let barometer = barometer.map(|own| Barometer::new(own, physics_hz, seed));
        let airspeed = sensors.airspeed.as_ref();
        let airspeed = airspeed.map(|own| Airspeed::new(own, physics_hz, seed));
        let magnetometer = sensors.magnetometer.as_ref();
        let magnetometer = magnetometer.map(|own| Magnetometer::new(own, physics_hz, seed));
        let finder = sensors.rangefinder.as_ref();
        let rangefinder = finder.map(|own| Rangefinder::new(own, physics_hz, seed));
        Ok(Self {
            magnetometer: magnetometer.transpose()?,
            rangefinder: rangefinder.transpose()?,
            field_t: field_t(&home.place(), home.year())?,
            finder_m: finder.map_or(Vec3::zero(), |own| own.offset_m) - props.cg_m(),
            gnss: gnss.transpose()?,
            barometer: barometer.transpose()?,
            airspeed: airspeed.transpose()?,
            home,
            induced: induced(airframe),
            imu: Imu::new(&data, physics_hz, seed)?,
            shakers: shakers(airframe, seed),
            mass_kg: props.mass_kg(),
            turned: props.inertia_inverse(),
            dt_s: 1.0 / f64::from(physics_hz),
            before: None,
            malfunctions: Malfunctions::default(),
            steps: 0,
            readings: Readings::default(),
        })
    }

    /// Gives the propeller of `rotor` the imbalance `imbalance_kg_m`, Eq. (FLT-4).
    pub fn unbalance(&mut self, rotor: usize, imbalance_kg_m: f64) {
        if let Some(Some(shaker)) = self.shakers.get_mut(rotor) {
            shaker.imbalance_kg_m = imbalance_kg_m;
        }
    }

    /// Whether the aircraft has `sensor`.
    #[must_use]
    pub const fn has(&self, sensor: Sensor) -> bool {
        match sensor {
            Sensor::Accelerometer | Sensor::Gyro => true,
            Sensor::Gnss => self.gnss.is_some(),
            Sensor::Barometer => self.barometer.is_some(),
            Sensor::Airspeed => self.airspeed.is_some(),
            Sensor::Magnetometer => self.magnetometer.is_some(),
            Sensor::Rangefinder => self.rangefinder.is_some(),
        }
    }

    /// Lets a sensor fail as `fault` says from the step that begins at `tick` on.
    pub fn fail(&mut self, fault: &SensorFault, tick: u64) {
        self.malfunctions.begin(fault, tick);
    }

    /// Notes the aircraft at the start of a step.
    pub const fn begin(&mut self, body: &RigidBodyCoordinates) {
        self.before = Some(*body);
    }

    /// Reads the step that left the aircraft as `now` has it. A state that is not finite is not
    /// read.
    pub fn finish(&mut self, now: &Instant<'_>) {
        let started = self.before.take().and_then(|before| before.to_state());
        let Some((start, end)) = started.zip(now.body.to_state()) else {
            return;
        };
        let motion = self.motion(&start, &end, now);
        self.imu.step(&motion);
        let tick = now.clock.tick();
        self.steps += 1;
        if let Some(gnss) = &mut self.gnss {
            let how = self.malfunctions.of(Sensor::Gnss, tick);
            gnss.deny(matches!(how, Some(Failing::Dropout)));
            gnss.step(now.clock, end.position_m, end.velocity_m_s);
        }
        self.breathe(&end, now);
        self.point(&end, now);
        let (home, last) = (self.home, self.readings);
        let made = self.made();
        self.readings = self.malfunctions.report(tick, &home, &last, &made);
    }

    /// What the sensors have read, whatever becomes of it.
    fn made(&self) -> Readings {
        Readings {
            imu: self.imu.reading(),
            gnss: self.gnss.as_ref().map(|own| *own.reading()),
            pressure_pa: self.barometer.as_ref().map(Barometer::reading_pa),
            airspeed: self.airspeed.as_ref().map(Airspeed::reading),
            magnetic_t: self.magnetometer.as_ref().map(Magnetometer::reading_t),
            range_m: self.rangefinder.as_ref().and_then(Rangefinder::distance_m),
            samples: Samples {
                accelerometer: self.steps,
                gyro: self.steps,
                barometer: self.barometer.as_ref().map_or(0, Barometer::samples),
                airspeed: self.airspeed.as_ref().map_or(0, Airspeed::samples),
                magnetometer: self.magnetometer.as_ref().map_or(0, Magnetometer::samples),
                rangefinder: self.rangefinder.as_ref().map_or(0, Rangefinder::samples),
            },
        }
    }

    /// What the inertial sensors feel of the step from `start` to `end`.
    fn motion(
        &mut self,
        start: &RigidBodyState,
        end: &RigidBodyState,
        now: &Instant<'_>,
    ) -> Motion {
        // Eq. (IMU-13): halfway between how the force looks from the attitudes at both ends.
        let acceleration_w = (end.velocity_m_s - start.velocity_m_s) / self.dt_s;
        let felt = [start.q_wb, end.q_wb]
            .map(|attitude| specific_force(attitude, acceleration_w, now.gravity_w));
        let [first, last] = felt;
        let shake = self.shake(now.speeds_rad_s);
        Motion {
            specific_force_m_s2: (first + last) * 0.5 + shake.force_n / self.mass_kg,
            rate_rad_s: end.omega_rad_s + self.turned * shake.swing_n_m_s,
            acceleration_rad_s2: (end.omega_rad_s - start.omega_rad_s) / self.dt_s
                + self.turned * shake.moment_n_m,
        }
    }

    /// Steps the sensors of the air. Where the standard atmosphere ends they keep their readings.
    fn breathe(&mut self, end: &RigidBodyState, now: &Instant<'_>) {
        let altitude_m = self.home.altitude_m(end.position_m);
        let Ok(still) = Atmosphere::standard().at(altitude_m) else {
            return;
        };
        let squares = now.speeds_rad_s.iter().zip(&self.induced);
        let stream = Airstream {
            pressure_pa: still.pressure_pa,
            density_kg_m3: now.air.density_kg_m3,
            velocity_m_s: end.q_wb.inverse().rotate(now.through_air_w),
            induced_pa: squares.map(|(speed, each)| each * speed * speed).sum(),
        };
        let tick = now.clock.tick();
        if let Some(barometer) = &mut self.barometer {
            barometer.step(tick, &stream);
        }
        if let Some(airspeed) = &mut self.airspeed {
            airspeed.step(tick, &stream);
        }
    }

    /// Steps the sensors that depend on where the aircraft points.
    fn point(&mut self, end: &RigidBodyState, now: &Instant<'_>) {
        let tick = now.clock.tick();
        if let Some(magnetometer) = &mut self.magnetometer {
            let current_a = if now.current_a.is_finite() {
                now.current_a
            } else {
                0.0
            };
            magnetometer.step(tick, end.q_wb.inverse().rotate(self.field_t), current_a);
        }
        if let Some(rangefinder) = &mut self.rangefinder {
            let origin_m = end.position_m + end.q_wb.rotate(self.finder_m);
            let direction = end.q_wb.rotate(Vec3::new(0.0, 0.0, 1.0));
            rangefinder.step(tick, |length_m| {
                now.contacts?.distance_m(&Ray {
                    origin_m,
                    direction,
                    length_m,
                })
            });
        }
    }

    /// Turns every propeller for a step, and adds up how they shake the body.
    fn shake(&mut self, speeds_rad_s: &[f64]) -> Shake {
        let mut shake = Shake::default();
        for (shaker, speed) in self.shakers.iter_mut().zip(speeds_rad_s) {
            if let Some(shaker) = shaker {
                shaker.turn(*speed, self.dt_s, &mut shake);
            }
        }
        shake
    }

    /// What the sensors read after the last step.
    #[must_use]
    pub const fn readings(&self) -> &Readings {
        &self.readings
    }

    /// The inertial sensors.
    #[must_use]
    pub const fn imu(&self) -> &Imu {
        &self.imu
    }
}

impl StateHash for Sensing {
    /// The sensors, and where the propellers' heavy sides are.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.imu.hash_state(hasher);
        if let Some(gnss) = &self.gnss {
            gnss.hash_state(hasher);
        }
        if let Some(barometer) = &self.barometer {
            barometer.hash_state(hasher);
        }
        if let Some(airspeed) = &self.airspeed {
            airspeed.hash_state(hasher);
        }
        if let Some(magnetometer) = &self.magnetometer {
            magnetometer.hash_state(hasher);
        }
        if let Some(rangefinder) = &self.rangefinder {
            rangefinder.hash_state(hasher);
        }
        for shaker in self.shakers.iter().flatten() {
            shaker.angle_rad.hash_state(hasher);
        }
    }
}

#[cfg(test)]
mod tests {
    use core::f64::consts::TAU;

    use mjk_math::Vec3;

    use super::shakers;
    use crate::config::load_airframe;

    const X500: &str = include_str!("../../../../airframes/holybro-x500-v2.toml");

    #[test]
    fn heavy_sides_start_anywhere_on_the_circle() -> Result<(), mjk_core::EngineError> {
        let airframe = load_airframe("x500.toml", X500)?.airframe;
        let turns: Vec<f64> = (0..100)
            .flat_map(|seed| shakers(&airframe, seed))
            .flatten()
            .map(|shaker| shaker.angle_rad / TAU)
            .collect();
        assert_eq!(turns.len(), 400);
        assert!(turns.iter().all(|turn| (0.0..1.0).contains(turn)));
        // About a hundred to each quarter turn.
        for from in [0.0, 0.25, 0.5, 0.75] {
            let quarter = from..from + 0.25;
            let count = turns.iter().filter(|turn| quarter.contains(*turn)).count();
            assert!((70..130).contains(&count), "{count} from {from}");
        }
        Ok(())
    }

    #[test]
    fn a_propeller_that_pulls_forward_shakes_across_it() -> Result<(), mjk_core::EngineError> {
        let mut airframe = load_airframe("x500.toml", X500)?.airframe;
        for rotor in &mut airframe.rotors {
            rotor.axis = Vec3::new(1.0, 0.0, 0.0);
        }
        let found = shakers(&airframe, 1);
        assert_eq!(found.iter().flatten().count(), 4);
        for shaker in found.iter().flatten() {
            let [first, second] = shaker.across;
            assert!(first.x.abs() + second.x.abs() < 1e-15);
            assert!((first.cross(second).norm() - 1.0).abs() < 1e-15);
        }
        Ok(())
    }
}
