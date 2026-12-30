//! Sensors that fail in flight ([#76](https://github.com/MatthewK84/MJKPhysics/issues/76)), Eqs.
//! (FLT-5) and (FLT-6).
//!
//! What fails is what a sensor gives out. Behind it the sensor reads on, so its next good reading is
//! the one it would have made without the fault. A receiver is different: it has nothing to give out for
//! a moment at which it had no fix.

use mjk_math::Vec3;
use mjk_sensors::air::AirspeedReading;
use mjk_sensors::gnss::{Fix, GnssReading, Home};
use mjk_sensors::inertial::{ImuReading, TriadReading};

use super::sensing::{Readings, Samples};
use crate::config::{Failing, SENSORS, Sensor, SensorFault};

/// Which sensors fail, how, and up to which tick.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Malfunctions {
    each: [Option<(Failing, u64)>; SENSORS],
    /// The readings that the sensors had made after the last step, given out or not.
    made: Samples,
}

/// One sensor's part in what is given out after a step.
struct Passing {
    /// By how much it is off, if it is.
    bias: Option<[f64; 3]>,
    /// True if it gives out what it gave out before.
    holds: bool,
    /// The readings it has given out, with this step's.
    count: u64,
}

impl Passing {
    /// A sensor that fails as `how` says, has `given` out so many readings and now made so many `new` ones.
    /// Without a new one the last holds.
    fn of(how: Option<Failing>, given: u64, new: u64) -> Self {
        let is_out = matches!(how, Some(Failing::Dropout));
        let repeats = new == 0 || matches!(how, Some(Failing::Stuck));
        Self {
            bias: match how {
                Some(Failing::Bias(by)) => Some(by),
                _ => None,
            },
            holds: is_out || (repeats && given > 0),
            count: if is_out { given } else { given + new },
        }
    }

    /// What the sensor gives out: `last` again, or `made`, or what `off` makes of `made` and a bias.
    fn pass<T>(&self, last: T, made: T, off: impl FnOnce(T, [f64; 3]) -> T) -> T {
        match self.bias {
            _ if self.holds => last,
            Some(by) => off(made, by),
            None => made,
        }
    }

    fn triad(&self, last: TriadReading, made: TriadReading) -> TriadReading {
        self.pass(last, made, |read, by| TriadReading {
            value: read.value + Vec3::from_array(by),
            ..read
        })
    }

    fn number(&self, last: Option<f64>, made: Option<f64>) -> Option<f64> {
        self.pass(last, made, |read, [by, ..]| read.map(|own| own + by))
    }
}

impl Malfunctions {
    /// Lets a sensor fail as `fault` says from the step that begins at `tick` on. It replaces a fault
    /// that the sensor already has.
    pub(super) fn begin(&mut self, fault: &SensorFault, tick: u64) {
        let last = fault
            .ticks
            .map_or(u64::MAX, |ticks| tick.saturating_add(ticks));
        if let Some(own) = self.each.get_mut(fault.sensor.place()) {
            *own = Some((fault.how, last));
        }
    }

    /// How `sensor` fails in the step that ended at `tick`, if it does.
    pub(super) fn of(&self, sensor: Sensor, tick: u64) -> Option<Failing> {
        let own = self.each.get(sensor.place()).copied().flatten();
        own.filter(|(_, last)| tick <= *last).map(|(how, _)| how)
    }

    /// What is given out after the step that ended at `tick`, when the sensors have `made` these readings
    /// and gave out `last` after the step before.
    pub(super) fn report(
        &mut self,
        tick: u64,
        home: &Home,
        last: &Readings,
        made: &Readings,
    ) -> Readings {
        let before = core::mem::replace(&mut self.made, made.samples);
        let of = |sensor| {
            let new = count(&made.samples, sensor).saturating_sub(count(&before, sensor));
            Passing::of(self.of(sensor, tick), count(&last.samples, sensor), new)
        };
        let accelerometer = of(Sensor::Accelerometer);
        let gyro = of(Sensor::Gyro);
        let barometer = of(Sensor::Barometer);
        let airspeed = of(Sensor::Airspeed);
        let magnetometer = of(Sensor::Magnetometer);
        let rangefinder = of(Sensor::Rangefinder);
        let how = self.of(Sensor::Gnss, tick);
        Readings {
            imu: ImuReading {
                accelerometer: accelerometer.triad(last.imu.accelerometer, made.imu.accelerometer),
                gyro: gyro.triad(last.imu.gyro, made.imu.gyro),
            },
            gnss: made.gnss.map(|own| navigate(how, home, last.gnss, own)),
            pressure_pa: barometer.number(last.pressure_pa, made.pressure_pa),
            airspeed: airspeed.pass(last.airspeed, made.airspeed, |read, [by, ..]| {
                read.map(|own| AirspeedReading::of(own.differential_pa + by))
            }),
            magnetic_t: magnetometer.pass(last.magnetic_t, made.magnetic_t, |read, by| {
                read.map(|own| own + Vec3::from_array(by))
            }),
            range_m: rangefinder.number(last.range_m, made.range_m),
            samples: Samples {
                accelerometer: accelerometer.count,
                gyro: gyro.count,
                barometer: barometer.count,
                airspeed: airspeed.count,
                magnetometer: magnetometer.count,
                rangefinder: rangefinder.count,
            },
        }
    }
}

/// How many readings of `sensor` are in `samples`. A receiver counts its fixes itself.
const fn count(samples: &Samples, sensor: Sensor) -> u64 {
    match sensor {
        Sensor::Accelerometer => samples.accelerometer,
        Sensor::Gyro => samples.gyro,
        Sensor::Gnss => 0,
        Sensor::Barometer => samples.barometer,
        Sensor::Airspeed => samples.airspeed,
        Sensor::Magnetometer => samples.magnetometer,
        Sensor::Rangefinder => samples.rangefinder,
    }
}

/// What a receiver that has `made` a reading gives out, after `last`. One that is stuck says where it was,
/// with the time that it is.
fn navigate(
    how: Option<Failing>,
    home: &Home,
    last: Option<GnssReading>,
    made: GnssReading,
) -> GnssReading {
    let held = last.filter(|own| own.fixes > 0);
    let fix = match (how, held) {
        (_, Some(held)) if held.fixes == made.fixes => held.fix,
        (Some(Failing::Stuck), Some(held)) => Fix {
            time_s: made.fix.time_s,
            ..held.fix
        },
        (Some(Failing::Bias(by)), _) if made.fixes > 0 => {
            let position_m = made.fix.position_m + Vec3::from_array(by);
            Fix {
                position_m,
                place: home.geodetic(position_m),
                ..made.fix
            }
        }
        _ => made.fix,
    };
    GnssReading { fix, ..made }
}
