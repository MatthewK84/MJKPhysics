//! The link to PX4, through its simulator interface: `MAVLink` over TCP
//! ([#75](https://github.com/MatthewK84/MJKPhysics/issues/75)).
//!
//! PX4's clock is ours. It goes on to the time of each reading of the accelerometer and the gyro, works for
//! as long as it needs, answers with its outputs and waits. All its sensors are our simulated ones. What it
//! reads is in `src/modules/simulation/simulator_mavlink` in its repository.

use std::io::{self, ErrorKind, Read, Write};
use std::iter;
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::thread;
use std::time::{Duration, Instant};

use mjk_core::{EngineError, FieldPath};
use mjk_math::{Body, Vec3};
use mjk_sensors::gnss::{Fix, Home};
use mjk_sim::autopilot::Actuators;
use mjk_sim::config::Sensors;
use mjk_sim::flight::sensing::{Readings, Samples};
use mjk_sim::flyable::AnySession;
use mjk_sim::snapshot::Snapshot;

use super::Autopilot;
use super::ground::Ground;
use super::mavlink::{Kind, Message, Payload, Reader, Sender, whole};
use crate::args::Px4Options;
use crate::exit::{Exit, Failure};

/// Physics steps between two readings of the accelerometer and the gyro that PX4 is given: it expects them
/// 250 times a second from a simulator. Each is the mean of the steps since the one before.
const STEPS: u8 = 4;

/// How long to wait for PX4 to start.
const START: Duration = Duration::from_mins(2);
/// How long to sleep before looking again whether it has.
const LOOK: Duration = Duration::from_millis(10);
/// How long to wait for the answer to a reading while it still starts, when it may give none.
const EARLY: Duration = Duration::from_millis(20);
/// Readings without an answer before giving up on its start.
const UNANSWERED: u32 = 3000;
/// How long to wait for an answer once it has given one.
const PATIENCE: Duration = Duration::from_secs(10);

/// Who we are to PX4.
const SIMULATOR: Sender = Sender {
    system: 1,
    component: 200,
};

/// The parts of a message that a reading of a sensor fills in.
const INERTIAL: u32 = 0b11_1111;
const MAGNETIC: u32 = 0b1_1100_0000;
const AIR: u32 = 0b1_1010_0000_0000;
const AIRSPEED: u32 = 0b100_0000_0000;

/// The temperature of the sensors, °C. PX4 corrects nothing with it unless it is told how.
const WARM: f64 = 25.0;
/// The satellites that a receiver with a fix sees.
const SATELLITES: u8 = 12;
/// A fix in three dimensions.
const FIX_3D: u8 = 3;
/// A course that is not known.
const NO_COURSE: u16 = u16::MAX;
/// A rangefinder that measures with a laser, and that points down.
const LASER: u8 = 0;
const DOWN: u8 = 25;

/// PX4, which connects to a port of this computer.
pub struct Px4 {
    listener: TcpListener,
    port: u16,
    link: Option<Link>,
    ground: Option<Ground>,
    sensors: Sensors,
    /// How many times faster than time the flight may go, if there is a limit.
    speed: Option<u32>,
    felt: Felt,
    /// What the sensors had given out when PX4 was last told.
    told: Samples,
    fixes: u64,
    /// Its last outputs.
    held: Actuators,
}

/// The connection to it.
struct Link {
    stream: TcpStream,
    reader: Reader,
    sequence: u8,
    since: Instant,
    /// Readings that it has not answered; none once it has answered one.
    unanswered: Option<u32>,
}

/// The readings of the accelerometer and the gyro since PX4 was last told.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Felt {
    steps: u8,
    force: Vec3<Body>,
    rate: Vec3<Body>,
}

impl Felt {
    /// Adds the readings of a step, and gives the means if it was the last.
    fn mean(&mut self, readings: &Readings) -> Option<[Vec3<Body>; 2]> {
        self.steps += 1;
        self.force += readings.imu.accelerometer.value;
        self.rate += readings.imu.gyro.value;
        if self.steps < STEPS {
            return None;
        }
        let share = 1.0 / f64::from(self.steps);
        let means = [self.force * share, self.rate * share];
        *self = Self::default();
        Some(means)
    }
}

impl Px4 {
    /// Listens on `port` for a program on this computer that is to fly a multirotor with `sensors`.
    ///
    /// # Errors
    ///
    /// An input failure if `session` has a fixed-wing aircraft or the mission cannot be read, and an I/O
    /// failure if the port is taken.
    pub fn listen(
        port: u16,
        options: &Px4Options,
        (session, sensors): (&AnySession, &Sensors),
    ) -> Result<Self, Failure> {
        if matches!(session, AnySession::Route(_)) {
            let reason = "PX4 flies multirotors here, and a route is for a fixed-wing aircraft";
            let error = EngineError::config("scenario", FieldPath::root().key("kind"), reason);
            return Err(Failure::engine(&error));
        }
        let mission = options.mission.as_deref();
        let ground = mission.map(|file| Ground::new(file, options.ground_port));
        let failure =
            |error: io::Error| unheard(&format!("cannot listen on TCP port {port}: {error}"));
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).map_err(failure)?;
        listener.set_nonblocking(true).map_err(failure)?;
        let address = listener.local_addr().map_err(failure)?;
        Ok(Self {
            listener,
            port: address.port(),
            link: None,
            ground: ground.transpose()?,
            sensors: *sensors,
            speed: options.speed.map(std::num::NonZeroU32::get),
            felt: Felt::default(),
            told: Samples::default(),
            fixes: 0,
            held: Actuators::default(),
        })
    }

    /// The messages with what the sensors have read since the last ones.
    fn messages(
        &mut self,
        time_us: u64,
        means: [Vec3<Body>; 2],
        readings: &Readings,
    ) -> Vec<(Kind, Payload)> {
        let sensed = sensed(time_us, means, readings, &self.told);
        let mut messages = Vec::new();
        if let (Some(gnss), Some(data)) = (&readings.gnss, &self.sensors.gnss)
            && gnss.fixes != self.fixes
        {
            self.fixes = gnss.fixes;
            let errors_m = [data.horizontal_m, data.vertical_m];
            messages.push((Kind::HilGps, fixed(time_us, &gnss.fix, errors_m)));
        }
        if let Some(data) = &self.sensors.rangefinder
            && readings.samples.rangefinder != self.told.rangefinder
        {
            let limits_m = [data.least_m, data.most_m];
            let distance = ranged(time_us, readings.range_m, limits_m);
            messages.push((Kind::DistanceSensor, distance));
        }
        // The last, since PX4's clock goes on with it.
        messages.push((Kind::HilSensor, sensed));
        self.told = readings.samples;
        messages
    }
}

impl Autopilot for Px4 {
    fn invitation(&self, _: &Home) -> String {
        format!(
            "waiting for PX4 on TCP port {}; start it with PX4_SIM_MODEL=none_iris",
            self.port
        )
    }

    fn outputs(&mut self) -> Result<Actuators, Failure> {
        if self.link.is_none() {
            self.link = Some(Link::accept(&self.listener)?);
        }
        Ok(self.held)
    }

    fn tell(&mut self, session: &AnySession) -> Result<(), Failure> {
        let Some(readings) = session.readings() else {
            return Ok(());
        };
        let Some(means) = self.felt.mean(readings) else {
            return Ok(());
        };
        let [time_s, ..]: Snapshot = session.snapshot();
        let clock_us = whole(time_s * 1e6);
        let messages = self.messages(clock_us, means, readings);
        let Some(link) = self.link.as_mut() else {
            return Ok(());
        };
        if let Some(speed) = self.speed {
            link.wait(time_s / f64::from(speed));
        }
        messages
            .iter()
            .try_for_each(|(kind, payload)| link.send(*kind, payload))?;
        if let Some(outputs) = link.answer(clock_us)? {
            self.held = outputs;
        }
        match self.ground.as_mut() {
            Some(ground) if link.unanswered.is_none() => ground.attend(time_s),
            _ => Ok(()),
        }
    }
}

impl Link {
    /// Waits for PX4 to connect.
    fn accept(listener: &TcpListener) -> Result<Self, Failure> {
        let since = Instant::now();
        // bound: it gives up after `START`.
        loop {
            match listener.accept() {
                Ok((stream, _)) => return Self::over(stream).map_err(|error| lost(&error)),
                Err(error) if error.kind() == ErrorKind::WouldBlock => {}
                Err(error) => return Err(lost(&error)),
            }
            if since.elapsed() > START {
                return Err(unheard("PX4 is not heard"));
            }
            thread::sleep(LOOK);
        }
    }

    fn over(stream: TcpStream) -> io::Result<Self> {
        stream.set_nonblocking(false)?;
        stream.set_nodelay(true)?;
        stream.set_read_timeout(Some(EARLY))?;
        Ok(Self {
            stream,
            reader: Reader::default(),
            sequence: 0,
            since: Instant::now(),
            unanswered: Some(0),
        })
    }

    /// Waits until `time_s` after the connection was made.
    fn wait(&self, time_s: f64) {
        let due = Duration::try_from_secs_f64(time_s).unwrap_or_default();
        thread::sleep(due.saturating_sub(self.since.elapsed()));
    }

    fn send(&mut self, kind: Kind, payload: &Payload) -> Result<(), Failure> {
        let packet = payload.packet(kind, SIMULATOR, self.sequence);
        self.sequence = self.sequence.wrapping_add(1);
        let sent = self.stream.write_all(&packet);
        sent.map_err(|error| lost(&error))
    }

    /// Its outputs in answer to the reading of the time `time_us`; none if it gives none while it starts.
    fn answer(&mut self, time_us: u64) -> Result<Option<Actuators>, Failure> {
        // bound: each pass takes in bytes that PX4 has sent, or ends.
        loop {
            let mut messages = iter::from_fn(|| self.reader.message());
            if let Some(answer) = messages.find_map(|own| outputs(&own, time_us)) {
                return self.answered().map(|()| Some(answer));
            }
            let mut bytes = [0; 2048];
            match (self.stream.read(&mut bytes), self.unanswered) {
                (Ok(0), _) => return Err(unheard("PX4 has stopped")),
                (Ok(length), _) => self.reader.take(bytes.get(..length).unwrap_or_default()),
                (Err(error), Some(count)) if is_late(&error) && count < UNANSWERED => {
                    self.unanswered = Some(count + 1);
                    return Ok(None);
                }
                (Err(error), _) => return Err(lost(&error)),
            }
        }
    }

    /// PX4 has started: from now on it answers every reading.
    fn answered(&mut self) -> Result<(), Failure> {
        if self.unanswered.take().is_none() {
            return Ok(());
        }
        let set = self.stream.set_read_timeout(Some(PATIENCE));
        set.map_err(|error| lost(&error))
    }
}

/// A failure to hear from the autopilot.
fn unheard(message: &str) -> Failure {
    Failure::new(Exit::Io, message)
}

fn is_late(error: &io::Error) -> bool {
    matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut)
}

/// PX4 does not answer, or has closed the connection.
fn lost(error: &io::Error) -> Failure {
    match error.kind() {
        ErrorKind::WouldBlock | ErrorKind::TimedOut => unheard("PX4 is not heard"),
        ErrorKind::ConnectionReset | ErrorKind::BrokenPipe => unheard("PX4 has stopped"),
        _ => unheard(&format!("the link to PX4 failed: {error}")),
    }
}

/// The outputs in `message`, if it has some that answer what was sent for the time `time_us`.
fn outputs(message: &Message, time_us: u64) -> Option<Actuators> {
    let is_answer = message.kind == Kind::HilActuatorControls
        && u64::from_le_bytes(message.bytes(0)) >= time_us;
    is_answer.then(|| {
        let mut outputs = Actuators::default();
        for (at, motor) in outputs.motors.iter_mut().enumerate() {
            // An output that PX4 does not drive is not a number.
            let asked = f64::from(f32::from_le_bytes(message.bytes(16 + 4 * at)));
            *motor = if asked.is_nan() {
                0.0
            } else {
                asked.clamp(0.0, 1.0)
            };
        }
        outputs
    })
}

/// What the sensors other than the receiver and the rangefinder have read: those that have given out a
/// reading since `told` are marked.
fn sensed(time_us: u64, means: [Vec3<Body>; 2], readings: &Readings, told: &Samples) -> Payload {
    let now = &readings.samples;
    let marks = [
        (true, INERTIAL),
        (now.magnetometer != told.magnetometer, MAGNETIC),
        (now.barometer != told.barometer, AIR),
        (now.airspeed != told.airspeed, AIRSPEED),
    ];
    let updated = marks.iter().filter(|(is_new, _)| *is_new);
    let updated = updated.fold(0, |all, (_, mark)| all | mark);
    // PX4 takes gauss and hectopascals.
    let field = readings.magnetic_t.unwrap_or_default() * 1e4;
    let pressure = readings.pressure_pa.unwrap_or_default() / 100.0;
    let stopped = readings.airspeed.unwrap_or_default().differential_pa / 100.0;
    let height_m = 0.0;
    Payload::default()
        .with(time_us.to_le_bytes())
        .floats(means.iter().flat_map(|own| own.to_array()))
        .floats(field.to_array())
        .floats([pressure, stopped, height_m, WARM])
        .with(updated.to_le_bytes())
}

/// A fix of the satellite navigation receiver, whose errors are about `errors_m` across and in height.
fn fixed(time_us: u64, fix: &Fix, errors_m: [f64; 2]) -> Payload {
    let place = &fix.place;
    let angles = [place.latitude_rad, place.longitude_rad];
    let [latitude, longitude] = angles.map(|own| whole::<i32>(own.to_degrees() * 1e7));
    let altitude_mm: i32 = whole(place.altitude_m * 1000.0);
    let [across_cm, height_cm] = errors_m.map(|own| whole::<u16>(own * 100.0));
    let velocity = fix.velocity_m_s.to_array();
    let [north, east, down] = velocity.map(|own| whole::<i16>(own * 100.0));
    let [vx, vy, _] = velocity;
    let speed: u16 = whole((vx * vx + vy * vy).sqrt() * 100.0);
    Payload::default()
        .with(time_us.to_le_bytes())
        .with(latitude.to_le_bytes())
        .with(longitude.to_le_bytes())
        .with(altitude_mm.to_le_bytes())
        .with(across_cm.to_le_bytes())
        .with(height_cm.to_le_bytes())
        .with(speed.to_le_bytes())
        .with(north.to_le_bytes())
        .with(east.to_le_bytes())
        .with(down.to_le_bytes())
        .with(NO_COURSE.to_le_bytes())
        .with([FIX_3D, SATELLITES])
}

/// What the rangefinder reads between its limits. With nothing there it says a little more than the
/// longest distance.
fn ranged(time_us: u64, range_m: Option<f64>, limits_m: [f64; 2]) -> Payload {
    let since_start = u32::try_from(time_us / 1000).unwrap_or(u32::MAX);
    let [least, most] = limits_m.map(|own| whole::<u16>(own * 100.0));
    let own = range_m.map_or(most.saturating_add(1), |own| whole(own * 100.0));
    Payload::default()
        .with(since_start.to_le_bytes())
        .with(least.to_le_bytes())
        .with(most.to_le_bytes())
        .with(own.to_le_bytes())
        .with([LASER, 0, DOWN])
}

#[cfg(test)]
mod tests {
    use mjk_math::Vec3;
    use mjk_sim::flight::sensing::Readings;

    use super::super::mavlink::{Kind, Message, Payload, Reader, Sender};
    use super::{Felt, SIMULATOR, outputs, ranged};

    fn read(kind: Kind, payload: &Payload) -> Option<Message> {
        let mut reader = Reader::default();
        let sender = Sender { ..SIMULATOR };
        reader.take(&payload.packet(kind, sender, 0));
        reader.message()
    }

    #[test]
    fn four_steps_make_one_reading() {
        let mut felt = Felt::default();
        let mut readings = Readings::default();
        for round in [0.0, 10.0] {
            for step in [1.0, 2.0, 3.0] {
                readings.imu.accelerometer.value = Vec3::new(round + step, 0.0, 0.0);
                readings.imu.gyro.value = Vec3::new(0.0, -step, 0.0);
                assert_eq!(felt.mean(&readings), None);
            }
            readings.imu.accelerometer.value = Vec3::new(round + 6.0, 0.0, 0.0);
            readings.imu.gyro.value = Vec3::new(0.0, -6.0, 0.0);
            let means = [Vec3::new(round + 3.0, 0.0, 0.0), Vec3::new(0.0, -3.0, 0.0)];
            assert_eq!(felt.mean(&readings), Some(means));
        }
    }

    #[test]
    fn an_answer_has_a_fraction_for_each_motor() {
        let answer = Payload::default()
            .with(4000_u64.to_le_bytes())
            .with([0; 8])
            .floats([0.25, f64::NAN, -0.5, 1.5, 0.75])
            .with([0; 44]);
        let message = read(Kind::HilActuatorControls, &answer).expect("a message");
        let motors = outputs(&message, 4000).map(|own| own.motors.map(f64::to_bits));
        assert_eq!(motors, Some([0.25, 0.0, 0.0, 1.0].map(f64::to_bits)));
        assert_eq!(outputs(&message, 4001), None, "an answer to an earlier one");
        let other = read(Kind::HilSensor, &answer).expect("a message");
        assert_eq!(outputs(&other, 4000), None);
    }

    #[test]
    fn a_rangefinder_says_its_limits_and_when_there_is_nothing() {
        for (range_m, wanted_cm) in [(Some(3.256), 326), (None, 1201)] {
            let payload = ranged(2_500_999, range_m, [0.1, 12.0]);
            let message = read(Kind::DistanceSensor, &payload).expect("a message");
            assert_eq!(u32::from_le_bytes(message.bytes(0)), 2500);
            let distances = [4, 6, 8].map(|at| u16::from_le_bytes(message.bytes(at)));
            assert_eq!(distances, [10, 1200, wanted_cm]);
            assert_eq!(message.bytes(10), [0, 0, 25]);
        }
    }
}
