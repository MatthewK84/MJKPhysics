//! The link to `ArduPilot`, through what it calls its JSON interface: a datagram with its outputs, and one
//! with the aircraft's motion as JSON in answer to it.
//!
//! `ArduPilot` simulates its own satellite receiver, barometer and compass from the motion that it is told.
//! The acceleration and the turning are what our accelerometer and gyro read, with their noise. The format
//! is that of `libraries/SITL/examples/JSON/readme.md` in its repository.

use std::io::{self, ErrorKind};
use std::net::{Ipv4Addr, UdpSocket};
use std::time::Duration;

use mjk_sensors::gnss::Home;
use mjk_sim::autopilot::Actuators;
use mjk_sim::flight::sensing::Readings;
use mjk_sim::flyable::AnySession;
use mjk_sim::log::Channel;
use mjk_sim::snapshot::{Snapshot, fields};
use mjk_sim::telemetry::{TELEMETRY_FIELDS, Telemetry};

use crate::exit::{Exit, Failure};

/// What a datagram with 16 outputs begins with.
const MAGIC_16: u16 = 18458;
/// What a datagram with 32 outputs begins with.
const MAGIC_32: u16 = 29569;
/// Bytes in a datagram before its outputs: the magic number, the frame rate and the frame's number.
const HEADER: usize = 8;
/// Room for the longest datagram.
const LONGEST: usize = HEADER + 2 * 32;

/// Outputs that are read: enough for every motor and surface.
const CHANNELS: usize = 16;
/// The output of a fixed-wing aircraft's motor, counted from 0.
const THROTTLE: usize = 2;

/// How long to wait for `ArduPilot` to start.
const START: Duration = Duration::from_mins(2);
/// How long to wait for its next outputs. It repeats them each second that it has no answer.
const PATIENCE: Duration = Duration::from_secs(10);
/// Repeated or foreign datagrams in a row before giving up.
const REPEATS: u32 = 100;

/// The distance that a rangefinder with nothing in its range says, m: `ArduPilot` takes one beyond the
/// range it is set to for just that.
const NOTHING_M: f64 = 1000.0;

/// `ArduPilot`, as heard on a port of this computer.
pub struct ArduPilot {
    socket: UdpSocket,
    port: u16,
    wiring: Wiring,
    /// The number of the last frame it sent, once it has sent one.
    frame: Option<u32>,
    /// What it was told last.
    told: String,
}

/// What the outputs of an aircraft drive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Wiring {
    /// A multirotor: the motors from output 1 on, as `ArduCopter` has them.
    Multirotor,
    /// A fixed-wing aircraft: the motor at output 3, as `ArduPlane` has it, and the control surfaces, in the
    /// airframe's order, at the others.
    FixedWing,
}

/// A datagram with outputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Frame {
    number: u32,
    /// The pulse width at each output, µs; 0 at one that is not driven.
    widths_us: [u16; CHANNELS],
}

impl ArduPilot {
    /// Listens on `port` for a program on this computer that is to fly the aircraft of `session`.
    ///
    /// # Errors
    ///
    /// An I/O failure if the port is taken.
    pub fn listen(port: u16, session: &AnySession) -> Result<Self, Failure> {
        let failure =
            |error: io::Error| unheard(&format!("cannot listen on UDP port {port}: {error}"));
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, port)).map_err(failure)?;
        socket.set_read_timeout(Some(START)).map_err(failure)?;
        let address = socket.local_addr().map_err(failure)?;
        Ok(Self {
            socket,
            port: address.port(),
            wiring: match session {
                AnySession::Scenario(_) => Wiring::Multirotor,
                AnySession::Route(_) => Wiring::FixedWing,
            },
            frame: None,
            told: String::new(),
        })
    }

    /// How to start `ArduPilot` for a flight from `home`.
    #[must_use]
    pub fn invitation(&self, home: &Home) -> String {
        let place = home.place();
        format!(
            "waiting for ArduPilot on UDP port {}; start it with --model JSON:127.0.0.1 --home \
             {:.7},{:.7},{},0",
            self.port,
            place.latitude_rad.to_degrees(),
            place.longitude_rad.to_degrees(),
            place.altitude_m
        )
    }

    /// Its next outputs. One that it repeats, since it missed the answer, gets the last answer again.
    ///
    /// # Errors
    ///
    /// An I/O failure if it is not heard in time.
    pub fn outputs(&mut self) -> Result<Actuators, Failure> {
        for _ in 0..REPEATS {
            let Some(frame) = self.receive()? else {
                continue;
            };
            if self.frame != Some(frame.number) {
                self.frame = Some(frame.number);
                return Ok(self.wiring.outputs(&frame.widths_us));
            }
            self.send()?;
        }
        Err(unheard("ArduPilot repeats itself and does not go on"))
    }

    /// The next datagram, if it has outputs.
    fn receive(&self) -> Result<Option<Frame>, Failure> {
        let mut bytes = [0; LONGEST];
        let (length, from) = self
            .socket
            .recv_from(&mut bytes)
            .map_err(|error| lost(&error))?;
        let Some(frame) = bytes.get(..length).and_then(read) else {
            return Ok(None);
        };
        if self.frame.is_none() {
            let connected = self.socket.connect(from);
            connected
                .and_then(|()| self.socket.set_read_timeout(Some(PATIENCE)))
                .map_err(|error| lost(&error))?;
        }
        Ok(Some(frame))
    }

    /// Tells it how the aircraft of `session` moves.
    ///
    /// # Errors
    ///
    /// An I/O failure if it has gone.
    pub fn tell(&mut self, session: &AnySession) -> Result<(), Failure> {
        if let Some(readings) = session.readings() {
            let others = instruments(readings, &session.telemetry());
            self.told = motion(&session.snapshot(), readings, &others);
        }
        self.send()
    }

    fn send(&self) -> Result<(), Failure> {
        let sent = self.socket.send(self.told.as_bytes());
        sent.map(|_| ()).map_err(|error| lost(&error))
    }
}

/// A failure to hear from the autopilot.
fn unheard(message: &str) -> Failure {
    Failure::new(Exit::Io, message)
}

/// `ArduPilot` does not answer, or its port has closed.
fn lost(error: &io::Error) -> Failure {
    match error.kind() {
        ErrorKind::WouldBlock | ErrorKind::TimedOut => unheard("ArduPilot is not heard"),
        ErrorKind::ConnectionRefused | ErrorKind::ConnectionReset => {
            unheard("ArduPilot has stopped")
        }
        _ => unheard(&format!("the link to ArduPilot failed: {error}")),
    }
}

/// The outputs in a datagram; none if it is not one of `ArduPilot`'s.
fn read(datagram: &[u8]) -> Option<Frame> {
    let (header, outputs) = datagram.split_at_checked(HEADER)?;
    let [magic_0, magic_1, _, _, number @ ..] = header else {
        return None;
    };
    let channels = match u16::from_le_bytes([*magic_0, *magic_1]) {
        MAGIC_16 => 16,
        MAGIC_32 => 32,
        _ => return None,
    };
    let (widths, rest) = outputs.as_chunks::<2>();
    if widths.len() != channels || !rest.is_empty() {
        return None;
    }
    let mut widths_us = [0; CHANNELS];
    for (own, width) in widths_us.iter_mut().zip(widths) {
        *own = u16::from_le_bytes(*width);
    }
    Some(Frame {
        number: u32::from_le_bytes(number.try_into().ok()?),
        widths_us,
    })
}

/// What a pulse of `width_us` asks of an ESC: nothing at 1000 µs and all at 2000. An output that
/// `ArduPilot` does not drive is 0.
fn fraction(width_us: u16) -> f64 {
    f64::from(width_us.saturating_sub(1000).min(1000)) / 1000.0
}

/// Where a pulse of `width_us` puts a servo: at one end at 1000 µs, −1, in the middle at 1500 and at the other
/// end at 2000, 1. One that `ArduPilot` does not drive stays in the middle.
fn throw(width_us: u16) -> f64 {
    if width_us == 0 {
        return 0.0;
    }
    (f64::from(width_us.clamp(1000, 2000)) - 1500.0) / 500.0
}

impl Wiring {
    /// What pulses of `widths_us` have the aircraft do.
    fn outputs(self, widths_us: &[u16; CHANNELS]) -> Actuators {
        let mut outputs = Actuators::default();
        if self == Self::Multirotor {
            for (motor, width) in outputs.motors.iter_mut().zip(widths_us) {
                *motor = fraction(*width);
            }
            return outputs;
        }
        let numbered = widths_us.iter().copied().enumerate();
        let (throttle, servos): (Vec<_>, Vec<_>) = numbered.partition(|(at, _)| *at == THROTTLE);
        for (motor, (_, width)) in outputs.motors.iter_mut().zip(throttle) {
            *motor = fraction(width);
        }
        for (surface, (_, width)) in outputs.surfaces.iter_mut().zip(servos) {
            *surface = throw(width);
        }
        outputs
    }
}

/// What the airspeed sensor and the rangefinder say, as far as the aircraft has them and they have measured.
fn instruments(readings: &Readings, telemetry: &Telemetry) -> String {
    let airspeed = readings
        .airspeed
        .filter(|_| readings.samples.airspeed > 0)
        .map(|own| format!(",\"airspeed\":{:?}", own.indicated_m_s));
    airspeed.unwrap_or_default() + &distance(readings, telemetry)
}

/// What a rangefinder says; empty without one. `ArduPilot` 4.7 takes the first
/// distance only beside an attitude in angles, so it is told that too, though it flies by the quaternion.
fn distance(readings: &Readings, telemetry: &Telemetry) -> String {
    if readings.samples.rangefinder == 0 {
        return String::new();
    }
    let range_m = readings.range_m.unwrap_or(NOTHING_M);
    let angles = ["roll", "pitch", "yaw"].map(|name| field(TELEMETRY_FIELDS, telemetry, name));
    format!(",\"attitude\":{angles:?},\"rng_1\":{range_m:?}")
}

/// The aircraft's motion as `ArduPilot` reads it, and what `others` add to it: a line between two line ends.
fn motion(state: &Snapshot, readings: &Readings, others: &str) -> String {
    let [time_s, x, y, z, vx, vy, vz, q_w, q_x, q_y, q_z, ..] = *state;
    let gyro = readings.imu.gyro.value.to_array();
    let force = readings.imu.accelerometer.value.to_array();
    let battery = ["bus_voltage", "battery_current"].map(|name| field(fields(), state, name));
    format!(
        "\n{{\"timestamp\":{time_s:?},\"imu\":{{\"gyro\":{gyro:?},\"accel_body\":{force:?}}},\
         \"position\":{:?},\"quaternion\":{:?},\"velocity\":{:?},\
         \"battery\":{{\"voltage\":{:?},\"current\":{:?}}}{others}}}\n",
        [x, y, z],
        [q_w, q_x, q_y, q_z],
        [vx, vy, vz],
        battery[0],
        battery[1],
    )
}

/// The one of `values` that is called `name` in `channels`.
fn field(channels: impl IntoIterator<Item = Channel>, values: &[f64], name: &str) -> f64 {
    let mut named = channels.into_iter().zip(values);
    named
        .find(|(field, _)| field.name == name)
        .map_or(0.0, |(_, value)| *value)
}

#[cfg(test)]
mod tests {
    use mjk_sensors::air::AirspeedReading;
    use mjk_sim::flight::sensing::Readings;

    use super::{CHANNELS, MAGIC_16, Wiring, distance, fraction, instruments, motion, read, throw};

    #[test]
    fn a_pulse_is_a_fraction_of_the_range() {
        let widths = [0, 999, 1000, 1001, 1500, 2000, 2200, u16::MAX];
        let wanted = [0.0, 0.0, 0.0, 0.001, 0.5, 1.0, 1.0, 1.0_f64];
        let bits = widths.map(|width| fraction(width).to_bits());
        assert_eq!(bits, wanted.map(f64::to_bits));
    }

    #[test]
    fn a_pulse_puts_a_servo_between_its_ends() {
        let widths = [0, 900, 1000, 1250, 1500, 2000, u16::MAX];
        let wanted = [0.0, -1.0, -1.0, -0.5, 0.0, 1.0, 1.0_f64];
        let bits = widths.map(|width| throw(width).to_bits());
        assert_eq!(bits, wanted.map(f64::to_bits));
    }

    #[test]
    fn each_kind_of_aircraft_has_its_own_wiring() {
        let mut widths = [0; CHANNELS];
        let given = [1000, 1250, 1500, 1750, 2000, 1100];
        let slots = widths.iter_mut().zip(given);
        slots.for_each(|(slot, width)| *slot = width);
        let multirotor = Wiring::Multirotor.outputs(&widths);
        let bits = |values: &[f64]| values.iter().copied().map(f64::to_bits).collect::<Vec<_>>();
        assert_eq!(bits(&multirotor.motors), bits(&[0.0, 0.25, 0.5, 0.75]));
        assert_eq!(bits(&multirotor.surfaces), bits(&[0.0; 8]));
        let wing = Wiring::FixedWing.outputs(&widths);
        assert_eq!(bits(&wing.motors), bits(&[0.5, 0.0, 0.0, 0.0]));
        let wanted = [-1.0, -0.5, 0.5, 1.0, -0.8, 0.0, 0.0, 0.0];
        assert_eq!(bits(&wing.surfaces), bits(&wanted));
    }

    #[test]
    fn an_airspeed_sensor_is_heard_only_if_there_is_one() {
        let telemetry = std::array::from_fn(|_| 0.5);
        let mut readings = Readings::default();
        assert_eq!(instruments(&readings, &telemetry), "");
        readings.airspeed = Some(AirspeedReading {
            indicated_m_s: 17.5,
            ..AirspeedReading::default()
        });
        assert_eq!(instruments(&readings, &telemetry), "", "not measured yet");
        readings.samples.airspeed = 1;
        assert_eq!(instruments(&readings, &telemetry), ",\"airspeed\":17.5");
        readings.samples.rangefinder = 1;
        let both = instruments(&readings, &telemetry);
        assert!(
            both.contains("17.5,\"attitude\"") && both.ends_with(":1000.0"),
            "{both}"
        );
    }

    #[test]
    fn what_is_too_short_or_too_long_has_no_outputs() {
        let mut datagram = [0; 41];
        let head = datagram.iter_mut().zip(MAGIC_16.to_le_bytes());
        head.for_each(|(byte, magic)| *byte = magic);
        assert!(read(&datagram[..40]).is_some());
        for length in [0, 7, 8, 38, 39, 41] {
            assert_eq!(read(&datagram[..length]), None, "{length} bytes");
        }
    }

    #[test]
    fn a_rangefinder_says_how_far_or_that_there_is_nothing() {
        let telemetry = std::array::from_fn(|_| 0.5);
        let mut readings = Readings::default();
        assert_eq!(distance(&readings, &telemetry), "");
        readings.samples.rangefinder = 1;
        let nothing = ",\"attitude\":[0.5, 0.5, 0.5],\"rng_1\":1000.0";
        assert_eq!(distance(&readings, &telemetry), nothing);
        readings.range_m = Some(3.25);
        assert!(distance(&readings, &telemetry).ends_with(":3.25"));
        let state = std::array::from_fn(|_| 0.5);
        let told = motion(&state, &readings, &distance(&readings, &telemetry));
        assert!(told.ends_with(",\"rng_1\":3.25}\n"), "{told}");
    }
}
