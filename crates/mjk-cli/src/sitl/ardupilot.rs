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
    /// The number of the last frame it sent, once it has sent one.
    frame: Option<u32>,
    /// What it was told last.
    told: String,
}

/// A datagram with outputs.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Frame {
    number: u32,
    outputs: Actuators,
}

impl ArduPilot {
    /// Listens on `port` for a program on this computer.
    ///
    /// # Errors
    ///
    /// An I/O failure if the port is taken.
    pub fn listen(port: u16) -> Result<Self, Failure> {
        let failure =
            |error: io::Error| unheard(&format!("cannot listen on UDP port {port}: {error}"));
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, port)).map_err(failure)?;
        socket.set_read_timeout(Some(START)).map_err(failure)?;
        let address = socket.local_addr().map_err(failure)?;
        Ok(Self {
            socket,
            port: address.port(),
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
                return Ok(frame.outputs);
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
            let distance = distance(readings, &session.telemetry());
            self.told = motion(&session.snapshot(), readings, &distance);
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
    let mut motors = [0.0; _];
    for (motor, width) in motors.iter_mut().zip(widths) {
        *motor = fraction(u16::from_le_bytes(*width));
    }
    Some(Frame {
        number: u32::from_le_bytes(number.try_into().ok()?),
        outputs: Actuators { motors },
    })
}

/// What a pulse of `width_us` asks of an ESC: nothing at 1000 µs and all at 2000. An output that
/// `ArduPilot` does not drive is 0.
fn fraction(width_us: u16) -> f64 {
    f64::from(width_us.saturating_sub(1000).min(1000)) / 1000.0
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

/// The aircraft's motion as `ArduPilot` reads it, and what a rangefinder adds to it: a line between two
/// line ends.
fn motion(state: &Snapshot, readings: &Readings, distance: &str) -> String {
    let [time_s, x, y, z, vx, vy, vz, q_w, q_x, q_y, q_z, ..] = *state;
    let gyro = readings.imu.gyro.value.to_array();
    let force = readings.imu.accelerometer.value.to_array();
    let battery = ["bus_voltage", "battery_current"].map(|name| field(fields(), state, name));
    format!(
        "\n{{\"timestamp\":{time_s:?},\"imu\":{{\"gyro\":{gyro:?},\"accel_body\":{force:?}}},\
         \"position\":{:?},\"quaternion\":{:?},\"velocity\":{:?},\
         \"battery\":{{\"voltage\":{:?},\"current\":{:?}}}{distance}}}\n",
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
    use mjk_sim::flight::sensing::Readings;

    use super::{MAGIC_16, distance, fraction, motion, read};

    #[test]
    fn a_pulse_is_a_fraction_of_the_range() {
        let widths = [0, 999, 1000, 1001, 1500, 2000, 2200, u16::MAX];
        let wanted = [0.0, 0.0, 0.0, 0.001, 0.5, 1.0, 1.0, 1.0_f64];
        let bits = widths.map(|width| fraction(width).to_bits());
        assert_eq!(bits, wanted.map(f64::to_bits));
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
