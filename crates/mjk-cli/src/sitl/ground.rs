//! A ground station that knows one thing: how to give PX4 a mission and have it flown.
//!
//! It offers the mission, hands over the items that PX4 asks for, and then asks for a start each second
//! until PX4 agrees, which it does once it knows where it is. The protocol is `MAVLink`'s,
//! <https://mavlink.io/en/services/mission.html>, over UDP.

use std::io::ErrorKind;
use std::net::{Ipv4Addr, UdpSocket};

use mjk_core::{EngineError, FieldPath};

use super::mavlink::{Kind, Message, Payload, Reader, Sender, whole};
use crate::exit::{Exit, Failure};
use crate::files;

/// How a file with a mission begins.
const TITLE: &str = "QGC WPL 110";
/// The numbers in one of its lines.
const COLUMNS: usize = 12;

/// Who we are.
const GROUND: Sender = Sender {
    system: 255,
    component: 190,
};
/// Whom a message is for: the first aircraft, and its autopilot.
const TO: [u8; 2] = [1, 1];
/// How a ground station describes itself: no mode, a ground station, no autopilot, active.
const PRESENT: [u8; 9] = [0, 0, 0, 0, 6, 8, 0, 4, 3];

/// The command that starts a mission, and arms for it.
const START: u16 = 300;
/// When to ask for the start at the earliest, s: a flight then begins at the same time however long PX4 takes to
/// start.
const EARLIEST_S: f64 = 10.0;
/// How long to wait before saying something again, s.
const AGAIN_S: f64 = 1.0;
/// The most datagrams to read at a time.
const MOST: usize = 100;

/// An item of a mission: its numbers as the file has them.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Item {
    frame: u8,
    command: u16,
    parameters: [f64; 4],
    latitude_deg: f64,
    longitude_deg: f64,
    altitude_m: f64,
}

/// How far it has come.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stage {
    /// PX4 does not have the mission.
    Offering,
    /// It has, and does not fly it.
    Starting,
    /// It flies it.
    Done,
}

/// The ground station.
pub struct Ground {
    socket: UdpSocket,
    port: u16,
    mission: Vec<Item>,
    stage: Stage,
    sequence: u8,
    /// When to say something again, s.
    next_s: f64,
}

impl Ground {
    /// A ground station with the mission in `file`, for the PX4 that hears ground stations on `port`.
    ///
    /// # Errors
    ///
    /// An I/O failure if the file cannot be read or there is no port, and an input failure if it is no
    /// mission.
    pub fn new(file: &str, port: u16) -> Result<Self, Failure> {
        let mission = items(file, &files::read(file)?).map_err(|error| Failure::engine(&error))?;
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0));
        let socket = socket.and_then(|own| own.set_nonblocking(true).map(|()| own));
        let socket = socket
            .map_err(|error| Failure::new(Exit::Io, format!("cannot open a UDP port: {error}")))?;
        Ok(Self {
            socket,
            port,
            mission,
            stage: Stage::Offering,
            sequence: 0,
            next_s: 0.0,
        })
    }

    /// Hears what PX4 has said by `time_s` and answers.
    ///
    /// # Errors
    ///
    /// An I/O failure if the link fails or PX4 refuses the mission.
    pub fn attend(&mut self, time_s: f64) -> Result<(), Failure> {
        for _ in 0..MOST {
            let mut bytes = [0; 2048];
            let length = match self.socket.recv(&mut bytes) {
                Ok(length) => length,
                Err(error) if error.kind() == ErrorKind::WouldBlock => break,
                Err(error) => return Err(failed(&error.to_string())),
            };
            let mut reader = Reader::default();
            reader.take(bytes.get(..length).unwrap_or_default());
            // bound: each pass takes out a message.
            while let Some(message) = reader.message() {
                self.hear(&message, time_s)?;
            }
        }
        if time_s < self.next_s {
            return Ok(());
        }
        self.next_s = time_s + AGAIN_S;
        self.send(Kind::Heartbeat, &Payload::default().with(PRESENT))?;
        match self.stage {
            Stage::Offering => {
                let count = u16::try_from(self.mission.len()).unwrap_or(u16::MAX);
                let offer = Payload::default().with(count.to_le_bytes()).with(TO);
                self.send(Kind::MissionCount, &offer)
            }
            Stage::Starting => {
                let start = Payload::default().floats([0.0; 7]);
                let start = start.with(START.to_le_bytes()).with(TO);
                self.send(Kind::CommandLong, &start)
            }
            Stage::Done => Ok(()),
        }
    }

    fn hear(&mut self, message: &Message, time_s: f64) -> Result<(), Failure> {
        match (message.kind, self.stage) {
            (Kind::MissionRequest | Kind::MissionRequestInt, Stage::Offering) => {
                self.next_s = time_s + AGAIN_S;
                let number = u16::from_le_bytes(message.bytes(0));
                let item = self.mission.get(usize::from(number)).copied();
                item.map_or(Ok(()), |item| {
                    self.send(Kind::MissionItemInt, &item.payload(number))
                })
            }
            (Kind::MissionAck, Stage::Offering) => {
                let [result] = message.bytes(2);
                if result != 0 {
                    return Err(failed(&format!("PX4 refuses it with result {result}")));
                }
                self.stage = Stage::Starting;
                self.next_s = time_s.max(EARLIEST_S);
                Ok(())
            }
            (Kind::CommandAck, Stage::Starting) => {
                let is_start = u16::from_le_bytes(message.bytes(0)) == START;
                if is_start && message.bytes(2) == [0] {
                    self.stage = Stage::Done;
                    eprintln!("PX4 flies the mission from {time_s:.1} s on");
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }

    fn send(&mut self, kind: Kind, payload: &Payload) -> Result<(), Failure> {
        let packet = payload.packet(kind, GROUND, self.sequence);
        self.sequence = self.sequence.wrapping_add(1);
        let sent = self
            .socket
            .send_to(&packet, (Ipv4Addr::LOCALHOST, self.port));
        sent.map(|_| ()).map_err(|error| failed(&error.to_string()))
    }
}

/// The mission does not reach PX4.
fn failed(reason: &str) -> Failure {
    Failure::new(Exit::Io, format!("cannot give PX4 the mission: {reason}"))
}

impl Item {
    /// This as the mission's item `number`.
    fn payload(&self, number: u16) -> Payload {
        let angles = [self.latitude_deg, self.longitude_deg];
        let [latitude, longitude] = angles.map(|own| whole::<i32>(own * 1e7));
        let is_first = u8::from(number == 0);
        Payload::default()
            .floats(self.parameters)
            .with(latitude.to_le_bytes())
            .with(longitude.to_le_bytes())
            .floats([self.altitude_m])
            .with(number.to_le_bytes())
            .with(self.command.to_le_bytes())
            .with(TO)
            .with([self.frame, is_first, 1])
    }
}

/// The mission in `text`, as `QGroundControl` and Mission Planner write one. Its first line is the home, which PX4 does not
/// want.
fn items(document: &str, text: &str) -> Result<Vec<Item>, EngineError> {
    let refuse = |line: usize, reason: String| {
        EngineError::config(document, FieldPath::root().key("line").index(line), reason)
    };
    let mut lines = text.lines().map(str::trim).enumerate();
    if lines.next().is_none_or(|(_, title)| title != TITLE) {
        return Err(refuse(1, format!("must be `{TITLE}`")));
    }
    let mut mission = Vec::new();
    for (at, line) in lines.filter(|(_, line)| !line.is_empty()) {
        let reason = || refuse(at + 1, format!("must have {COLUMNS} numbers"));
        mission.push(item(line).ok_or_else(reason)?);
    }
    if mission.len() < 2 {
        return Err(refuse(3, "must have the mission's first item".to_owned()));
    }
    mission.remove(0);
    Ok(mission)
}

fn item(line: &str) -> Option<Item> {
    let words: Vec<&str> = line.split_whitespace().collect();
    let words: [&str; COLUMNS] = words.try_into().ok()?;
    let [_, _, frame, command, p1, p2, p3, p4, x, y, z, _] = words;
    let number = |word: &str| word.parse().ok().filter(|own: &f64| own.is_finite());
    Some(Item {
        frame: frame.parse().ok()?,
        command: command.parse().ok()?,
        parameters: [number(p1)?, number(p2)?, number(p3)?, number(p4)?],
        latitude_deg: number(x)?,
        longitude_deg: number(y)?,
        altitude_m: number(z)?,
    })
}

#[cfg(test)]
mod tests {
    use super::{Item, items};

    const HOME: &str = "0\t1\t0\t16\t0\t0\t0\t0\t47.5\t8.5\t488.0\t1\n";

    fn refused(text: &str) -> Option<String> {
        items("m.waypoints", text)
            .err()
            .map(|error| error.to_string())
    }

    #[test]
    fn a_mission_is_what_follows_the_home() {
        let text = format!("QGC WPL 110\r\n{HOME}\n1 0 3 22 0 1.5 0 -2 47.25 -8.125 10 1\n");
        let mission = items("m.waypoints", &text);
        let wanted = Item {
            frame: 3,
            command: 22,
            parameters: [0.0, 1.5, 0.0, -2.0],
            latitude_deg: 47.25,
            longitude_deg: -8.125,
            altitude_m: 10.0,
        };
        assert_eq!(mission.ok(), Some(vec![wanted]));
    }

    #[test]
    fn what_is_no_mission_is_refused() {
        let title = "QGC WPL 110\n";
        for (text, why) in [
            (String::new(), "line[1]: must be `QGC WPL 110`"),
            (HOME.to_owned(), "line[1]: must be `QGC WPL 110`"),
            (
                title.to_owned(),
                "line[3]: must have the mission's first item",
            ),
            (format!("{title}{HOME}"), "line[3]: must have"),
            (
                format!("{title}{HOME}1 0 3\n"),
                "line[3]: must have 12 numbers",
            ),
            (
                format!("{title}{HOME}1 0 3 22 0 0 0 0 47 8 NaN 1\n"),
                "line[3]: must have 12 numbers",
            ),
        ] {
            let error = refused(&text).unwrap_or_default();
            assert!(error.contains(why), "{text:?}: {error}");
        }
    }
}
