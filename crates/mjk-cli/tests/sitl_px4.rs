//! `mjk sitl px4` with a stand-in for PX4 ([#75](https://github.com/MatthewK84/MJKPhysics/issues/75)): what
//! the two say to each other, and how the flight ends. The real one flies in the workflow "Autopilots".

use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{TcpStream, UdpSocket};
use std::path::{Path, PathBuf};
use std::process::{self, Child, ChildStderr, Command, Output, Stdio};
use std::time::Duration;
use std::{env, fs};

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");

const HIL_ACTUATOR_CONTROLS: u8 = 93;
const HIL_SENSOR: u8 = 107;
const HIL_GPS: u8 = 113;

/// A mission of a takeoff and a landing.
const MISSION: &str = "QGC WPL 110\n\
    0 1 0 16 0 0 0 0 40.5 -105.25 1500 1\n\
    1 0 3 22 0 0 0 0 40.5 -105.25 10 1\n\
    2 0 3 21 0 0 0 0 40.6 -105.35 0 1\n";

/// The X500 on the ground for `duration_s`.
fn stand(duration_s: f64) -> String {
    format!(
        "schema_version = 1\nkind = \"scenario\"\nname = \"stand\"\nairframe = \"x500.toml\"\n\
         rotor_model = \"coefficients\"\nduration_s = {duration_s:?}\nstart_m = [0.0, 0.0, 0.0]\n\
         cruise_m_s = 2.0\nsensors = true\nmission = []\n\
         [home]\nlatitude_deg = 40.5\nlongitude_deg = -105.25\naltitude_m = 1500.0\n\
         [ground]\nfriction = 0.6\nstanding = true\n"
    )
}

/// A route, which is for a fixed-wing aircraft.
const GLIDE: &str = "schema_version = 1\nkind = \"route\"\nname = \"glide\"\nairframe = \"x8.toml\"\n\
    duration_s = 0.02\nstart_m = [0.0, 0.0, -100.0]\nairspeed_m_s = 18.0\nsensors = true\n\
    [home]\nlatitude_deg = 40.5\nlongitude_deg = -105.25\naltitude_m = 0.0\n\
    [[route]]\nwaypoint = { position_m = [500.0, 0.0, -100.0] }\n\
    [[route]]\nloiter = { center_m = [500.0, 300.0, -100.0], radius_m = 100.0 }\n";

fn files(test: &str, scenario: &str) -> io::Result<PathBuf> {
    let dir = env::temp_dir().join(format!("mjk-px4-{}-{test}", process::id()));
    if dir.exists() {
        fs::remove_dir_all(&dir)?;
    }
    fs::create_dir_all(&dir)?;
    fs::write(dir.join("stand.toml"), scenario)?;
    fs::write(dir.join("glide.toml"), GLIDE)?;
    fs::write(dir.join("x500.toml"), X500)?;
    fs::write(dir.join("x8.toml"), X8)?;
    fs::write(dir.join("m.waypoints"), MISSION)?;
    Ok(dir)
}

/// The byte that a message's checksum has besides its bytes, as the message definitions give it.
fn extra(number: u8) -> u8 {
    match number {
        0 => 50,
        44 => 221,
        47 => 153,
        51 => 196,
        73 => 38,
        76 => 152,
        77 => 143,
        HIL_ACTUATOR_CONTROLS => 47,
        HIL_SENSOR => 108,
        HIL_GPS => 124,
        _ => 0,
    }
}

/// The checksum of `bytes`, a bit at a time.
fn checksum(bytes: &[u8]) -> [u8; 2] {
    let mut sum = 0xFFFF_u16;
    for byte in bytes {
        sum ^= u16::from(*byte);
        for _ in 0..8 {
            sum = if sum & 1 == 1 {
                (sum >> 1) ^ 0x8408
            } else {
                sum >> 1
            };
        }
    }
    sum.to_le_bytes()
}

fn packet(number: u8, payload: &[u8]) -> io::Result<Vec<u8>> {
    let length = u8::try_from(payload.len()).map_err(io::Error::other)?;
    let mut packet = vec![0xFD, length, 0, 0, 0, 1, 1, number, 0, 0];
    packet.extend(payload);
    let mut summed = packet.get(1..).unwrap_or_default().to_vec();
    summed.push(extra(number));
    packet.extend(checksum(&summed));
    Ok(packet)
}

/// A message's number and its payload, with the zeros that were left out.
type Heard = (u8, Vec<u8>);

/// Reads a packet from the bytes that `take` gives.
fn heard(mut take: impl FnMut(&mut [u8]) -> io::Result<()>) -> io::Result<Heard> {
    let mut head = [0; 10];
    take(&mut head)?;
    let [magic, length, _, _, _, _, _, number, ..] = head;
    assert_eq!(magic, 0xFD);
    let mut rest = vec![0; usize::from(length) + 2];
    take(&mut rest)?;
    let sum = rest.split_off(usize::from(length));
    let summed: Vec<u8> = head
        .into_iter()
        .skip(1)
        .chain(rest.iter().copied())
        .collect();
    let summed = [summed, vec![extra(number)]].concat();
    assert_eq!(sum, checksum(&summed), "message {number}");
    rest.resize(255, 0);
    Ok((number, rest))
}

/// The number of `N` bytes that begins at `at`.
fn bytes<const N: usize>(payload: &[u8], at: usize) -> [u8; N] {
    std::array::from_fn(|own| payload.get(at + own).copied().unwrap_or(0))
}

fn float(payload: &[u8], at: usize) -> f64 {
    f64::from(f32::from_le_bytes(bytes(payload, at)))
}

/// `mjk sitl px4`, listening, and the stand-in that is connected to it.
struct Pair {
    mjk: Child,
    said: BufReader<ChildStderr>,
    link: TcpStream,
}

impl Pair {
    fn start(dir: &Path, more: &[&str]) -> io::Result<Self> {
        let mut mjk = Command::new(env!("CARGO_BIN_EXE_mjk"))
            .args(["sitl", "px4", "stand.toml", "--port", "0"])
            .args(["--log", "run.json", "--seed", "7"])
            .args(more)
            .current_dir(dir)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()?;
        let missing = || io::Error::other("mjk says nothing");
        let mut said = BufReader::new(mjk.stderr.take().ok_or_else(missing)?);
        let mut invitation = String::new();
        said.read_line(&mut invitation)?;
        assert!(
            invitation.contains("PX4_SIM_MODEL=none_iris"),
            "{invitation}"
        );
        let mut words = invitation.split(&[' ', ';'][..]);
        let port: Option<u16> = words.find_map(|word| word.parse().ok());
        let port = port.ok_or_else(|| io::Error::other(invitation.clone()))?;
        let link = TcpStream::connect(("127.0.0.1", port))?;
        link.set_read_timeout(Some(Duration::from_secs(20)))?;
        Ok(Self { mjk, said, link })
    }

    /// The messages up to the next reading of the sensors, which is the last of them.
    fn sensors(&mut self) -> io::Result<Vec<Heard>> {
        let mut all = Vec::new();
        // bound: `mjk` ends a round with the sensors, and the read times out.
        loop {
            let message = heard(|own| self.link.read_exact(own))?;
            let is_last = message.0 == HIL_SENSOR;
            all.push(message);
            if is_last {
                return Ok(all);
            }
        }
    }

    /// Answers the reading of the time `time_us` with `motors`.
    fn answer(&mut self, time_us: u64, motors: [f32; 4]) -> io::Result<()> {
        let mut payload = time_us.to_le_bytes().to_vec();
        payload.extend(1_u64.to_le_bytes());
        payload.extend(motors.iter().flat_map(|own| own.to_le_bytes()));
        self.link
            .write_all(&packet(HIL_ACTUATOR_CONTROLS, &payload)?)
    }

    fn end(mut self) -> io::Result<Output> {
        let mut stderr = Vec::new();
        self.said.read_to_end(&mut stderr)?;
        let mut output = self.mjk.wait_with_output()?;
        output.stderr = stderr;
        Ok(output)
    }
}

fn errors(output: &Output) -> String {
    String::from_utf8_lossy(&output.stderr).into_owned()
}

/// What the readings of 0.42 s were marked as, and the `last` of them.
fn check_sensors(marks: &[u32], last: &[u8]) {
    let every = |mark: u32| marks.iter().filter(|own| *own & mark == mark).count();
    let counts = [
        0b11_1111,
        0b1_1100_0000,
        0b1_1010_0000_0000,
        0b100_0000_0000,
    ]
    .map(every);
    assert_eq!(counts, [105, 42, 21, 0], "the rates are 250, 100 and 50 Hz");
    // The earth's field in gauss, and the pressure at 1500 m in hectopascals.
    let field = [32, 36, 40].map(|at| float(last, at) * float(last, at));
    let strength = field.iter().sum::<f64>().sqrt();
    assert!((0.4..0.65).contains(&strength), "{strength}");
    assert!((float(last, 44) - 845.6).abs() < 2.0);
}

/// The fixes of 0.42 s at rest.
fn check_fixes(fixes: &[Vec<u8>]) {
    // Ten fixes a second, each 0.1 s old: the first is of 0.1 s.
    assert_eq!(fixes.len(), 3);
    let fix = fixes.first().cloned().unwrap_or_default();
    let place = [8, 12, 16].map(|at| i32::from_le_bytes(bytes(&fix, at)));
    let away = [405_000_000, -1_052_500_000, 1_500_000].map(f64::from);
    let near = place.map(f64::from).into_iter().zip(away);
    assert!(
        near.into_iter()
            .all(|(own, wanted)| (own - wanted).abs() < 10_000.0),
        "{place:?}"
    );
    assert_eq!(bytes(&fix, 20), [127, 0, 250, 0], "its errors in cm");
    assert_eq!(bytes(&fix, 32), [255, 255, 3, 12]);
}

#[test]
fn px4_reads_the_sensors_and_drives_the_motors() -> io::Result<()> {
    let dir = files("steps", &stand(0.42))?;
    let mut pair = Pair::start(&dir, &[])?;
    let (mut marks, mut fixes, mut last) = (Vec::new(), Vec::new(), Vec::new());
    for number in 1..=105_u64 {
        let messages = pair.sensors()?;
        let (_, sensed) = messages.last().cloned().unwrap_or_default();
        let time_us = u64::from_le_bytes(bytes(&sensed, 0));
        assert_eq!(time_us, 4000 * number);
        let felt = float(&sensed, 16);
        assert!(number < 50 || (felt + 9.8).abs() < 1.0, "it stands: {felt}");
        marks.push(u32::from_le_bytes(bytes(&sensed, 60)));
        last = sensed;
        let others = messages.into_iter().filter(|(own, _)| *own == HIL_GPS);
        fixes.extend(others.map(|(_, payload)| payload));
        // While it starts, it may give no answer.
        if number > 2 {
            pair.answer(time_us, [0.0, 0.03125, 0.0625, f32::NAN])?;
        }
    }
    check_sensors(&marks, &last);
    check_fixes(&fixes);
    let output = pair.end()?;
    assert_eq!(output.status.code(), Some(0), "{}", errors(&output));
    let log = fs::read_to_string(dir.join("run.json"))?;
    let motors = r#"{"tick":12,"command":{"autopilot":{"motors":[0.0,0.03125,0.0625,0.0]}}}]"#;
    assert!(log.contains(motors), "{log}");
    let replay = Command::new(env!("CARGO_BIN_EXE_mjk"))
        .args(["replay", "run.json"])
        .current_dir(&dir)
        .output()?;
    assert_eq!(replay.status.code(), Some(0));
    fs::remove_dir_all(&dir)
}

/// The stand-in's side of the ground link.
struct Station {
    socket: UdpSocket,
}

impl Station {
    /// The next message that is no heartbeat, and who sent it.
    fn next(&self) -> io::Result<(Heard, std::net::SocketAddr)> {
        for _ in 0..50 {
            let mut datagram = [0; 300];
            let (length, from) = self.socket.recv_from(&mut datagram)?;
            let mut rest = datagram.get(..length).unwrap_or_default();
            let message = heard(|own| rest.read_exact(own))?;
            if message.0 != 0 {
                return Ok((message, from));
            }
        }
        Err(io::Error::other("nothing but heartbeats"))
    }
}

/// Flies ten seconds and a little, with a mission. The stand-in takes it, and agrees to the second request
/// for a start; or it refuses it with `result`.
fn mission(test: &str, result: u8) -> io::Result<Output> {
    let dir = files(test, &stand(11.5))?;
    let socket = UdpSocket::bind(("127.0.0.1", 0))?;
    socket.set_read_timeout(Some(Duration::from_secs(20)))?;
    let port = socket.local_addr()?.port().to_string();
    let station = Station { socket };
    let more = ["--mission", "m.waypoints", "--ground-port", &port];
    let mut pair = Pair::start(&dir, &more)?;
    let sender = std::thread::spawn(move || take(&station, result));
    // bound: `mjk` closes the link at the end of the flight.
    while let Ok(messages) = pair.sensors() {
        let time_us = messages
            .last()
            .map(|(_, own)| u64::from_le_bytes(bytes(own, 0)));
        if pair.answer(time_us.unwrap_or_default(), [0.0; 4]).is_err() {
            break;
        }
        // The other thread has to keep up with a flight much faster than time.
        std::thread::sleep(Duration::from_micros(500));
    }
    let output = pair.end()?;
    let taken = sender
        .join()
        .map_err(|_| io::Error::other("the station failed"))?;
    taken?;
    fs::remove_dir_all(&dir)?;
    Ok(output)
}

fn take(station: &Station, result: u8) -> io::Result<()> {
    let ((number, count), from) = station.next()?;
    assert_eq!((number, bytes(&count, 0)), (44, [2, 0, 1, 1]));
    let send = |own: Vec<u8>| station.socket.send_to(&own, from).map(|_| ());
    for (wanted, own_command, height_m) in [(0_u8, 22, 10.0_f64), (1, 21, 0.0)] {
        send(packet(51, &[wanted, 0, 255, 190])?)?;
        let ((kind, item), _) = station.next()?;
        assert_eq!((kind, bytes(&item, 28)), (73, [wanted, 0]));
        assert_eq!(bytes(&item, 30), [own_command, 0]);
        let latitude = 405_000_000 + 1_000_000 * i32::from(wanted);
        assert_eq!(i32::from_le_bytes(bytes(&item, 16)), latitude);
        assert_eq!(float(&item, 24).to_bits(), height_m.to_bits());
        assert_eq!(bytes(&item, 32), [1, 1, 3, 1 - wanted, 1]);
    }
    send(packet(47, &[255, 190, result, 0])?)?;
    if result != 0 {
        return Ok(());
    }
    for answer in [1_u8, 0] {
        let ((kind, command), _) = station.next()?;
        assert_eq!(
            (kind, bytes(&command, 28)),
            (76, [44, 1, 1, 1]),
            "command 300"
        );
        send(packet(77, &[44, 1, answer])?)?;
    }
    Ok(())
}

#[test]
fn a_mission_is_handed_over_and_started() -> io::Result<()> {
    let output = mission("mission", 0)?;
    assert_eq!(output.status.code(), Some(0), "{}", errors(&output));
    let said = errors(&output);
    assert!(
        said.contains("PX4 flies the mission from 11.0 s on"),
        "{said}"
    );
    Ok(())
}

#[test]
fn a_mission_that_px4_refuses_ends_the_flight() -> io::Result<()> {
    let output = mission("refusal", 5)?;
    assert_eq!(output.status.code(), Some(5));
    let said = errors(&output);
    let why = "cannot give PX4 the mission: PX4 refuses it with result 5";
    assert!(said.contains(why), "{said}");
    Ok(())
}

#[test]
fn a_flight_ends_where_px4_leaves_it() -> io::Result<()> {
    let dir = files("leaves", &stand(1.0))?;
    let mut pair = Pair::start(&dir, &["--speed", "100"])?;
    pair.sensors()?;
    pair.answer(4000, [0.1; 4])?;
    pair.sensors()?;
    pair.link.shutdown(std::net::Shutdown::Both)?;
    let output = pair.end()?;
    assert_eq!(output.status.code(), Some(5));
    assert!(
        errors(&output).contains("error: PX4 has stopped"),
        "{}",
        errors(&output)
    );
    let log = fs::read_to_string(dir.join("run.json"))?;
    assert!(log.contains(r#""ticks":8,"#), "{log}");
    fs::remove_dir_all(&dir)
}

/// Stands for a port that is taken.
const PORT: &str = "PORT";

/// Words after `mjk sitl px4`, the exit code, and what it says.
const REFUSED: [(&[&str], i32, &str); 7] = [
    (&["glide.toml"], 3, "PX4 flies multirotors here"),
    (&["stand.toml", "--mission", "none"], 5, "cannot read none"),
    (
        &["stand.toml", "--mission", "bad.waypoints"],
        3,
        "must be `QGC WPL 110`",
    ),
    (
        &["stand.toml", "--port", PORT],
        5,
        "cannot listen on TCP port",
    ),
    (
        &["stand.toml", "--speed", "0"],
        2,
        "--speed takes a whole number from 1 up",
    ),
    (
        &["stand.toml", "--ground-port", "x"],
        2,
        "--ground-port takes a whole number",
    ),
    (
        &["stand.toml", "--fast"],
        2,
        "unknown option to sitl: `--fast`",
    ),
];

#[test]
fn what_px4_cannot_fly_is_refused_before_anyone_waits() -> io::Result<()> {
    let dir = files("refused", &stand(0.02))?;
    fs::write(dir.join("bad.waypoints"), "a mission\n")?;
    let taken = std::net::TcpListener::bind(("127.0.0.1", 0))?;
    let port = taken.local_addr()?.port().to_string();
    for (more, code, why) in REFUSED {
        let taken_port = |word: &&str| (*word).replace(PORT, &port);
        let more: Vec<String> = more.iter().map(taken_port).collect();
        let output = Command::new(env!("CARGO_BIN_EXE_mjk"))
            .args(["sitl", "px4"])
            .args(&more)
            .current_dir(&dir)
            .output()?;
        assert_eq!(
            output.status.code(),
            Some(code),
            "{more:?}: {}",
            errors(&output)
        );
        assert!(
            errors(&output).contains(why),
            "{more:?}: {}",
            errors(&output)
        );
    }
    fs::remove_dir_all(&dir)
}
