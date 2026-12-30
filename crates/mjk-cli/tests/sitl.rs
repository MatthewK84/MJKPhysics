//! `mjk sitl ardupilot` with a stand-in for `ArduPilot`
//! ([#74](https://github.com/MatthewK84/MJKPhysics/issues/74)): what the two say to each other, and how the
//! flight ends. The real one flies in the workflow "Autopilots".

use std::io::{self, BufRead, BufReader, Read};
use std::net::UdpSocket;
use std::path::PathBuf;
use std::process::{self, Child, Command, Output, Stdio};
use std::time::Duration;
use std::{env, fs};

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");

/// Twenty milliseconds on the ground.
const STAND: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"stand\"\n\
    airframe = \"x500.toml\"\n\
    rotor_model = \"coefficients\"\n\
    duration_s = 0.02\n\
    start_m = [0.0, 0.0, 0.0]\n\
    cruise_m_s = 2.0\n\
    sensors = true\n\
    mission = []\n\
    [home]\n\
    latitude_deg = 40.5\n\
    longitude_deg = -105.25\n\
    altitude_m = 1500.0\n\
    [ground]\n\
    friction = 0.6\n\
    standing = true\n";

/// Twenty milliseconds of level flight.
const GLIDE: &str = "schema_version = 1\n\
    kind = \"route\"\n\
    name = \"glide\"\n\
    airframe = \"x8.toml\"\n\
    duration_s = 0.02\n\
    start_m = [0.0, 0.0, -100.0]\n\
    airspeed_m_s = 18.0\n\
    sensors = true\n\
    [home]\n\
    latitude_deg = 40.5\n\
    longitude_deg = -105.25\n\
    altitude_m = 0.0\n\
    [[route]]\n\
    waypoint = { position_m = [500.0, 0.0, -100.0] }\n\
    [[route]]\n\
    loiter = { center_m = [500.0, 300.0, -100.0], radius_m = 100.0 }\n";

/// A directory with `scenario` and the airframes in it.
fn files(test: &str, scenario: &str) -> io::Result<PathBuf> {
    let dir = env::temp_dir().join(format!("mjk-sitl-{}-{test}", process::id()));
    if dir.exists() {
        fs::remove_dir_all(&dir)?;
    }
    fs::create_dir_all(&dir)?;
    fs::write(dir.join("stand.toml"), scenario)?;
    fs::write(dir.join("x500.toml"), X500)?;
    fs::write(dir.join("x8.toml"), X8)?;
    Ok(dir)
}

/// `mjk sitl ardupilot`, listening, and the stand-in that talks to it.
struct Pair {
    mjk: Child,
    said: BufReader<process::ChildStderr>,
    invitation: String,
    socket: UdpSocket,
}

impl Pair {
    /// Starts `mjk` with a scenario in `dir` on a port that it picks.
    fn start(dir: &PathBuf) -> io::Result<Self> {
        let mut mjk = Command::new(env!("CARGO_BIN_EXE_mjk"))
            .args(["sitl", "ardupilot", "stand.toml", "--port", "0"])
            .args(["--log", "run.json", "--seed", "7"])
            .current_dir(dir)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()?;
        let missing = || io::Error::other("mjk says nothing");
        let mut said = BufReader::new(mjk.stderr.take().ok_or_else(missing)?);
        let mut invitation = String::new();
        said.read_line(&mut invitation)?;
        let mut digits = invitation.split(&[' ', ';'][..]);
        let port: u16 = digits
            .find_map(|word| word.parse().ok())
            .ok_or_else(|| io::Error::other(invitation.clone()))?;
        let socket = UdpSocket::bind(("127.0.0.1", 0))?;
        socket.connect(("127.0.0.1", port))?;
        socket.set_read_timeout(Some(Duration::from_secs(20)))?;
        Ok(Self {
            mjk,
            said,
            invitation,
            socket,
        })
    }

    /// Sends the pulses `widths_us` as frame `number`, and returns the answer.
    fn tell(&self, magic: u16, number: u32, widths_us: &[u16]) -> io::Result<String> {
        self.socket.send(&datagram(magic, number, widths_us))?;
        let mut answer = [0; 2000];
        let length = self.socket.recv(&mut answer)?;
        Ok(String::from_utf8_lossy(answer.get(..length).unwrap_or_default()).into_owned())
    }

    /// Waits for `mjk` to end.
    fn end(mut self) -> io::Result<Output> {
        let mut stderr = Vec::new();
        self.said.read_to_end(&mut stderr)?;
        let mut output = self.mjk.wait_with_output()?;
        output.stderr = stderr;
        Ok(output)
    }
}

/// What `ArduPilot` sends as frame `number`.
fn datagram(magic: u16, number: u32, widths_us: &[u16]) -> Vec<u8> {
    let head = [magic, 1000].into_iter().flat_map(u16::to_le_bytes);
    let widths = widths_us.iter().flat_map(|width| width.to_le_bytes());
    head.chain(number.to_le_bytes()).chain(widths).collect()
}

/// The pulses of 16 outputs, the first four of them `first`.
fn sixteen(first: [u16; 4]) -> Vec<u16> {
    first.into_iter().chain([0; 12]).collect()
}

/// Runs `mjk` with `args` in `dir`, and returns its exit code.
fn run(dir: &PathBuf, args: &[&str]) -> io::Result<Option<i32>> {
    let mut mjk = Command::new(env!("CARGO_BIN_EXE_mjk"));
    let output = mjk.args(args).current_dir(dir).output()?;
    Ok(output.status.code())
}

#[test]
fn a_flight_goes_step_by_step_and_flies_again_without_the_autopilot() -> io::Result<()> {
    let dir = files("steps", STAND)?;
    let pair = Pair::start(&dir)?;
    let place = "--model JSON:127.0.0.1 --home 40.5000000,-105.2500000,1500,0";
    assert!(pair.invitation.contains(place), "{}", pair.invitation);
    // Something else that finds the port is not heard.
    pair.socket.send(b"hello")?;
    for number in 0..20 {
        let answer = pair.tell(18458, number, &sixteen([1000, 1250, 2000, 900]))?;
        let time = format!(
            "\n{{\"timestamp\":{:?},\"imu\":{{\"gyro\":[",
            f64::from(number + 1) / 1000.0
        );
        assert!(
            answer.starts_with(&time) && answer.ends_with("}\n"),
            "{answer}"
        );
        let parts = [
            "\"accel_body\":[",
            "\"position\":[",
            "\"quaternion\":[",
            "\"velocity\":[",
            "\"battery\":{\"voltage\":1",
        ];
        assert!(parts.iter().all(|part| answer.contains(part)), "{answer}");
        assert!(!answer.contains("rng_1"), "the X500 has no rangefinder");
    }
    let output = pair.end()?;
    let report = String::from_utf8_lossy(&output.stdout).into_owned();
    assert_eq!(output.status.code(), Some(0), "{report}");
    assert!(
        report.starts_with("stand run, seed 7: 20 ticks"),
        "{report}"
    );
    let log = fs::read_to_string(dir.join("run.json"))?;
    let motors = r#""inputs":[{"tick":0,"command":{"autopilot":{"motors":[0.0,0.25,1.0,0.0]}}}]"#;
    assert!(log.contains(motors), "{log}");
    assert_eq!(run(&dir, &["replay", "run.json"])?, Some(0));
    let export = ["export", "run.json", "--csv", "tables"];
    assert_eq!(run(&dir, &export)?, Some(0));
    assert_eq!(
        fs::read_to_string(dir.join("tables/autopilot.csv"))?,
        "time_s,motor_0,motor_1,motor_2,motor_3\n0.0,0.0,0.25,1.0,0.0\n"
    );
    // What it asked for on the way is its own: there is a header, and a row from before its first outputs.
    let setpoints = fs::read_to_string(dir.join("tables/setpoints.csv"))?;
    assert_eq!(setpoints.lines().count(), 2, "{setpoints}");
    fs::remove_dir_all(&dir)
}

/// The motor is at output 3, and the elevons at 1 and 2.
#[test]
fn a_fixed_wing_aircraft_is_steered() -> io::Result<()> {
    let dir = files("wing", GLIDE)?;
    let pair = Pair::start(&dir)?;
    for number in 0..20 {
        let answer = pair.tell(18458, number, &sixteen([1250, 2000, 1600, 0]))?;
        let airspeed = answer.split("\"airspeed\":").nth(1);
        let airspeed = airspeed.and_then(|rest| rest.trim_end_matches("}\n").parse::<f64>().ok());
        if number < 9 {
            assert_eq!(airspeed, None, "it measures 100 times a second");
            continue;
        }
        assert!(
            airspeed.is_some_and(|own| (own - 18.0).abs() < 2.0),
            "{answer}"
        );
    }
    let output = pair.end()?;
    assert_eq!(output.status.code(), Some(0));
    let log = fs::read_to_string(dir.join("run.json"))?;
    let outputs = r#"{"motors":[0.6,0.0,0.0,0.0],"surfaces":[-0.5,1.0,0.0,0.0,0.0,0.0,0.0,0.0]}"#;
    assert!(log.contains(outputs), "{log}");
    assert_eq!(run(&dir, &["replay", "run.json"])?, Some(0));
    let export = ["export", "run.json", "--csv", "tables"];
    assert_eq!(run(&dir, &export)?, Some(0));
    let mut surfaces = fs::read_dir(dir.join("tables"))?
        .filter_map(Result::ok)
        .map(|entry| entry.path())
        .filter(|path| path.to_string_lossy().ends_with("surfaces.csv"));
    let table = fs::read_to_string(surfaces.next().unwrap_or_default())?;
    assert!(
        table.starts_with("time_s,surface_0,surface_1,") && table.contains("\n0.0,-0.5,1.0,0.0,"),
        "{table}"
    );
    fs::remove_dir_all(&dir)
}

#[test]
fn a_repeated_frame_gets_the_same_answer_and_flies_no_step() -> io::Result<()> {
    let dir = files("again", STAND)?;
    let mut pair = Pair::start(&dir)?;
    let widths = [1100; 32];
    let first = pair.tell(29569, 5, &widths)?;
    assert_eq!(pair.tell(29569, 5, &widths)?, first);
    assert_ne!(pair.tell(29569, 6, &widths)?, first);
    // It is not heard from again: its port closes, and the next answer finds nobody.
    pair.socket.send(&datagram(29569, 7, &widths))?;
    pair.socket = UdpSocket::bind(("127.0.0.1", 0))?;
    let output = pair.end()?;
    assert_eq!(output.status.code(), Some(5));
    let errors = String::from_utf8_lossy(&output.stderr).into_owned();
    assert!(errors.contains("error: ArduPilot has stopped"), "{errors}");
    // What was flown is recorded.
    let log = fs::read_to_string(dir.join("run.json"))?;
    assert!(log.contains(r#""ticks":3,"#), "{log}");
    fs::remove_dir_all(&dir)
}

#[test]
fn what_cannot_be_flown_is_refused_before_anyone_waits() -> io::Result<()> {
    let blind = STAND.replacen("sensors = true\n", "", 1);
    let blind =
        blind.split("[home]").next().unwrap_or_default().to_owned() + "[ground]\nfriction = 0.6\n";
    let dir = files("refused", &blind)?;
    let taken = UdpSocket::bind(("127.0.0.1", 0))?;
    let port = taken.local_addr()?.port().to_string();
    for (args, code, why) in [
        (vec!["sitl"], 2, "name the autopilot, `ardupilot` or `px4`"),
        (vec!["sitl", "other", "stand.toml"], 2, "name the autopilot"),
        (
            vec!["sitl", "ardupilot", "stand.toml", "--port", "70000"],
            2,
            "--port takes a whole number from 0 to 65535; found `70000`",
        ),
        (
            vec!["sitl", "ardupilot", "stand.toml", "--fast"],
            2,
            "unknown option to sitl: `--fast`",
        ),
        (
            vec!["sitl", "ardupilot", "stand.toml"],
            3,
            "stand.toml: sensors: an autopilot reads the aircraft's sensors, so must be true",
        ),
        (
            vec!["sitl", "ardupilot", "sensed.toml", "--port", &port],
            5,
            "cannot listen on UDP port",
        ),
    ] {
        fs::write(dir.join("sensed.toml"), STAND)?;
        let output = Command::new(env!("CARGO_BIN_EXE_mjk"))
            .args(&args)
            .current_dir(&dir)
            .output()?;
        let errors = String::from_utf8_lossy(&output.stderr).into_owned();
        assert_eq!(output.status.code(), Some(code), "{args:?}: {errors}");
        assert!(errors.contains(why), "{args:?}: {errors}");
    }
    fs::remove_dir_all(&dir)
}
