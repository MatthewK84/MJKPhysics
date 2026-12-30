//! `mjk export` (#79): a recorded run as an MCAP file and as CSV, with the state as it was logged, the
//! sensors' readings, the pilot's commands and what the aircraft hit, each name with its unit; and the
//! logs that it refuses.

use std::collections::BTreeMap;
use std::error::Error;
use std::path::{Path, PathBuf};
use std::process::{self, Command, Output};
use std::{env, fs};

use serde_json::{Value, json};

type Outcome<T> = Result<T, Box<dyn Error>>;

/// An X500 that flies into a wall, with its sensors running.
const CRASH: &str = "schema_version = 1
kind = \"scenario\"
name = \"wall\"
airframe = \"AIRFRAME\"
rotor_model = \"coefficients\"
duration_s = 6.0
start_m = [0.0, 0.0, -3.0]
cruise_m_s = 4.0
sensors = true

[ground]
friction = 0.6

[[obstacles]]
building = { name = \"shed\", foot_m = [4.0, 0.0, 0.0], size_m = [2.0, 8.0, 5.0] }

[[mission]]
hold = { duration_s = 0.5 }

[[mission]]
waypoint = { position_m = [6.0, 0.0, -3.0] }

[[events]]
push = { time_s = 0.1, velocity_m_s = [0.5, 0.0, 0.0] }

[[events]]
knock = { time_s = 0.2, axis = [0.0, 1.0, 0.0], angle_deg = 5.0 }

[[events]]
propeller_damage = { time_s = 0.3, rotor = 2, remaining = 0.9 }
";

fn mjk(args: &[&str]) -> Outcome<Output> {
    Ok(Command::new(env!("CARGO_BIN_EXE_mjk"))
        .args(args)
        .output()?)
}

/// Runs `mjk`, which must succeed.
fn done(args: &[&str]) -> Outcome<()> {
    let output = mjk(args)?;
    if output.status.success() {
        return Ok(());
    }
    Err(text(&output.stderr).into())
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

/// An empty scratch directory for one test.
fn scratch(test: &str) -> Outcome<PathBuf> {
    let dir = env::temp_dir().join(format!("mjk-export-{}-{test}", process::id()));
    if dir.exists() {
        fs::remove_dir_all(&dir)?;
    }
    fs::create_dir_all(&dir)?;
    Ok(dir)
}

fn name(path: &Path) -> String {
    path.display().to_string()
}

/// The run log of the X500 that hits the wall, in `dir`.
fn crash_log(dir: &Path) -> Outcome<String> {
    let airframe = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../airframes/holybro-x500-v2.toml"
    );
    let scenario = dir.join("wall.toml");
    fs::write(&scenario, CRASH.replace("AIRFRAME", airframe))?;
    let log = name(&dir.join("run.json"));
    done(&["run", &name(&scenario), "--log", &log])?;
    Ok(log)
}

/// Takes `count` bytes off the front of `bytes`.
fn take<'a>(bytes: &mut &'a [u8], count: usize) -> Outcome<&'a [u8]> {
    let (own, rest) = bytes.split_at_checked(count).ok_or("too short")?;
    *bytes = rest;
    Ok(own)
}

/// Takes off a little-endian number of `count` bytes.
fn number(bytes: &mut &[u8], count: usize) -> Outcome<u64> {
    let own = take(bytes, count)?.iter().rev();
    Ok(own.fold(0, |all, byte| (all << 8) | u64::from(*byte)))
}

/// Takes off what follows its length.
fn counted<'a>(bytes: &mut &'a [u8], count: usize) -> Outcome<&'a [u8]> {
    let length = usize::try_from(number(bytes, count)?)?;
    take(bytes, length)
}

/// The records of an MCAP file, those in its chunks too: what each is and what it holds.
fn records(file: &[u8]) -> Outcome<Vec<(u8, &[u8])>> {
    let magic = b"\x89MCAP0\r\n";
    let inner = file.strip_prefix(magic).ok_or("no magic")?;
    let mut waiting = vec![inner.strip_suffix(magic).ok_or("no magic")?];
    let mut found = Vec::new();
    while let Some(mut rest) = waiting.pop() {
        while let Some((op, others)) = rest.split_first() {
            rest = others;
            let mut content = counted(&mut rest, 8)?;
            if *op == 0x06 {
                // Times, size and checksum, then the name of the compression, which is empty.
                take(&mut content, 32)?;
                waiting.insert(0, counted(&mut content, 8)?);
            } else {
                found.push((*op, content));
            }
        }
    }
    Ok(found)
}

/// A topic's schema and messages, each with its time in nanoseconds.
#[derive(Default)]
struct Told {
    schema_name: String,
    schema: Value,
    messages: Vec<(u64, Value)>,
}

/// The topics of an MCAP file in JSON.
fn topics(file: &[u8]) -> Outcome<BTreeMap<String, Told>> {
    let mut names = BTreeMap::new();
    let mut schemas = BTreeMap::new();
    let mut told: BTreeMap<String, Told> = BTreeMap::new();
    for (op, mut content) in records(file)? {
        match op {
            0x03 => {
                let id = number(&mut content, 2)?;
                let own = text(counted(&mut content, 4)?);
                assert_eq!(counted(&mut content, 4)?, b"jsonschema");
                let schema: Value = serde_json::from_slice(counted(&mut content, 4)?)?;
                schemas.insert(id, (own, schema));
            }
            0x04 => {
                let id = number(&mut content, 2)?;
                let schema = schemas.get(&number(&mut content, 2)?).cloned();
                let topic = text(counted(&mut content, 4)?);
                assert_eq!(counted(&mut content, 4)?, b"json");
                let (schema_name, schema) = schema.ok_or("a topic without a schema")?;
                let own = told.entry(topic.clone()).or_default();
                (own.schema_name, own.schema) = (schema_name, schema);
                names.insert(id, topic);
            }
            0x05 => {
                let topic = names.get(&number(&mut content, 2)?).ok_or("no topic")?;
                take(&mut content, 4)?;
                let time_ns = number(&mut content, 8)?;
                take(&mut content, 8)?;
                let own = told.get_mut(topic).ok_or("no topic")?;
                own.messages
                    .push((time_ns, serde_json::from_slice(content)?));
            }
            _ => {}
        }
    }
    Ok(told)
}

/// The values of the property called `key` in all of a topic's messages.
fn values(topic: &Told, key: &str) -> Vec<Value> {
    let messages = topic.messages.iter();
    messages
        .map(|(_, message)| message.get(key).cloned().unwrap_or_default())
        .collect()
}

/// The channel of the state log called `name`.
fn logged(log: &Value, name: &str) -> Option<Vec<Value>> {
    let channels = log["channels"].as_array()?;
    let own = channels.iter().find(|channel| channel["name"] == name)?;
    own["values"].as_array().cloned()
}

/// Every message holds only what its schema has, and of its kind.
fn check_schema(name: &str, topic: &Told) {
    let property = |key: &str, own: &str| {
        let found = topic.schema.pointer(&format!("/properties/{key}/{own}"));
        found.and_then(Value::as_str).map(str::to_owned)
    };
    for (_, message) in &topic.messages {
        for (key, value) in message.as_object().into_iter().flatten() {
            let wanted = match value {
                Value::Bool(_) => "boolean",
                Value::Number(_) => "number",
                _ => "nothing else",
            };
            assert_eq!(
                property(key, "type").as_deref(),
                Some(wanted),
                "{name} {key}"
            );
        }
    }
    let properties = topic.schema.pointer("/properties");
    for (key, _) in properties.and_then(Value::as_object).into_iter().flatten() {
        let about = property(key, "description").unwrap_or_default();
        assert!(!about.is_empty(), "{name} {key}");
    }
}

/// The run that hits the wall: its log, and its MCAP file's topics.
fn exported(test: &str) -> Outcome<(Value, BTreeMap<String, Told>)> {
    let dir = scratch(test)?;
    let path = crash_log(&dir)?;
    let out = name(&dir.join("run.mcap"));
    done(&["export", &path, &out])?;
    let told = topics(&fs::read(&out)?)?;
    let log = serde_json::from_str(&fs::read_to_string(&path)?)?;
    fs::remove_dir_all(&dir)?;
    Ok((log, told))
}

#[test]
fn an_mcap_file_has_the_state_and_the_sensors() -> Outcome<()> {
    let (log, told) = exported("mcap")?;
    let found: Vec<&str> = told.keys().map(String::as_str).collect();
    let expected = [
        "/contacts",
        "/events",
        "/sensors/barometer",
        "/sensors/gnss",
        "/sensors/imu",
        "/sensors/magnetometer",
        "/setpoints",
        "/state",
        "/vehicle",
    ];
    assert_eq!(found, expected);
    for (topic, own) in told.iter().filter(|(topic, _)| *topic != "/events") {
        check_schema(topic, own);
        assert_eq!(own.schema_name, format!("mjk{}", topic.replace('/', ".")));
    }
    let state = &told["/state"];
    for (channel, key) in [
        ("time", "time_s"),
        ("down", "down_m"),
        ("velocity_north", "velocity_north_m_s"),
        ("attitude_w", "attitude_w"),
        ("pitch_rate", "pitch_rate_rad_s"),
    ] {
        assert_eq!(Some(values(state, key)), logged(&log, channel), "{key}");
    }
    let times: Vec<u64> = state.messages.iter().map(|(time_ns, _)| *time_ns).collect();
    let every: Vec<u64> = (0..=600).map(|row| row * 10_000_000).collect();
    assert_eq!(times, every);
    let speed = &state.schema["properties"]["velocity_north_m_s"];
    assert_eq!(speed["description"], "velocity north, m/s");
    // The other topics of the vehicle at the same times, and the inertial sensors at every step.
    assert_eq!(told["/vehicle"].messages.len(), 601);
    assert_eq!(told["/setpoints"].messages.len(), 601);
    assert_eq!(told["/sensors/imu"].messages.len(), 6000);
    let force = values(&told["/sensors/imu"], "specific_force_z_m_s2");
    let force = force.first().and_then(Value::as_f64).ok_or("a force")?;
    assert!((-15.0..-5.0).contains(&force), "{force}");
    Ok(())
}

#[test]
fn the_crash_is_in_the_log_panel() -> Outcome<()> {
    let (log, told) = exported("events")?;
    let events = &told["/events"];
    assert_eq!(events.schema_name, "foxglove.Log");
    let crashes = log["crashes"].as_array().ok_or("no crashes")?;
    assert!(crashes.len() > 1, "{crashes:?}");
    assert_eq!(events.messages.len(), crashes.len() + 4);
    let expected = [
        (
            100_000_000,
            2,
            "push",
            "a push adds 0.5 m/s north, 0 m/s east and 0 m/s down",
        ),
        (200_000_000, 2, "knock", "a knock turns it by 5°"),
        (
            300_000_000,
            4,
            "fault",
            "the propeller of rotor 2 is damaged and keeps 0.9 of its thrust",
        ),
    ];
    for ((time_ns, own), (at, level, name, message)) in events.messages.iter().skip(1).zip(expected)
    {
        assert_eq!(*time_ns, at);
        assert_eq!(own["level"], level);
        assert_eq!(
            (&own["name"], &own["message"]),
            (&name.into(), &message.into())
        );
    }
    let (_, first) = &events.messages[0];
    let run = first["message"].as_str().unwrap_or_default();
    assert!(run.starts_with("wall, seed ") && first["level"] == 2);
    for ((time_ns, blow), crash) in events.messages.iter().skip(4).zip(crashes) {
        let stamp = &blow["timestamp"];
        let nanoseconds = stamp["sec"].as_u64().ok_or("no time")? * 1_000_000_000
            + stamp["nsec"].as_u64().ok_or("no time")?;
        assert_eq!(*time_ns, nanoseconds);
        assert_eq!(blow["name"], crash["kind"]);
        let lost = crash["kind"] == "loss";
        assert_eq!(blow["level"], if lost { 4 } else { 3 });
    }
    Ok(())
}

/// An accelerometer and a gyro that both drop out leave no rows; one of them on its own does.
#[test]
fn an_imu_that_drops_out_has_no_rows() -> Outcome<()> {
    let dir = scratch("dropout")?;
    let scenario = dir.join("wall.toml");
    let airframe = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../airframes/holybro-x500-v2.toml"
    );
    let short = CRASH
        .replace("AIRFRAME", airframe)
        .replace("duration_s = 6.0", "duration_s = 4.0");
    let out = |sensor: &str, time_s: f64| {
        format!(
            "[[events]]\nsensor_fault = {{ time_s = {time_s}, sensor = \"{sensor}\", mode = \"dropout\", duration_s = 0.3 }}\n"
        )
    };
    let faults = [out("gyro", 0.4), out("accelerometer", 0.5)].concat();
    fs::write(&scenario, short + &faults)?;
    let (log, tables) = (name(&dir.join("run.json")), dir.join("tables"));
    done(&["run", &name(&scenario), "--log", &log])?;
    done(&["export", &log, "--csv", &name(&tables)])?;
    let imu = fs::read_to_string(tables.join("sensors-imu.csv"))?;
    // Both are out from 0.5 to 0.7 s.
    assert_eq!(imu.lines().count(), 1 + 3800);
    fs::remove_dir_all(&dir)?;
    Ok(())
}

#[test]
fn csv_has_a_file_for_each_topic() -> Outcome<()> {
    let dir = scratch("csv")?;
    let path = crash_log(&dir)?;
    let out = dir.join("tables");
    done(&["export", &path, "--csv", &name(&out)])?;
    let mut files: Vec<String> = fs::read_dir(&out)?
        .map(|entry| entry.map(|own| own.file_name().to_string_lossy().into_owned()))
        .collect::<Result<_, _>>()?;
    files.sort();
    let expected = [
        "contacts.csv",
        "events.csv",
        "sensors-barometer.csv",
        "sensors-gnss.csv",
        "sensors-imu.csv",
        "sensors-magnetometer.csv",
        "setpoints.csv",
        "state.csv",
        "vehicle.csv",
    ];
    assert_eq!(files, expected);
    let state = fs::read_to_string(out.join("state.csv"))?;
    let mut lines = state.lines();
    let header = lines.next().unwrap_or_default();
    assert!(header.starts_with("time_s,north_m,east_m,down_m,velocity_north_m_s,"));
    let log: Value = serde_json::from_str(&fs::read_to_string(&path)?)?;
    let down = lines.map(|line| line.split(',').nth(3).unwrap_or_default().parse::<f64>());
    let wanted = logged(&log, "down").ok_or("no channel")?;
    let wanted: Vec<f64> = wanted.iter().filter_map(Value::as_f64).collect();
    assert_eq!(down.collect::<Result<Vec<f64>, _>>()?, wanted);
    // Before the first tick the controller has not asked for an attitude: the fields are empty.
    let setpoints = fs::read_to_string(out.join("setpoints.csv"))?;
    let first = setpoints.lines().nth(1).unwrap_or_default();
    assert!(first.starts_with("0.0,,,"), "{first}");
    let events = fs::read_to_string(out.join("events.csv"))?;
    assert!(events.starts_with("time_s,level,name,message\n0.0,info,run,\"wall, seed "));
    assert!(events.contains(",warning,impact,\"") || events.contains(",warning,strike,\""));
    fs::remove_dir_all(&dir)?;
    Ok(())
}

#[test]
fn the_reference_run_has_its_state_and_its_commands() -> Outcome<()> {
    let dir = scratch("reference")?;
    let path = name(&dir.join("run.json"));
    done(&["run", "reference", "--log", &path])?;
    let output = mjk(&["export", &path, "-"])?;
    assert!(output.status.success());
    let told = topics(&output.stdout)?;
    let found: Vec<&str> = told.keys().map(String::as_str).collect();
    assert_eq!(found, ["/events", "/pilot/reference", "/state"]);
    let commands = &told["/pilot/reference"];
    assert_eq!(commands.messages.len(), 20);
    let (time_ns, second) = &commands.messages[1];
    assert_eq!((*time_ns, &second["time_s"]), (500_000_000, &json!(0.5)));
    let log: Value = serde_json::from_str(&fs::read_to_string(&path)?)?;
    let given = &log["inputs"][1]["command"]["reference"];
    assert_eq!(second["thrust_n"], given["thrust_n"]);
    assert_eq!(second["yaw_rate_rad_s"], given["rate_rad_s"][2]);
    fs::remove_dir_all(&dir)?;
    Ok(())
}

#[test]
fn a_log_that_does_not_match_its_run_is_refused() -> Outcome<()> {
    let dir = scratch("changed")?;
    let path = crash_log(&dir)?;
    let mut log: Value = serde_json::from_str(&fs::read_to_string(&path)?)?;
    log["seed"] = json!(12345);
    fs::write(&path, log.to_string())?;
    let out = dir.join("run.mcap");
    let refused = mjk(&["export", &path, &name(&out)])?;
    assert_eq!(refused.status.code(), Some(3));
    assert!(text(&refused.stderr).contains("final_hash: the flight ended"));
    assert!(!out.exists());

    done(&["run", "reference", "--log", &path])?;
    let mut reference: Value = serde_json::from_str(&fs::read_to_string(&path)?)?;
    reference["seed"] = json!(12345);
    fs::write(&path, reference.to_string())?;
    let diverged = mjk(&["export", &path, &name(&out)])?;
    assert_eq!(diverged.status.code(), Some(3));
    assert!(text(&diverged.stderr).contains("diverges when it is replayed, at tick"));
    fs::remove_dir_all(&dir)?;
    Ok(())
}

#[test]
fn export_takes_a_log_and_one_place() -> Outcome<()> {
    for args in [
        &["export"][..],
        &["export", "run.json"],
        &["export", "run.json", "--csv"],
        &["export", "run.json", "a.mcap", "b.mcap"],
    ] {
        let output = mjk(args)?;
        assert_eq!(output.status.code(), Some(2), "{args:?}");
        assert!(text(&output.stderr).contains("name one run log, then the MCAP file"));
    }
    let missing = mjk(&["export", "no-such.json", "out.mcap"])?;
    assert_eq!(missing.status.code(), Some(5));
    Ok(())
}
