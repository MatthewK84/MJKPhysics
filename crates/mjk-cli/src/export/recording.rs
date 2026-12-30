//! What is exported of a run log, and what comes from flying it again.

use mjk_math::{Frame, Vec3};
use mjk_sensors::gnss::GnssReading;
use mjk_sensors::inertial::ImuReading;
use mjk_sim::autopilot::MAX_SURFACES;
use mjk_sim::config::{Action, Event as ScenarioEvent};
use mjk_sim::flight::sensing::{Readings, Samples};
use mjk_sim::flyable::AnySession;
use mjk_sim::log::{Channel, ChannelLog};
use mjk_sim::run_log::{LoggedCommand, LoggedCrash, LoggedSticks, RunLog, replay_run, watch_run};
use mjk_sim::scenario::ROTORS;
use mjk_sim::snapshot::fields;
use mjk_sim::telemetry::TELEMETRY_FIELDS;
use mjk_sim::validation::determinism::CHANNELS;

use super::table::{Column, Event, Level, Recording, Row, Table};
use crate::exit::{Exit, Failure};
use crate::replay::replay_failure;

/// What is exported of `log`, which is called `document` in errors.
///
/// # Errors
///
/// As [`watch_run`], and an input failure if a log of the reference run does not match its replay.
pub fn of(document: &str, log: &RunLog) -> Result<Recording, Failure> {
    let mut tables = vec![logged(
        "/state",
        "Position and velocity in world axes (north, east, down), attitude from body to world axes, and \
         rates about the body's axes",
        &log.channels,
    )];
    if log.source.is_none() {
        check(document, log)?;
    } else {
        let mut watched = Watched::new(log.physics_hz / log.sample_hz.max(1));
        watch_run(document, log, &mut |session| watched.look(session))
            .map_err(|error| replay_failure(&error))?;
        tables.extend(watched.tables());
    }
    tables.extend(commands(log));
    tables.push(logged(
        "/contacts",
        "How the forces of contact were found, in each step that had any",
        &log.contacts,
    ));
    tables.push(logged("/load", "The slung load", &log.load));
    let source = log.source.as_ref();
    let happened = source.map(|own| own.events(log.ticks)).transpose();
    let happened = happened.map_err(|error| Failure::engine(&error))?;
    let crashes = log.crashes.iter().map(crash);
    let mut events: Vec<Event> = std::iter::once(start(log)).chain(crashes).collect();
    events.extend(happened.unwrap_or_default().iter().map(event));
    events.sort_by(|one, other| one.time_s.total_cmp(&other.time_s));
    Ok(Recording {
        tables: tables.into_iter().filter_map(Table::trimmed).collect(),
        events,
    })
}

/// The reference run is replayed: it has no vehicle to watch, and nothing that its log does not hold.
fn check(document: &str, log: &RunLog) -> Result<(), Failure> {
    let report = replay_run(document, log).map_err(|error| replay_failure(&error))?;
    report.divergence.map_or(Ok(()), |divergence| {
        let message = format!("{document} diverges when it is replayed, at {divergence}");
        Err(Failure::new(Exit::Input, message))
    })
}

/// The channels of a log, the first of which is the time.
fn logged(topic: &str, about: &'static str, channels: &[ChannelLog]) -> Table {
    let Some((time, others)) = channels.split_first() else {
        return Table::new(topic, about, Vec::new());
    };
    let columns = others.iter();
    let columns = columns.map(|channel| Column::number(&channel.name, &channel.unit));
    let mut table = Table::new(topic, about, columns.collect());
    let times = time.values.iter().enumerate();
    table.rows = times
        .map(|(place, at)| Row {
            time_s: at.0,
            values: others
                .iter()
                .map(|channel| channel.values.get(place).map_or(f64::NAN, |own| own.0))
                .collect(),
        })
        .collect();
    table
}

/// The first event: which run it is.
fn start(log: &RunLog) -> Event {
    Event {
        time_s: 0.0,
        level: Level::Info,
        name: "run".to_owned(),
        message: format!(
            "{}, seed {}, {} ticks at {} Hz, final fingerprint {}",
            log.scenario, log.seed, log.ticks, log.physics_hz, log.final_hash
        ),
    }
}

/// What the scenario did to the vehicle.
fn event(own: &ScenarioEvent) -> Event {
    let (level, name) = match own.action {
        Action::Push { .. } => (Level::Info, "push"),
        Action::Knock { .. } => (Level::Info, "knock"),
        Action::Fail(_) => (Level::Error, "fault"),
    };
    Event {
        time_s: own.time_s,
        level,
        name: name.to_owned(),
        message: own.action.to_string(),
    }
}

fn crash(crash: &LoggedCrash) -> Event {
    let against = crash.against.as_ref();
    let what = against.map_or_else(
        || format!("{} came off", crash.part),
        |own| format!("{} hit {own}", crash.part),
    );
    let level = if crash.kind == "loss" {
        Level::Error
    } else {
        Level::Warning
    };
    Event {
        time_s: crash.time_s,
        level,
        name: crash.kind.clone(),
        message: format!(
            "{what}: {:.3} N·s, {:.3} J",
            crash.impulse_n_s, crash.energy_j
        ),
    }
}

/// `count` columns of an autopilot's outputs.
fn outputs(name: &str, count: usize) -> Vec<Column> {
    (0..count)
        .map(|index| Column::number(&format!("{name}_{index}"), "1"))
        .collect()
}

/// True if an autopilot moved a control surface, which a multirotor does not have.
fn steered(log: &RunLog) -> bool {
    log.inputs.iter().any(|input| match input.command {
        LoggedCommand::Autopilot { surfaces, .. } => surfaces.iter().any(|own| own.abs() > 0.0),
        _ => false,
    })
}

/// A topic for each mode that a pilot can fly in, and two for an autopilot, without rows.
fn command_tables() -> [Table; 7] {
    let rates = ["roll_rate", "pitch_rate", "yaw_rate"].map(|name| Column::number(name, "rad/s"));
    let with = |last: Column| rates.iter().cloned().chain([last]).collect();
    let sticks = || {
        ["roll", "pitch", "yaw", "throttle"]
            .map(|name| Column::number(name, "1"))
            .to_vec()
    };
    let about = "What the pilot asked for; sticks are from -1 to 1";
    [
        Table::new(
            "/pilot/reference",
            about,
            with(Column::number("thrust", "N")),
        ),
        Table::new("/pilot/acro", about, with(Column::number("throttle", "1"))),
        Table::new("/pilot/angle", about, sticks()),
        Table::new("/pilot/altitude", about, sticks()),
        Table::new("/pilot/position", about, sticks()),
        Table::new(
            "/autopilot",
            "What an autopilot outside the engine asked of the ESCs, from 0 to 1",
            outputs("motor", ROTORS),
        ),
        Table::new(
            "/autopilot/surfaces",
            "What an autopilot outside the engine asked of the control surfaces, from -1 to 1",
            outputs("surface", MAX_SURFACES),
        ),
    ]
}

/// What a pilot or an autopilot gave the flight, by topic.
fn commands(log: &RunLog) -> Vec<Table> {
    let mut tables = command_tables();
    let [
        reference,
        acro,
        angle,
        altitude,
        position,
        autopilot,
        steering,
    ] = &mut tables;
    let steered = steered(log);
    for input in &log.inputs {
        let time_s = seconds(input.tick, log.physics_hz);
        match input.command {
            LoggedCommand::Reference {
                rate_rad_s: [x, y, z],
                thrust_n,
            } => reference.push(time_s, vec![x, y, z, thrust_n]),
            LoggedCommand::Acro {
                rates_rad_s: [x, y, z],
                throttle,
            } => acro.push(time_s, vec![x, y, z, throttle]),
            LoggedCommand::Angle(own) => angle.push(time_s, stick_row(own)),
            LoggedCommand::Altitude(own) => altitude.push(time_s, stick_row(own)),
            LoggedCommand::Position(own) => position.push(time_s, stick_row(own)),
            LoggedCommand::Autopilot { motors, surfaces } => {
                autopilot.push(time_s, motors.to_vec());
                if steered {
                    steering.push(time_s, surfaces.to_vec());
                }
            }
        }
    }
    tables.into()
}

fn stick_row(sticks: LoggedSticks) -> Vec<f64> {
    vec![sticks.roll, sticks.pitch, sticks.yaw, sticks.throttle]
}

/// The time of `tick`, s. Ticks fit in 32 bits: at 1 kHz they last 49 days.
fn seconds(tick: u64, physics_hz: u32) -> f64 {
    f64::from(u32::try_from(tick).unwrap_or(u32::MAX)) / f64::from(physics_hz)
}

/// What is taken from a run while it is flown again.
struct Watched {
    /// Ticks between rows of the vehicle.
    every: u32,
    /// Ticks until the next one.
    left: u32,
    vehicle: Table,
    setpoints: Table,
    sensors: Sensors,
}

/// Whether a channel is something the controller asks for.
fn asked(channel: &Channel) -> bool {
    channel.name.contains("setpoint")
}

/// The channels that the state log lacks.
fn others() -> impl Iterator<Item = Channel> {
    let state = CHANNELS.len();
    fields().skip(state).chain(TELEMETRY_FIELDS)
}

impl Watched {
    fn new(every: u32) -> Self {
        let columns = |wanted: bool| {
            others()
                .filter(|channel| asked(channel) == wanted)
                .map(|channel| Column::number(channel.name, channel.unit))
                .collect()
        };
        Self {
            every,
            left: 0,
            vehicle: Table::new(
                "/vehicle",
                "The rotors, the battery, the control surfaces and the forces of the air",
                columns(false),
            ),
            setpoints: Table::new(
                "/setpoints",
                "What the controller asks the aircraft to do",
                columns(true),
            ),
            sensors: Sensors::new(),
        }
    }

    /// Takes the flight as it is at a tick.
    fn look(&mut self, session: &AnySession) {
        let [time_s, ..] = session.snapshot();
        // The sensors read at the end of a step.
        if let Some(readings) = session.readings().filter(|_| time_s > 0.0) {
            self.sensors.look(time_s, readings);
        }
        if self.left > 0 {
            self.left -= 1;
            return;
        }
        self.left = self.every.saturating_sub(1);
        let state = CHANNELS.len();
        let values = session.snapshot().into_iter().skip(state);
        let row = others().zip(values.chain(session.telemetry()));
        let (setpoints, vehicle): (Vec<_>, Vec<_>) = row.partition(|(channel, _)| asked(channel));
        let numbers = |own: Vec<(Channel, f64)>| own.into_iter().map(|(_, value)| value).collect();
        self.vehicle.push(time_s, numbers(vehicle));
        // An autopilot of its own keeps what it asks for to itself.
        if setpoints.iter().any(|(_, value)| !value.is_nan()) {
            self.setpoints.push(time_s, numbers(setpoints));
        }
    }

    fn tables(self) -> Vec<Table> {
        let mut tables = vec![self.vehicle, self.setpoints];
        tables.extend(self.sensors.tables());
        tables
    }
}

/// What each sensor read, whenever it did.
struct Sensors {
    /// The readings that have been taken.
    samples: Samples,
    /// The fixes that have been taken, and whether the receiver had lost its way.
    fixes: (u64, bool),
    imu: Table,
    gnss: Table,
    barometer: Table,
    airspeed: Table,
    magnetometer: Table,
    rangefinder: Table,
}

/// The columns of a vector called `name`.
fn vector(name: &str, axes: [&str; 3], unit: &str) -> [Column; 3] {
    axes.map(|axis| Column::number(&format!("{name}_{axis}"), unit))
}

const BODY: [&str; 3] = ["x", "y", "z"];
const WORLD: [&str; 3] = ["north", "east", "down"];

impl Sensors {
    fn new() -> Self {
        let mut imu = vector("specific_force", BODY, "m/s²").to_vec();
        imu.push(Column::flag("accelerometer_saturated"));
        imu.extend(vector("rate", BODY, "rad/s"));
        imu.push(Column::flag("gyro_saturated"));
        let mut gnss = vec![
            Column::number("fix_time", "s"),
            Column::number("latitude", "deg"),
            Column::number("longitude", "deg"),
            Column::number("altitude", "m"),
        ];
        gnss.extend(vector("position", WORLD, "m"));
        gnss.extend(vector("velocity", WORLD, "m/s"));
        gnss.push(Column::flag("lost"));
        let number = |name, unit| vec![Column::number(name, unit)];
        Self {
            samples: Samples::default(),
            fixes: (0, false),
            imu: Table::new("/sensors/imu", "Accelerometer and gyro, body axes", imu),
            gnss: Table::new(
                "/sensors/gnss",
                "Fixes of the satellite navigation receiver, each for the moment fix_time",
                gnss,
            ),
            barometer: Table::new(
                "/sensors/barometer",
                "Air pressure",
                number("pressure", "Pa"),
            ),
            airspeed: Table::new(
                "/sensors/airspeed",
                "Pitot tube",
                vec![
                    Column::number("differential_pressure", "Pa"),
                    Column::number("indicated_airspeed", "m/s"),
                ],
            ),
            magnetometer: Table::new(
                "/sensors/magnetometer",
                "Magnetic field, body axes",
                vector("magnetic_field", BODY, "T").to_vec(),
            ),
            rangefinder: Table::new(
                "/sensors/rangefinder",
                "Distance below the aircraft; missing with nothing in range",
                number("distance", "m"),
            ),
        }
    }

    /// Takes what is new after the step that ended at `time_s`.
    fn look(&mut self, time_s: f64, readings: &Readings) {
        if let Some(gnss) = readings.gnss.filter(|own| own.fixes > 0) {
            let now = (gnss.fixes, gnss.lost);
            if now != self.fixes {
                self.gnss.push(time_s, gnss_row(&gnss));
            }
            self.fixes = now;
        }
        let (last, now) = (self.samples, readings.samples);
        if now.accelerometer > last.accelerometer || now.gyro > last.gyro {
            self.imu.push(time_s, imu_row(&readings.imu));
        }
        if now.barometer > last.barometer {
            let pressure_pa = readings.pressure_pa.unwrap_or(f64::NAN);
            self.barometer.push(time_s, vec![pressure_pa]);
        }
        if now.airspeed > last.airspeed {
            let own = readings.airspeed.unwrap_or_default();
            let row = vec![own.differential_pa, own.indicated_m_s];
            self.airspeed.push(time_s, row);
        }
        if now.magnetometer > last.magnetometer {
            let field_t = readings.magnetic_t.unwrap_or_default();
            self.magnetometer.push(time_s, row_of(field_t));
        }
        if now.rangefinder > last.rangefinder {
            let range_m = readings.range_m.unwrap_or(f64::NAN);
            self.rangefinder.push(time_s, vec![range_m]);
        }
        self.samples = now;
    }

    fn tables(self) -> [Table; 6] {
        [
            self.imu,
            self.gnss,
            self.barometer,
            self.airspeed,
            self.magnetometer,
            self.rangefinder,
        ]
    }
}

fn row_of<F: Frame>(vector: Vec3<F>) -> Vec<f64> {
    vector.to_array().to_vec()
}

fn flag(so: bool) -> f64 {
    if so { 1.0 } else { 0.0 }
}

fn imu_row(imu: &ImuReading) -> Vec<f64> {
    let mut row = Vec::new();
    for triad in [&imu.accelerometer, &imu.gyro] {
        row.extend(triad.value.to_array());
        row.push(flag(triad.saturated));
    }
    row
}

fn gnss_row(gnss: &GnssReading) -> Vec<f64> {
    let place = gnss.fix.place;
    let mut row = vec![
        gnss.fix.time_s,
        place.latitude_rad.to_degrees(),
        place.longitude_rad.to_degrees(),
        place.altitude_m,
    ];
    row.extend(gnss.fix.position_m.to_array());
    row.extend(gnss.fix.velocity_m_s.to_array());
    row.push(flag(gnss.lost));
    row
}
