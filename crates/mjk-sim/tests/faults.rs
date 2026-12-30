//! Parts that fail in flight ([#76](https://github.com/MatthewK84/MJKPhysics/issues/76)): that each
//! fault takes what it says at its tick and nothing before it, and the `[[events]]` that ask for it.

use core::f64::consts::TAU;

use mjk_sim::config::{Action, Airframe, Fault, load_airframe, load_scenario};
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::run_log::{RecordScenarioError, ScenarioSource, record_scenario, replay_run};
use mjk_sim::scenario::FlyError;
use mjk_sim::snapshot::fields;
use mjk_sim::telemetry::TELEMETRY_FIELDS;

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");

/// The X500 in hover for four seconds.
const HOVER: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"hover\"\n\
    airframe = \"x500.toml\"\n\
    rotor_model = \"coefficients\"\n\
    duration_s = 4.0\n\
    start_m = [0.0, 0.0, -50.0]\n\
    cruise_m_s = 2.0\n\
    sensors = true\n\
    mission = []\n";

type Failure = Box<dyn std::error::Error>;

/// The X500 with propellers in perfect balance.
fn balanced() -> Result<Airframe, Failure> {
    let mut airframe = load_airframe("x500.toml", X500)?.airframe;
    for propeller in airframe.propellers.values_mut() {
        propeller.imbalance_kg_m = None;
    }
    Ok(airframe)
}

/// The hover with `event`, after `ticks`.
fn hover(event: &str, ticks: u32) -> Result<AnySession, Failure> {
    let text = format!("{HOVER}{}", events(&[event]));
    let flyable = Flyable::load("flight.toml", &text)?;
    let started = AnySession::new(&flyable, &balanced()?);
    let mut session = started.map_err(|error| error.to_string())?;
    step(&mut session, ticks)?;
    Ok(session)
}

fn events(each: &[&str]) -> String {
    let filled = each.iter().filter(|event| !event.is_empty());
    let tables = filled.map(|event| ["[[events]]\n", event, "\n"].concat());
    tables.collect()
}

fn step(session: &mut AnySession, ticks: u32) -> Result<(), Failure> {
    let flown = session.step(ticks).map_err(|error| error.to_string())?;
    assert_eq!(flown, ticks);
    Ok(())
}

/// The value called `name` in the state or on the instruments.
fn value(session: &AnySession, name: &str) -> Result<f64, Failure> {
    let state = session.snapshot();
    let told = session.telemetry();
    let own = fields().map(|channel| channel.name).zip(state);
    let others = TELEMETRY_FIELDS.iter().map(|channel| channel.name);
    let mut all = own.chain(others.zip(told));
    let found = all.find(|(channel, _)| *channel == name);
    Ok(found.ok_or_else(|| name.to_owned())?.1)
}

/// The four rotors' values called `name`.
fn each(session: &AnySession, name: &str) -> Result<Vec<f64>, Failure> {
    let rotors = 0..4;
    rotors
        .map(|rotor| value(session, &format!("{name}_{rotor}")))
        .collect()
}

fn near(found: f64, expected: f64, within: f64) {
    assert!(
        (found - expected).abs() <= within,
        "{found} is not within {within:e} of {expected}"
    );
}

#[test]
fn a_failed_motor_turns_freely_until_its_propeller_stops_it() -> Result<(), Failure> {
    let event = "motor_failure = { time_s = 0.5, rotor = 2 }";
    let whole = hover("", 500)?;
    let mut failing = hover(event, 500)?;
    // Nothing has changed yet, but that an event has been applied.
    let bits = |session: &AnySession| session.snapshot().map(f64::to_bits);
    assert_eq!(bits(&whole), bits(&failing));
    assert_ne!(whole.state_hash(), failing.state_hash());
    let mut before = each(&failing, "rotor_speed")?;
    for _ in 0..100 {
        step(&mut failing, 1)?;
        let now = each(&failing, "rotor_speed")?;
        assert!(now[2] < before[2], "{now:?} after {before:?}");
        near(value(&failing, "rotor_current_2")?, 0.0, 0.0);
        assert!(value(&failing, "rotor_current_1")? > 0.0);
        before = now;
    }
    step(&mut failing, 1400)?;
    let start = value(&whole, "rotor_speed_2")?;
    assert!(value(&failing, "rotor_speed_2")? < 0.25 * start);
    Ok(())
}

#[test]
fn a_damaged_propeller_keeps_the_share_of_its_loads() -> Result<(), Failure> {
    let whole = hover("", 500)?;
    let event = "propeller_damage = { time_s = 0.5, rotor = 1, remaining = 0.75 }";
    let mut damaged = hover(event, 500)?;
    let before = each(&whole, "rotor_thrust")?;
    let after = each(&damaged, "rotor_thrust")?;
    for (rotor, (full, left)) in before.iter().zip(&after).enumerate() {
        let share = if rotor == 1 { 0.75 } else { 1.0 };
        near(*left, full * share, 1e-12);
    }
    // The other three can make up for that: the X500 levels off and climbs back.
    step(&mut damaged, 3500)?;
    near(value(&damaged, "down")?, -50.0, 0.3);
    near(value(&damaged, "roll")?, 0.0, 0.02);
    // The damaged one has to turn faster for its share of the weight.
    let speeds = each(&damaged, "rotor_speed")?;
    assert!(speeds[1] > 1.1 * speeds[0], "{speeds:?}");
    Ok(())
}

#[test]
fn damage_adds_up_and_outlives_what_a_crash_leaves() -> Result<(), Failure> {
    let half = "propeller_damage = { time_s = 0.1, rotor = 0, remaining = 0.5 }";
    let again = "propeller_damage = { time_s = 0.1, rotor = 0, remaining = 0.4 }";
    let wall = "[[obstacles]]\n\
        building = { name = \"wall\", foot_m = [0.0, 30.0, 0.0], size_m = [9.0, 1.0, 9.0] }\n";
    let text = format!("{HOVER}{wall}{}", events(&[half, again]));
    let flyable = Flyable::load("flight.toml", &text)?;
    let started = AnySession::new(&flyable, &balanced()?);
    let mut damaged = started.map_err(|error| error.to_string())?;
    step(&mut damaged, 100)?;
    let whole = value(&hover("", 100)?, "rotor_thrust_0")?;
    near(value(&damaged, "rotor_thrust_0")?, 0.2 * whole, 1e-9);
    // The crash model tells the rotors what it has left them after every step.
    step(&mut damaged, 1)?;
    near(
        value(&damaged, "rotor_thrust_0")?,
        0.2 * whole,
        0.02 * whole,
    );
    Ok(())
}

#[test]
fn a_motor_without_its_propeller_races() -> Result<(), Failure> {
    let event = "propeller_damage = { time_s = 0.5, rotor = 3, remaining = 0.0 }";
    let mut lost = hover(event, 500)?;
    near(value(&lost, "rotor_thrust_3")?, 0.0, 0.0);
    let before = value(&lost, "rotor_speed_3")?;
    step(&mut lost, 60)?;
    assert!(value(&lost, "rotor_speed_3")? > 1.15 * before);
    near(value(&lost, "rotor_thrust_3")?, 0.0, 0.0);
    Ok(())
}

/// In steady hover a motor's torque is its propeller's and its friction. Without the motor both brake the
/// rotor, and without the propeller only the propeller's share is over: friction tells the two apart.
#[test]
fn friction_is_what_a_free_motor_and_a_free_propeller_differ_by() -> Result<(), Failure> {
    let failed = "motor_failure = { time_s = 0.5, rotor = 0 }";
    let lost = "propeller_damage = { time_s = 0.5, rotor = 0, remaining = 0.0 }";
    let mut changes = [0.0; 2];
    for (change, event) in changes.iter_mut().zip([failed, lost]) {
        let mut session = hover(event, 500)?;
        let before = value(&session, "rotor_speed_0")?;
        step(&mut session, 1)?;
        *change = value(&session, "rotor_speed_0")? - before;
    }
    // Eq. (MOT-3): 0.8 A at 920 rpm/V, on 775 g·cm².
    let friction_n_m = 0.8 / (920.0 * TAU / 60.0);
    let [slowed, raced] = changes;
    assert!(slowed < -0.5 && raced > 0.5, "{changes:?}");
    near(-(slowed + raced), friction_n_m / 775e-7 * 0.001, 0.005);
    Ok(())
}

/// How far the accelerometer's readings along the body's axis x swing in the ticks after `session`.
fn swing(session: &mut AnySession, ticks: u32) -> Result<f64, Failure> {
    let mut sum = 0.0;
    for _ in 0..ticks {
        step(session, 1)?;
        let imu = session.readings().ok_or("the sensors run")?.imu;
        sum += imu.accelerometer.value.x * imu.accelerometer.value.x;
    }
    Ok((2.0 * sum / f64::from(ticks)).sqrt())
}

#[test]
fn a_propeller_out_of_balance_shakes_the_accelerometer() -> Result<(), Failure> {
    let event = "propeller_damage = \
        { time_s = 0.5, rotor = 0, remaining = 1.0, imbalance_g_mm = 50.0 }";
    let mut shaken = hover(event, 499)?;
    let speed = value(&shaken, "rotor_speed_0")?;
    let still = swing(&mut hover("", 499)?, 1000)?;
    let airframe = balanced()?;
    // Eq. (IMU-14): m·r·ω² over the aircraft's mass, through the filter of the accelerometer.
    let force_n = 50e-6 * speed * speed;
    let sensors = airframe.sensors.ok_or("the X500 has sensors")?;
    let corner = sensors.imu.accelerometer.bandwidth_hz;
    let pull = force_n / airframe.mass.mass_kg();
    let found = swing(&mut shaken, 1000)?;
    assert!(still < 0.1 * pull, "{still} without");
    let hz = speed / TAU;
    assert!(
        found < 1.1 * pull,
        "{found} of {pull} at {hz} Hz, {corner} Hz"
    );
    assert!(
        found > 0.6 * pull,
        "{found} of {pull} at {hz} Hz, {corner} Hz"
    );
    Ok(())
}

#[test]
fn an_esc_that_loses_its_motor_drives_it_again_after_its_time() -> Result<(), Failure> {
    let event = "esc_desync = { time_s = 0.5, rotor = 0, duration_s = 0.05 }";
    let mut session = hover(event, 500)?;
    for tick in 0..50 {
        let before = value(&session, "rotor_speed_0")?;
        step(&mut session, 1)?;
        let now = value(&session, "rotor_speed_0")?;
        assert!(now < before, "driven {tick} ms after");
    }
    let lowest = value(&session, "rotor_speed_0")?;
    step(&mut session, 1)?;
    assert!(value(&session, "rotor_speed_0")? > lowest);
    // The X500 catches itself.
    step(&mut session, 3449)?;
    near(value(&session, "down")?, -50.0, 0.3);
    near(value(&session, "roll")?, 0.0, 0.02);
    Ok(())
}

#[test]
fn a_motor_that_failed_stays_so_after_its_esc_recovers() -> Result<(), Failure> {
    let failed = "motor_failure = { time_s = 0.1, rotor = 0 }";
    let desync = "esc_desync = { time_s = 0.2, rotor = 0, duration_s = 0.01 }";
    let text = format!("{HOVER}{}", events(&[failed, desync]));
    let flyable = Flyable::load("flight.toml", &text)?;
    let started = AnySession::new(&flyable, &balanced()?);
    let mut session = started.map_err(|error| error.to_string())?;
    step(&mut session, 220)?;
    let before = value(&session, "rotor_speed_0")?;
    step(&mut session, 20)?;
    assert!(value(&session, "rotor_speed_0")? < before);
    Ok(())
}

#[test]
fn a_failed_cell_takes_its_voltage() -> Result<(), Failure> {
    let whole = hover("", 100)?;
    let failed = hover("cell_failure = { time_s = 0.1, cells = 1 }", 100)?;
    let (full, left) = (
        value(&whole, "bus_voltage")?,
        value(&failed, "bus_voltage")?,
    );
    // The motors turn too fast for three cells: their ESCs brake them at first, which charges the rest.
    assert!(value(&failed, "battery_current")? < 0.0);
    assert!(
        left > 0.75 * full && left < 0.75 * 4.2 * 4.0,
        "{left} of {full}"
    );
    // With all of them gone nothing drives the motors.
    let mut dead = hover("cell_failure = { time_s = 0.1, cells = 4 }", 100)?;
    near(value(&dead, "bus_voltage")?, 0.0, 0.0);
    let before = each(&dead, "rotor_speed")?;
    step(&mut dead, 10)?;
    let after = each(&dead, "rotor_speed")?;
    assert!(before.iter().zip(&after).all(|(old, new)| new < old));
    Ok(())
}

/// Check that `event` reads as `expected`, and that people are told of it as `told`.
fn reads_as((event, expected, told): (&str, Fault, &str)) -> Result<(), Failure> {
    let text = format!("{HOVER}{}", events(&[event]));
    let scenario = load_scenario("flight.toml", &text)?;
    let found = scenario.events.first().ok_or("an event")?;
    assert_eq!((found.tick, found.action), (1000, Action::Fail(expected)));
    assert_eq!(found.action.to_string(), told);
    Ok(())
}

#[test]
fn events_read_as_the_faults_they_describe() -> Result<(), Failure> {
    let cases = [
        (
            "motor_failure = { time_s = 1.0, rotor = 2 }",
            Fault::Motor { rotor: 2 },
            "the motor of rotor 2 fails",
        ),
        (
            "esc_desync = { time_s = 1.0, rotor = 3, duration_s = 0.0015 }",
            Fault::Esc { rotor: 3, ticks: 2 },
            "the ESC of rotor 3 loses its motor for 2 ms",
        ),
        (
            "cell_failure = { time_s = 1.0, cells = 2 }",
            Fault::Cells { failed: 2 },
            "2 of the battery's cells fail",
        ),
    ];
    cases.into_iter().try_for_each(reads_as)
}

#[test]
fn a_damaged_propeller_reads_as_what_is_left_of_it() -> Result<(), Failure> {
    let cases = [
        (
            "propeller_damage = { time_s = 1.0, rotor = 1, remaining = 0.5, imbalance_g_mm = 20.0 }",
            Fault::Propeller {
                rotor: 1,
                remaining: 0.5,
                imbalance_kg_m: Some(20.0 * 1e-6),
            },
            "the propeller of rotor 1 is damaged and keeps 0.5 of its thrust",
        ),
        (
            "propeller_damage = { time_s = 1.0, rotor = 1, remaining = 1.0 }",
            Fault::Propeller {
                rotor: 1,
                remaining: 1.0,
                imbalance_kg_m: None,
            },
            "the propeller of rotor 1 is damaged and keeps 1 of its thrust",
        ),
        // Nothing is left to be out of balance.
        (
            "propeller_damage = { time_s = 1.0, rotor = 0, remaining = 0.0, imbalance_g_mm = 20.0 }",
            Fault::Propeller {
                rotor: 0,
                remaining: 0.0,
                imbalance_kg_m: Some(0.0),
            },
            "rotor 0 loses its propeller",
        ),
    ];
    cases.into_iter().try_for_each(reads_as)
}

#[test]
fn unusable_faults_are_refused_at_their_field() {
    let cases = [
        (
            "motor_failure = { time_s = 5.0, rotor = 0 }",
            "events[0].motor_failure.time_s",
        ),
        (
            "propeller_damage = { time_s = 1.0, rotor = 0, remaining = 1.1 }",
            "events[0].propeller_damage.remaining: must be from 0 to 1; found 1.1",
        ),
        (
            "propeller_damage = { time_s = 1.0, rotor = 0, remaining = -0.1 }",
            "events[0].propeller_damage.remaining",
        ),
        (
            "propeller_damage = { time_s = 1.0, rotor = 0, remaining = 1.0, imbalance_g_mm = nan }",
            "events[0].propeller_damage.imbalance_g_mm: must be from 0 to 10000; found NaN",
        ),
        (
            "esc_desync = { time_s = 1.0, rotor = 0, duration_s = 0.0 }",
            "events[0].esc_desync.duration_s: must be positive; found 0",
        ),
        (
            "esc_desync = { time_s = 1.0, rotor = 0, duration_s = -1.0 }",
            "events[0].esc_desync.duration_s: must be positive; found -1",
        ),
        (
            "cell_failure = { time_s = 6.0, cells = 1 }",
            "events[0].cell_failure.time_s",
        ),
    ];
    for (event, expected) in cases {
        let text = format!("{HOVER}{}", events(&[event]));
        let error = load_scenario("flight.toml", &text).expect_err(event);
        let error = error.to_string();
        assert!(error.contains(expected), "{error} for {event}");
    }
}

fn source(event: &str) -> ScenarioSource {
    ScenarioSource {
        scenario_file: "flight.toml".to_owned(),
        scenario_text: format!("{HOVER}{}", events(&[event])),
        airframe_file: "x500.toml".to_owned(),
        airframe_text: X500.to_owned(),
        design_text: None,
        terrain: None,
    }
}

#[test]
fn a_part_the_aircraft_does_not_have_cannot_fail() {
    let cases = [
        (
            "motor_failure = { time_s = 1.0, rotor = 4 }",
            "there is no rotor 4: the airframe has 4, counted from 0",
        ),
        (
            "propeller_damage = { time_s = 1.0, rotor = 9, remaining = 0.0 }",
            "there is no rotor 9: the airframe has 4, counted from 0",
        ),
        (
            "esc_desync = { time_s = 1.0, rotor = 4, duration_s = 0.1 }",
            "there is no rotor 4: the airframe has 4, counted from 0",
        ),
        (
            "cell_failure = { time_s = 1.0, cells = 5 }",
            "5 cells cannot fail in a battery of 4",
        ),
    ];
    for (event, expected) in cases {
        let error = record_scenario(&source(event), None).expect_err(event);
        assert!(
            matches!(&error, RecordScenarioError::Fly(FlyError::Fault(own)) if own.to_string() == expected),
            "{error}"
        );
    }
}

#[test]
fn a_recorded_fault_is_listed_and_replays_bit_for_bit() -> Result<(), Failure> {
    let source = source("motor_failure = { time_s = 0.3, rotor = 1 }");
    let record = record_scenario(&source, None).map_err(|error| error.to_string())?;
    let told: Vec<(f64, String)> = record
        .events
        .iter()
        .map(|event| (event.time_s, event.action.to_string()))
        .collect();
    assert_eq!(told, [(0.3, "the motor of rotor 1 fails".to_owned())]);
    // An event that the run did not reach did not happen.
    assert_eq!(source.events(299)?, []);
    assert_eq!(source.events(300)?.len(), 1);
    let replayed = replay_run("run.json", &record.log).map_err(|error| error.to_string())?;
    assert_eq!(replayed.divergence, None);
    Ok(())
}
