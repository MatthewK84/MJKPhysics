//! Loads on ropes under multirotors ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)): they
//! hang, swing, come to rest and are set down, and the controller damps their swing if asked to.

use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_env::G0_M_S2;
use mjk_math::{Body, Quat, Rotation, UnitQuat, Vec3, World};
use mjk_sim::config::{Airframe, load_airframe, load_scenario};
use mjk_sim::flight::slung::LOAD_CHANNELS;
use mjk_sim::log::ColumnLog;
use mjk_sim::run_log::{ScenarioSource, record_scenario};
use mjk_sim::scenario::{Flown, Session, fly};

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const GEOMETRIC: &str = "[controller]\nkind = \"geometric-se3\"\n";
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const SLUNG: &str = include_str!("../../../scenarios/x500-slung-load.toml");
const GROUND: &str = "[ground]\nfriction = 0.6\n";

type Failure = Box<dyn std::error::Error>;

fn airframe(text: &str) -> Result<Airframe, Failure> {
    Ok(load_airframe("airframe.toml", text)?.airframe)
}

/// A mission of `steps` from 5 m up for `duration_s`, with `rest`.
fn scenario(duration_s: f64, steps: &str, rest: &str) -> String {
    format!(
        "schema_version = 1\n\
         kind = \"scenario\"\n\
         name = \"slung\"\n\
         airframe = \"quad.toml\"\n\
         rotor_model = \"coefficients\"\n\
         duration_s = {duration_s:?}\n\
         start_m = [0.0, 0.0, -5.0]\n\
         cruise_m_s = 1.0\n\
         {steps}\n\
         {rest}"
    )
}

const HOLD: &str = "[[mission]]\nhold = { duration_s = 1.0 }\n";
/// Moves the vehicle off, which starts the load swinging.
const PUSH: &str = "[[events]]\npush = { time_s = 1.0, velocity_m_s = [1.0, 0.0, 0.0] }\n";

fn payload(rest: &str) -> String {
    format!("[payload]\nmass_kg = 0.3\nrope_m = 1.5\n{rest}")
}

fn flown(airframe_text: &str, text: &str) -> Result<Flown, Failure> {
    Ok(fly(
        &load_scenario("slung.toml", text)?,
        &airframe(airframe_text)?,
    )?)
}

/// The column of the load's log called `name`.
fn column<'a>(flown: &'a Flown, name: &str) -> Result<&'a [f64], Failure> {
    let log: &ColumnLog = flown.load.as_ref().ok_or("a load")?;
    let index = LOAD_CHANNELS.iter().position(|own| own.name == name);
    Ok(index.and_then(|own| log.column(own)).ok_or("a column")?)
}

fn largest(values: &[f64]) -> f64 {
    values
        .iter()
        .copied()
        .fold(0.0, |most, own| most.max(own.abs()))
}

fn refusal(text: &str) -> String {
    load_scenario("slung.toml", text)
        .err()
        .map_or_else(String::new, |error| error.to_string())
}

/// A vehicle in still air starts in trim with its load, a point or a box, and both stay where they
/// are; the rope carries the weight.
#[test]
fn a_load_hangs_still() -> Result<(), Failure> {
    for (rest, hangs_m) in [("", 1.5), ("size_m = [0.2, 0.3, 0.1]\n", 1.55)] {
        let flown = flown(EXAMPLE, &scenario(3.0, HOLD, &payload(rest)))?;
        assert!(largest(column(&flown, "swing")?) < 1e-6);
        for tension in column(&flown, "tension")? {
            assert!((tension - 0.3 * G0_M_S2).abs() < 1e-3, "{tension}");
        }
        for down in column(&flown, "down")? {
            assert!((down + 5.0 - hangs_m).abs() < 1e-4, "{down}");
        }
        assert_eq!(column(&flown, "time")?.len(), 301);
        assert!(
            column(&flown, "attitude_w")?
                .iter()
                .all(|own| (own - 1.0).abs() < 1e-9)
        );
        assert_eq!(flown.contacts.as_ref().map(ColumnLog::rows), Some(0));
    }
    Ok(())
}

/// A rope tied ahead of the center of mass pulls the nose down, which the controller holds up.
#[test]
fn a_hook_ahead_is_held() -> Result<(), Failure> {
    let hooked = payload("hook_m = [0.05, 0.0, 0.02]\n");
    let flown = flown(EXAMPLE, &scenario(12.0, HOLD, &hooked))?;
    let cg_m = airframe(EXAMPLE)?.mass.cg_m();
    let last = |name: &str| Ok::<_, Failure>(*column(&flown, name)?.last().ok_or("a row")?);
    assert!(
        (last("north")? - (0.05 - cg_m.x)).abs() < 5e-3,
        "{}",
        last("north")?
    );
    assert!(
        (last("down")? + 5.0 - 1.5 - (0.02 - cg_m.z)).abs() < 5e-3,
        "{}",
        last("down")?
    );
    assert!(last("swing")? < 0.1);
    Ok(())
}

/// The swing that a push leaves dies out several times faster under either controller with its
/// damping than without.
#[test]
fn damping_ends_the_swing() -> Result<(), Failure> {
    let bare = EXAMPLE.split("[controller]").next().ok_or("an airframe")?;
    let geometric = format!("{bare}\n{GEOMETRIC}");
    for text in [EXAMPLE, geometric.as_str()] {
        let swings = |ratio: f64| {
            let rest = format!("{PUSH}{}", payload(&format!("swing_damping = {ratio:?}\n")));
            let flown = flown(text, &scenario(12.0, HOLD, &rest))?;
            let swing = column(&flown, "swing")?;
            let late = swing.get(800..).ok_or("late rows")?;
            Ok::<_, Failure>([largest(swing), largest(late)])
        };
        let ([first, left], [damped_first, damped_left]) = (swings(0.0)?, swings(0.3)?);
        assert!(first > 5.0 && damped_first > 5.0, "{first} {damped_first}");
        assert!(damped_left < 0.2 * left, "{damped_left} {left}");
        assert!(damped_left < 0.03 * damped_first, "{damped_left}");
    }
    Ok(())
}

/// A box lowered to the ground stands there on a slack rope, and the vehicle, lighter by it, stays
/// where it was sent.
#[test]
fn a_load_is_set_down() -> Result<(), Failure> {
    let steps = "[[mission]]\nwaypoint = { position_m = [0.0, 0.0, -1.2], stop = true }\n\
                 [[mission]]\nhold = { duration_s = 4.0 }\n";
    let boxed = payload("size_m = [0.2, 0.3, 0.1]\n");
    let flown = flown(EXAMPLE, &scenario(16.0, steps, &format!("{GROUND}{boxed}")))?;
    let last = |name: &str| Ok::<_, Failure>(*column(&flown, name)?.last().ok_or("a row")?);
    assert!((last("down")? + 0.05).abs() < 1e-3, "{}", last("down")?);
    assert!(last("tension")?.abs() < f64::MIN_POSITIVE);
    let down = flown.log.column(3).and_then(<[f64]>::last).ok_or("a row")?;
    assert!((down + 1.2).abs() < 0.02, "{down}");
    assert!(flown.contacts.as_ref().is_some_and(|log| log.rows() > 0));
    Ok(())
}

/// A load that stands on the ground is not the vehicle: the motors carry the vehicle down until it
/// is there itself.
#[test]
fn a_load_on_the_ground_is_no_landing() -> Result<(), Failure> {
    let steps = "[[mission]]\nland = {}\n";
    let boxed = payload("size_m = [0.2, 0.3, 0.1]\n");
    let flown = flown(EXAMPLE, &scenario(20.0, steps, &format!("{GROUND}{boxed}")))?;
    let load = column(&flown, "down")?;
    let vehicle = flown.log.column(3).ok_or("the vehicle's height")?;
    let set_down = load.iter().position(|down| *down > -0.051).ok_or("down")?;
    let above_m = -*vehicle.get(set_down).ok_or("a row")?;
    assert!((1.5..1.7).contains(&above_m), "{above_m}");
    let after_1_s = -*vehicle.get(set_down + 100).ok_or("a row")?;
    assert!((0.6..1.0).contains(&after_1_s), "{after_1_s}");
    let rests_m = -*vehicle.last().ok_or("a row")?;
    assert!((0.2..0.25).contains(&rests_m), "{rests_m}");
    Ok(())
}

fn piloted(text: &str) -> Result<Session, Failure> {
    let mut own = Session::new(&load_scenario("slung.toml", text)?, &airframe(EXAMPLE)?)?;
    own.command(PilotCommand::Position(Sticks {
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        throttle: -1.0,
    }))?;
    own.step(20_000)?;
    Ok(own)
}

/// Without ground a pilot's flight ends at height 0, with a load as without. Over ground it goes on
/// below, down to where the ground is.
#[test]
fn a_pilot_with_a_load_comes_down() -> Result<(), Failure> {
    let bare = scenario(20.0, HOLD, &payload(""));
    let down = piloted(&bare)?.touchdown().ok_or("came down")?;
    assert!(down.tick < 20_000 && down.speed_m_s > 0.1, "{down:?}");
    let downhill = "slope_deg = 10.0\nuphill_deg = 180.0\n";
    let boxed = payload("size_m = [0.2, 0.3, 0.1]\n");
    let far = scenario(20.0, HOLD, &format!("{GROUND}{downhill}{boxed}"))
        .replace("[0.0, 0.0, -5.0]", "[10.0, 0.0, -5.0]");
    let own = piloted(&far)?;
    assert_eq!(own.touchdown(), None);
    let [_, _, _, height_down_m, ..] = own.snapshot();
    assert!(height_down_m > 1.0, "{height_down_m}");
    Ok(())
}

/// The swing in the log is the angle between the vertical and the line from the vehicle to the
/// middle of the box's top.
#[test]
fn the_swing_is_the_ropes() -> Result<(), Failure> {
    let rest = format!("{PUSH}{}", payload("size_m = [0.1, 0.1, 0.8]\n"));
    let flown = flown(EXAMPLE, &scenario(6.0, HOLD, &rest))?;
    let load = flown.load.as_ref().ok_or("a load")?;
    let rows: Vec<&[f64]> = (0..LOAD_CHANNELS.len())
        .filter_map(|own| load.column(own))
        .collect();
    let vehicle: Vec<&[f64]> = (1..4).filter_map(|own| flown.log.column(own)).collect();
    let mut farthest_deg = 0.0_f64;
    for row in 0..load.rows() {
        let at = |own: usize| rows[own][row];
        let hook_m = Vec3::<World>::new(vehicle[0][row], vehicle[1][row], vehicle[2][row]);
        let q_wb = UnitQuat::new(Quat::new(at(4), at(5), at(6), at(7))).ok_or("turned")?;
        let top = Rotation::<World, Body>::from_unit_quat(q_wb).rotate(Vec3::new(0.0, 0.0, -0.4));
        let rope = Vec3::new(at(1), at(2), at(3)) + top - hook_m;
        let swing_deg = libm::atan2(libm::hypot(rope.x, rope.y), rope.z).to_degrees();
        assert!((swing_deg - at(8)).abs() < 1e-9, "{row}: {swing_deg}");
        farthest_deg = farthest_deg.max(swing_deg);
    }
    assert!(farthest_deg > 5.0, "{farthest_deg}");
    Ok(())
}

/// Where the load is, is part of the state's fingerprint.
#[test]
fn a_load_is_in_the_fingerprint() -> Result<(), Failure> {
    let hash = |table: &str| {
        let text = scenario(3.0, HOLD, table);
        let session = Session::new(&load_scenario("slung.toml", &text)?, &airframe(EXAMPLE)?)?;
        Ok::<_, Failure>(session.state_hash())
    };
    let longer = payload("").replace("1.5", "1.6");
    assert_eq!(hash(&payload(""))?, hash(&payload(""))?);
    assert_ne!(hash(&payload(""))?, hash(&longer)?);
    Ok(())
}

/// What the scenario shows, and that its run log has the load in it and flies again to the same end.
#[test]
fn the_example_scenario_shows_what_it_says() -> Result<(), Failure> {
    let source = ScenarioSource {
        scenario_file: "x500-slung-load.toml".to_owned(),
        scenario_text: SLUNG.to_owned(),
        airframe_file: "holybro-x500-v2.toml".to_owned(),
        airframe_text: X500.to_owned(),
        design_text: None,
        terrain: None,
    };
    let record = record_scenario(&source, None).map_err(|error| error.to_string())?;
    for verdict in &record.verdicts {
        assert!(verdict.passed(), "{verdict}");
    }
    let shown: Vec<String> = record.verdicts.iter().map(ToString::to_string).collect();
    assert!(
        shown
            .first()
            .is_some_and(|own| own.starts_with("swing within 12° from 0 s"))
    );
    let names: Vec<&str> = record
        .log
        .load
        .iter()
        .map(|own| own.name.as_str())
        .collect();
    assert_eq!(names, LOAD_CHANNELS.map(|own| own.name));
    let again = record_scenario(&source, None).map_err(|error| error.to_string())?;
    assert_eq!(again.log.final_hash, record.log.final_hash);
    Ok(())
}

/// The fields a load refuses, each named.
#[test]
fn what_a_payload_refuses() {
    let own = |mass: &str, rope: &str, rest: &str| {
        let table = format!("[payload]\nmass_kg = {mass}\nrope_m = {rope}\n{rest}");
        refusal(&scenario(3.0, HOLD, &table))
    };
    let cases = [
        (own("0.0", "1.0", ""), "payload.mass_kg"),
        (own("inf", "1.0", ""), "payload.mass_kg"),
        (own("1.0", "-1.0", ""), "payload.rope_m"),
        (
            own("1.0", "1.0", "swing_damping = 1.1"),
            "payload.swing_damping",
        ),
        (
            own("1.0", "1.0", "hook_m = [nan, 0.0, 0.0]"),
            "payload.hook_m",
        ),
        (
            own("1.0", "1.0", "size_m = [0.1, 0.0, 0.1]"),
            "payload.size_m",
        ),
        (own("1.0", "1.0", GROUND), "payload.size_m"),
        (
            own(
                "1.0",
                "4.85",
                &format!("size_m = [0.1, 0.1, 0.16]\n{GROUND}"),
            ),
            "payload.rope_m",
        ),
        (
            own(
                "1.0",
                "4.8",
                &format!("size_m = [0.1, 0.1, 0.1]\nhook_m = [0.0, 0.0, 0.11]\n{GROUND}"),
            ),
            "payload.rope_m",
        ),
    ];
    for (message, field) in cases {
        assert!(message.contains(field), "{field}: {message}");
    }
    let clear = format!("size_m = [0.1, 0.1, 0.14]\n{GROUND}");
    assert_eq!(own("1.0", "4.85", &clear), "");
    assert_eq!(own("1.0", "1.0", "swing_damping = 1.0"), "");
}

/// Downhill the ground is farther below than height 0, and uphill nearer.
#[test]
fn a_load_has_to_clear_the_slope() {
    for (uphill_deg, field) in [(180.0, ""), (0.0, "payload.rope_m")] {
        let slope = format!(
            "[payload]\nmass_kg = 1.0\nrope_m = 4.9\nsize_m = [0.1, 0.1, 0.1]\n\
             {GROUND}slope_deg = 10.0\nuphill_deg = {uphill_deg:?}\n"
        );
        let text = scenario(3.0, HOLD, &slope).replace("[0.0, 0.0, -5.0]", "[5.0, 0.0, -5.0]");
        let message = refusal(&text);
        assert_eq!(message.is_empty(), field.is_empty(), "{message}");
        assert!(message.contains(field), "{message}");
    }
}

/// Only a load can be held to a swing, and only to one that makes sense.
#[test]
fn a_swing_needs_a_load() {
    let checks =
        "[[assertions]]\ntilt = { max_deg = 1.0 }\n[[assertions]]\nswing = { max_deg = 1.0 }\n";
    let message = refusal(&scenario(3.0, HOLD, checks));
    assert!(message.contains("assertions[1].swing"), "{message}");
    let loaded = format!("{checks}{}", payload(""));
    assert_eq!(refusal(&scenario(3.0, HOLD, &loaded)), "");
    let wide = loaded.replace("swing = { max_deg = 1.0 }", "swing = { max_deg = 181.0 }");
    assert!(refusal(&scenario(3.0, HOLD, &wide)).contains("assertions[1].swing.max_deg"));
}

/// A box's moments of inertia are those of a solid one.
#[test]
fn a_box_is_solid() -> Result<(), Failure> {
    let text = scenario(3.0, HOLD, &payload("size_m = [0.2, 0.3, 0.6]\n"));
    let payload = load_scenario("slung.toml", &text)?
        .payload
        .ok_or("a load")?;
    let moments = Vec3::<Body>::from_array(payload.props.inertia_kg_m2().diagonal());
    let solid = Vec3::new(0.45, 0.40, 0.13) * (0.3 / 12.0);
    assert!((moments - solid).norm() < 1e-15, "{moments:?}");
    assert!((payload.length_m() - 1.8).abs() < 1e-15);
    Ok(())
}
