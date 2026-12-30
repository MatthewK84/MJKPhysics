//! Whole flights that end in something ([#60](https://github.com/MatthewK84/MJKPhysics/issues/60)): the
//! example crash, what it leaves, the same again, uneven ground, and a fixed-wing aircraft at a wall.

use mjk_control::multirotor::PilotCommand;
use mjk_math::Vec3;
use mjk_sim::config::{Airframe, load_airframe, load_route, load_scenario};
use mjk_sim::flight::contacts::ContactsError;
use mjk_sim::flight::crash::{Crash, CrashKind};
use mjk_sim::route::fly_route;
use mjk_sim::run_log::{ScenarioSource, record_scenario};
use mjk_sim::scenario::{Flown, FlyError, Session, fly};

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const CRASH: &str = include_str!("../../../scenarios/x500-crash.toml");
const RECTANGLE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");

type Failure = Box<dyn std::error::Error>;

fn airframe(text: &str) -> Result<Airframe, Failure> {
    Ok(load_airframe("airframe.toml", text)?.airframe)
}

fn session(airframe_text: &str, text: &str) -> Result<Session, Failure> {
    let scenario = load_scenario("crash.toml", text)?;
    Ok(Session::new(&scenario, &airframe(airframe_text)?)?)
}

/// The crash of kind `kind` and part `part`.
fn find<'a>(flown: &'a Flown, kind: CrashKind, part: &str) -> Option<&'a Crash> {
    let mut all = flown.crashes.iter();
    all.find(|own| own.kind == kind && own.part == part)
}

/// What the example scenario says happens: the first thing is a strike on the lamp post, which breaks
/// that propeller, and the battery comes off on the ground.
#[test]
fn the_example_crash_ends_on_the_ground() -> Result<(), Failure> {
    let mut own = session(X500, CRASH)?;
    own.step(12_000)?;
    let flown = own.flown();
    let first = flown.crashes.first().ok_or("a crash")?;
    let named = (first.kind, first.part.as_str(), first.against.as_deref());
    let struck = "propeller 1 front right";
    assert_eq!(named, (CrashKind::Strike, struck, Some("lamp post")));
    let broken = find(&flown, CrashKind::Loss, struck).ok_or("a loss")?;
    assert!((0.0..0.02).contains(&(broken.time_s - first.time_s)));
    let freed = find(&flown, CrashKind::Loss, "battery").ok_or("a loss")?;
    let fell = find(&flown, CrashKind::Impact, "motor front left").ok_or("a blow")?;
    assert_eq!(fell.against.as_deref(), Some("the ground"));
    assert!((0.0..0.02).contains(&(freed.time_s - fell.time_s)));
    // No blow takes more than the aircraft has: 2 kg that fell 3 m from 4 m/s.
    let most_j = flown
        .crashes
        .iter()
        .map(|crash| crash.energy_j)
        .fold(0.0, f64::max);
    assert!((20.0..80.0).contains(&most_j), "{most_j}");
    Ok(())
}

/// What is left of the aircraft lies still on the ground.
#[test]
fn a_wreck_lies_still() -> Result<(), Failure> {
    let mut own = session(X500, CRASH)?;
    own.step(12_000)?;
    let [
        _,
        _,
        _,
        down,
        vn,
        ve,
        vd,
        _,
        _,
        _,
        _,
        p,
        q,
        r,
        one,
        two,
        three,
        four,
        ..,
    ] = own.snapshot();
    assert!((-0.4..0.0).contains(&down), "{down}");
    let fastest = [vn, ve, vd, p, q, r]
        .map(f64::abs)
        .into_iter()
        .fold(0.0, f64::max);
    assert!(fastest < 1e-2, "{fastest}");
    // Without a battery the motors stop.
    assert!(
        [one, two, three, four]
            .iter()
            .all(|speed| speed.abs() < 1.0)
    );
    Ok(())
}

/// The same crash comes out the same to the last bit, however it is stepped, and a run log keeps it.
#[test]
fn a_crash_is_the_same_again() -> Result<(), Failure> {
    let scenario = load_scenario("crash.toml", CRASH)?;
    let whole = fly(&scenario, &airframe(X500)?)?;
    let mut stepped = session(X500, CRASH)?;
    for ticks in (1..200).cycle().take(400) {
        stepped.step(ticks)?;
    }
    let again = stepped.flown();
    assert!(stepped.finished());
    assert_eq!(again.crashes, whole.crashes);
    assert_eq!(again.final_hash, whole.final_hash);
    assert_eq!(again.log, whole.log);
    let source = ScenarioSource {
        scenario_file: "x500-crash.toml".to_owned(),
        scenario_text: CRASH.to_owned(),
        airframe_file: "holybro-x500-v2.toml".to_owned(),
        airframe_text: X500.to_owned(),
        design_text: None,
        terrain: None,
    };
    let record = record_scenario(&source, None).map_err(|error| error.to_string())?;
    assert_eq!(record.crashes, whole.crashes);
    let kept = &record.log.crashes;
    assert_eq!(kept.len(), whole.crashes.len());
    for (logged, own) in kept.iter().zip(&whole.crashes) {
        assert_eq!(
            (logged.kind.as_str(), &logged.part, &logged.against),
            (own.kind.name(), &own.part, &own.against)
        );
        let numbers = [logged.time_s, logged.impulse_n_s, logged.energy_j].map(f64::to_bits);
        assert_eq!(
            numbers,
            [own.time_s, own.impulse_n_s, own.energy_j].map(f64::to_bits)
        );
    }
    Ok(())
}

/// The example crash without its obstacles, so that nothing happens; `top` goes first.
fn clear(top: &str) -> String {
    let start = CRASH.find("[[obstacles]]").unwrap_or(CRASH.len());
    let end = CRASH.find("[[mission]]").unwrap_or(CRASH.len());
    let parts = CRASH.get(..start).zip(CRASH.get(end..));
    parts.map_or_else(String::new, |(head, tail)| format!("{top}{head}{tail}"))
}

/// An aircraft that could break and touches nothing flies the same as ever, and nothing is logged.
#[test]
fn what_could_break_and_does_not_changes_nothing() -> Result<(), Failure> {
    let mut plain = session(X500, &clear(""))?;
    let mut breakable = session(X500, &clear("breakable = true\n"))?;
    plain.step(12_000)?;
    breakable.step(12_000)?;
    let (plain, breakable) = (plain.flown(), breakable.flown());
    assert_eq!(plain.log, breakable.log);
    assert!(breakable.crashes.is_empty() && plain.crashes.is_empty());
    assert_ne!(plain.final_hash, breakable.final_hash);
    Ok(())
}

/// A scenario of `duration_s` that holds 3 m up, with `rest`.
fn holding(rest: &str) -> String {
    format!(
        "schema_version = 1\nkind = \"scenario\"\nname = \"hold\"\nairframe = \"quad.toml\"\n\
         rotor_model = \"coefficients\"\nduration_s = 9.0\nstart_m = [0.0, 0.0, -3.0]\n\
         cruise_m_s = 1.0\n[[mission]]\nhold = {{ duration_s = 9.0 }}\n{rest}"
    )
}

/// Body rates of zero and a closed throttle.
const FALL: PilotCommand = PilotCommand::Acro {
    rates_rad_s: Vec3::zero(),
    throttle: -1.0,
};

/// A vehicle that falls on uneven ground lies as high as the ground is there.
#[test]
fn uneven_ground_carries_a_vehicle() -> Result<(), Failure> {
    let hill = "[ground]\nfriction = 0.9\n[ground.terrain]\nsouthwest_m = [-4.0, -4.0]\nspacing_m = 4.0\n\
                heights_m = [[0.0, 1.0, 0.0], [0.0, 1.0, 0.0], [0.0, 1.0, 0.0]]\n";
    let flat = "[ground]\nfriction = 0.9\n[ground.terrain]\nsouthwest_m = [-4.0, -4.0]\nspacing_m = 4.0\n\
                heights_m = [[1.0, 1.0, 1.0], [1.0, 1.0, 1.0], [1.0, 1.0, 1.0]]\n";
    let mut highest = Vec::new();
    for ground in [flat, hill] {
        let mut own = session(EXAMPLE, &holding(ground))?;
        own.command(FALL)?;
        own.step(1500)?;
        let [_, _, _, down, _, _, vd, ..] = own.snapshot();
        assert!(vd.abs() < 1.5, "{vd}");
        highest.push(-down);
    }
    let [level, ridge] = highest.as_slice() else {
        return Err("two flights".into());
    };
    let gear_m = 0.14 - airframe(EXAMPLE)?.mass.cg_m().z;
    assert!((level - 1.0 - gear_m).abs() < 2e-3, "{level} {gear_m}");
    // Its skids straddle the ridge.
    assert!((1.0..1.0 + gear_m).contains(ridge), "{ridge}");
    Ok(())
}

/// A vehicle that comes down on its own load hits that.
#[test]
fn a_vehicle_can_hit_its_load() -> Result<(), Failure> {
    let rest = "breakable = false\n";
    let load = "[ground]\nfriction = 0.6\n[payload]\nmass_kg = 0.3\nrope_m = 0.5\nsize_m = [0.3, 0.3, 0.3]\n\
                [[obstacles]]\npole = { name = \"post\", foot_m = [50.0, 0.0, 0.0], height_m = 6.0, radius_m = 0.1 }\n";
    let mut own = session(EXAMPLE, &format!("{rest}{}", holding(load)))?;
    own.command(FALL)?;
    own.step(2000)?;
    let flown = own.flown();
    let first = flown.crashes.first().ok_or("a blow")?;
    assert_eq!(first.against.as_deref(), Some("the load"), "{first:?}");
    // It was falling at about 7 m/s with about 1 kg.
    assert!((1.0..9.0).contains(&first.impulse_n_s), "{first:?}");
    assert!(first.energy_j > 0.0);
    Ok(())
}

/// A fixed-wing aircraft at a wall: its blows are logged, and nothing of it breaks.
#[test]
fn a_fixed_wing_aircraft_can_hit_a_wall() -> Result<(), Failure> {
    let wall = "[[obstacles]]\nbuilding = { name = \"tower\", foot_m = [120.0, 0.0, 0.0], size_m = [10.0, 80.0, 200.0] }\n";
    let text = format!("{RECTANGLE}\n{wall}");
    let own = airframe(X8)?;
    let mut route = load_route("route.toml", &text)?;
    route.ticks = 9000;
    let flown = fly_route(&route, &own)?;
    let first = flown.crashes.first().ok_or("a blow")?;
    let named = (first.kind, first.against.as_deref());
    assert_eq!(named, (CrashKind::Impact, Some("tower")));
    // 115 m at 18 m/s.
    assert!((6.0..6.6).contains(&first.time_s), "{first:?}");
    let taken: f64 = flown.crashes.iter().map(|crash| crash.energy_j).sum();
    let moving_j = 0.5 * own.mass.mass_kg() * 18.0 * 18.0;
    assert!(
        (0.5..1.1).contains(&(taken / moving_j)),
        "{taken} {moving_j}"
    );
    assert!(
        flown
            .crashes
            .iter()
            .all(|crash| crash.kind == CrashKind::Impact)
    );
    // Obstacles need something that touches them.
    let bare = X8.split("[collision]").next().unwrap_or_default();
    let refused = fly_route(&route, &airframe(bare)?).err();
    let is_bare = matches!(refused, Some(FlyError::Ground(ContactsError::NoShapes)));
    assert!(is_bare, "{refused:?}");
    Ok(())
}
