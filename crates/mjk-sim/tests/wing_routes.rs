//! Fixed-wing aircraft on routes (#49): the example files, a leg too steep to climb, the way home
//! from mid-route, and what a route file refuses. The rectangle and the changes of airspeed are in
//! the study, `wing_routes_study.rs`.

use mjk_control::fixed_wing::RouteStep;
use mjk_core::{EngineError, FieldPath};
use mjk_math::Vec3;
use mjk_sim::analysis::design_energy;
use mjk_sim::config::{Check, RouteScenario, load_airframe, load_route, sea_level};
use mjk_sim::flight::fixed_wing::{FixedWingPlant, PropulsorChoice, motion, wing_state};
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::route::{RouteSession, fly_route};
use mjk_sim::run_log::{ReplayError, ScenarioSource, record_scenario, replay_run};
use mjk_sim::scenario::{FlyError, Verdict, fly};

const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const QUADROTOR: &str = include_str!("../../../airframes/crazyflie-2.toml");
const HOVER: &str = include_str!("../../../scenarios/crazyflie-hover.toml");
const RECTANGLE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");
const CROSSWIND: &str = include_str!("../../../scenarios/fixed-wing/x8-crosswind.toml");
const SPEEDS: &str = include_str!("../../../scenarios/fixed-wing/aerosonde-speeds.toml");

type Failure = Box<dyn std::error::Error>;

/// A route file of this body, for a run of `duration_s` at `airspeed_m_s`.
fn file(duration_s: f64, airspeed_m_s: f64, body: &str) -> String {
    format!(
        "schema_version = 1\nkind = \"route\"\nname = \"test\"\nairframe = \"a.toml\"\n\
         duration_s = {duration_s:?}\nstart_m = [0.0, 0.0, -100.0]\n\
         airspeed_m_s = {airspeed_m_s:?}\n{body}"
    )
}

fn session(text: &str, airframe: &str) -> Result<RouteSession, Failure> {
    let route = load_route("route.toml", text)?;
    let aircraft = load_airframe("a.toml", airframe)?.airframe;
    RouteSession::new(&route, &aircraft).map_err(|error| error.to_string().into())
}

/// Both example files, all of whose assertions pass, and the same again from their logs.
#[test]
fn the_example_routes_pass_and_replay() -> Result<(), Failure> {
    for (text, airframe, count) in [(RECTANGLE, X8, 3), (SPEEDS, AEROSONDE, 4)] {
        let source = ScenarioSource {
            scenario_file: "route.toml".to_owned(),
            scenario_text: text.to_owned(),
            airframe_file: "airframe.toml".to_owned(),
            airframe_text: airframe.to_owned(),
            design_text: None,
            terrain: None,
        };
        let record = record_scenario(&source, Some(7)).map_err(|error| error.to_string())?;
        assert_eq!(record.verdicts.len(), count);
        let failed = record.verdicts.iter().find(|verdict| !verdict.passed());
        assert_eq!(failed.map(Verdict::to_string), None);
        assert_eq!(record.log.seed, 7);
        let mut log = record.log;
        let report = replay_run("log.json", &log).map_err(|error| error.to_string())?;
        assert_eq!((report.ticks, report.divergence), (log.ticks, None));
        log.ticks -= 1;
        let short = replay_run("log.json", &log);
        assert!(matches!(short, Err(ReplayError::Log(_))), "{short:?}");
    }
    Ok(())
}

/// A seed given in place of the route's own is flown, and not only written down.
#[test]
fn another_seed_is_another_wind_on_a_route() -> Result<(), Failure> {
    let route = Flyable::load("route.toml", CROSSWIND)?;
    let own = route.seed();
    let other = route.clone().seeded(Some(own + 1));
    assert_eq!(other.seed(), own + 1);
    assert_eq!(route.clone().seeded(None), route);
    let aircraft = load_airframe("a.toml", X8)?.airframe;
    let mut hashes = Vec::new();
    for flyable in [&route, &other] {
        let mut flight = AnySession::new(flyable, &aircraft).map_err(|error| error.to_string())?;
        flight.step(200).map_err(|error| error.to_string())?;
        hashes.push(flight.state_hash());
    }
    assert_ne!(hashes.first(), hashes.get(1));
    Ok(())
}

/// A leg steeper than the steepest climb: the height falls behind and is reached on the next leg,
/// and the airspeed is kept all the while.
#[test]
fn a_leg_too_steep_is_climbed_late() -> Result<(), Failure> {
    let body = "route = [\n\
         { waypoint = { position_m = [600.0, 0.0, -280.0] } },\n\
         { waypoint = { position_m = [2500.0, 0.0, -280.0] } },\n\
         { loiter = { center_m = [2700.0, 200.0, -280.0], radius_m = 100.0 } },\n]";
    let mut flight = session(&file(120.0, 25.0, body), AEROSONDE)?;
    let (mut slowest, mut lowest) = (f64::INFINITY, 0.0_f64);
    for _ in 0..1200 {
        flight.step(100).map_err(|error| error.to_string())?;
        let now = wing_state(flight.flight().plant(), flight.state()).ok_or("a state")?;
        slowest = slowest.min(now.airspeed_m_s);
        let autopilot = flight.flight().autopilot().ok_or("an autopilot")?;
        lowest = lowest.min(autopilot.errors(&motion(flight.state())).above_m);
        if flight.tick() == 90_000 {
            let height = -flight.state().body.position.z;
            assert!((height - 280.0).abs() < 1.0, "{height}");
        }
    }
    assert!(lowest < -20.0, "{lowest}");
    assert!(slowest > 24.5, "{slowest}");
    Ok(())
}

/// Called home in the middle of a leg, the aircraft ends on the circle about its start.
#[test]
fn home_from_the_middle_of_a_route() -> Result<(), Failure> {
    let mut flight = session(RECTANGLE, X8)?;
    flight.step(45_000).map_err(|error| error.to_string())?;
    let circle = |radius_m| RouteStep::Loiter {
        center_m: Vec3::new(0.0, 0.0, -130.0),
        radius_m,
        turns: None,
        clockwise: false,
        airspeed_m_s: None,
    };
    assert!(flight.loiter(circle(5.0)).is_err());
    let index = |own: &RouteSession| {
        let autopilot = own.flight().autopilot();
        autopilot.map(|pilot| {
            (
                pilot.follower().route().legs().len(),
                pilot.follower().index(),
            )
        })
    };
    assert_eq!(index(&flight), Some((10, 2)));
    flight.loiter(circle(90.0))?;
    assert_eq!(index(&flight), Some((2, 0)));
    flight.step(80_000).map_err(|error| error.to_string())?;
    let place = flight.state().body.position;
    assert!(
        (libm::hypot(place.x, place.y) - 90.0).abs() < 1.5,
        "{place:?}"
    );
    assert!((place.z + 130.0).abs() < 0.5, "{place:?}");
    Ok(())
}

/// The flight begins where the file says, moving along the first leg without a jolt.
#[test]
fn a_route_begins_in_steady_flight() -> Result<(), Failure> {
    let body = "route = [\n\
         { waypoint = { position_m = [-300.0, 300.0, -100.0] } },\n\
         { waypoint = { position_m = [-300.0, -100.0, -100.0] } },\n\
         { return_to_launch = { radius_m = 80.0 } },\n]\n\
         [[assertions]]\ncross_track = { max_m = 1.0, to_s = 15.0 }\n\
         [[assertions]]\ncross_track = { max_m = 0.05, to_s = 15.0 }";
    let mut flight = session(&file(20.0, 18.0, body), X8)?;
    let state = flight.state().body;
    assert_eq!(state.position.to_array().to_vec(), [0.0, 0.0, -100.0]);
    let course = libm::atan2(state.velocity.y, state.velocity.x);
    assert!((course.to_degrees() - 135.0).abs() < 1e-9, "{course}");
    assert_eq!(flight.step(15_000).ok(), Some(15_000));
    assert_eq!(flight.step(9_000).ok(), Some(5_000));
    assert!(flight.finished() && flight.tick() == 20_000);
    let flown = flight.flown();
    assert_eq!((flown.ticks, flown.checkpoints.len()), (20_000, 21));
    // The X8 drifts a few tenths of a meter from the line: more than the second allows.
    let passed: Vec<bool> = flown.verdicts.iter().map(Verdict::passed).collect();
    assert_eq!(passed, [true, false], "{:?}", flown.verdicts);
    Ok(())
}

/// The energy loops keep the airspeed from a fifth below the design's to a quarter above it.
#[test]
fn how_fast_and_slow_a_route_is_flown() -> Result<(), Failure> {
    for (airframe, speed) in [(X8, 18.0), (AEROSONDE, 25.0)] {
        let aircraft = load_airframe("a.toml", airframe)?.airframe;
        let choice = PropulsorChoice::default();
        let plant = FixedWingPlant::from_airframe(&aircraft, choice, sea_level(), 1000)?;
        let gains = design_energy(&plant, speed)?;
        let limits = [gains.min_airspeed_m_s, gains.max_airspeed_m_s];
        let expected = [0.8 * speed, 1.25 * speed];
        assert_eq!(limits.to_vec(), expected);
    }
    Ok(())
}

// ---------------------------------------------------------------- files

const HOME: &str = "[[route]]\nreturn_to_launch = { radius_m = 80.0 }\n";
const OUT: &str = "[[route]]\nwaypoint = { position_m = [400.0, 0.0, -100.0] }\n\
    [[route]]\nwaypoint = { position_m = [400.0, 300.0, -100.0] }\n";

fn refused(text: &str) -> Option<(String, String)> {
    match load_route("r.toml", text) {
        Err(EngineError::Config { path, reason, .. }) => Some((path.to_string(), reason)),
        _ => None,
    }
}

#[test]
fn a_route_file() -> Result<(), Failure> {
    let text = format!(
        "seed = 5\n{OUT}[[route]]\n\
         loiter = {{ center_m = [600.0, 200.0, -90.0], radius_m = 90.0, turns = -1.5, airspeed_m_s = 19.0 }}\n\
         {HOME}[[assertions]]\ncross_track = {{ max_m = 2.0, from_s = 1.0, to_s = 3.0 }}\n\
         [[assertions]]\nheight = {{ max_m = 3.0 }}\n\
         [[assertions]]\nairspeed = {{ max_m_s = 4.0 }}\n"
    );
    let loaded = load_route("r.toml", &file(60.0, 18.0, &text))?;
    let RouteScenario {
        name,
        airframe,
        seed,
        ticks,
        ..
    } = &loaded;
    assert_eq!((name.as_str(), airframe.as_str()), ("test", "a.toml"));
    assert_eq!((*seed, *ticks), (5, 60_000));
    let speeds: Vec<f64> = loaded
        .route
        .legs()
        .iter()
        .map(mjk_control::fixed_wing::Leg::airspeed_m_s)
        .collect();
    assert_eq!(speeds, [18.0, 18.0, 18.0, 18.0, 19.0, 19.0, 19.0, 19.0]);
    let checks: Vec<Check> = loaded.assertions.iter().map(|own| own.check).collect();
    assert_eq!(
        checks,
        [
            Check::CrossTrack { max_m: 2.0 },
            Check::Height { max_m: 3.0 },
            Check::Airspeed { max_m_s: 4.0 }
        ]
    );
    let shown: Vec<String> = checks
        .iter()
        .map(|check| format!("{check}, {} {}", check.limit(), check.unit()))
        .collect();
    assert_eq!(
        shown,
        [
            "cross-track within 2 m, 2 m",
            "height within 3 m, 3 m",
            "airspeed within 4 m/s, 4 m/s"
        ]
    );
    let window = loaded.assertions.first().ok_or("an assertion")?;
    assert_eq!((window.from_tick, window.to_tick), (1000, 3000));
    Ok(())
}

/// A run takes a route or a scenario, by the kind in its header.
#[test]
fn either_kind_of_document() -> Result<(), Failure> {
    let text = format!("seed = 5\n{OUT}{HOME}");
    let either = Flyable::load("r.toml", &file(60.0, 18.0, &text))?;
    assert_eq!((either.name(), either.airframe()), ("test", "a.toml"));
    assert_eq!((either.seed(), either.ticks()), (5, 60_000));
    let hover = Flyable::load("h.toml", HOVER)?;
    assert!(matches!(hover, Flyable::Scenario(_)));
    assert_eq!((hover.name(), hover.ticks()), ("crazyflie-hover", 20_000));
    Ok(())
}

#[test]
fn what_a_route_file_refuses() {
    let good = file(60.0, 18.0, &format!("{OUT}{HOME}"));
    assert_eq!(refused(&good), None);
    let checks = |own: &str| format!("{good}[[assertions]]\n{own}\n");
    let cases = [
        (good.replace("\"test\"", "\" \""), "name", "empty"),
        (good.replace("\"a.toml\"", "\"\""), "airframe", "empty"),
        (good.replace("= 60.0", "= 0.0"), "duration_s", "more than"),
        (
            good.replace("[0.0, 0.0, -", "[0.0, nan, -"),
            "start_m",
            "finite",
        ),
        (good.replace("= 18.0", "= -1.0"), "airspeed_m_s", "positive"),
        (file(60.0, 18.0, "route = []"), "route", "needs a step"),
        (file(60.0, 18.0, OUT), "route[1]", "last step"),
        (good.replace("= 80.0", "= 8.0"), "route[2]", "too small"),
        (good.replace("\"route\"", "\"scenario\""), "kind", "found"),
        (good.replace("waypoint", "hold"), "route[0]", "hold"),
        (
            checks("cross_track = { max_m = 0.0 }"),
            "assertions[0].cross_track.max_m",
            "more than 0",
        ),
        (
            checks("height = { max_m = -1.0 }"),
            "assertions[0].height.max_m",
            "more than 0",
        ),
        (
            checks("airspeed = { max_m_s = nan }"),
            "assertions[0].airspeed.max_m_s",
            "more than 0",
        ),
        (
            checks("airspeed = { max_m_s = 1.0, to_s = 61.0 }"),
            "assertions[0].airspeed.to_s",
            "from 0 s",
        ),
    ];
    for (text, field, part) in cases {
        let found = refused(&text);
        let fits = found
            .as_ref()
            .is_some_and(|(path, reason)| path == field && reason.contains(part));
        assert!(fits, "{field}: {found:?}");
    }
    assert_eq!(
        FieldPath::root().key("route").index(1).to_string(),
        "route[1]"
    );
}

#[test]
fn a_route_does_not_start_standing() {
    let ground = "[ground]\nfriction = 0.5\nstanding = true\n";
    let found = refused(&file(60.0, 18.0, &format!("{OUT}{HOME}{ground}")));
    let (path, reason) = found.unwrap_or_default();
    assert_eq!(path, "ground.standing");
    assert!(
        reason.contains("an aircraft takes a `[launch]`"),
        "{reason}"
    );
}

#[test]
fn each_kind_of_document_needs_its_kind_of_aircraft() -> Result<(), Failure> {
    let route = load_route("r.toml", &file(60.0, 18.0, &format!("{OUT}{HOME}")))?;
    let quadrotor = load_airframe("q.toml", QUADROTOR)?.airframe;
    let x8 = load_airframe("x.toml", X8)?.airframe;
    let wrong = fly_route(&route, &quadrotor);
    assert!(matches!(wrong, Err(FlyError::Aircraft(_))), "{wrong:?}");
    let text = wrong.err().map(|error| error.to_string());
    assert!(text.is_some_and(|text| text.starts_with("the airframe cannot fly a route: ")));
    let Flyable::Scenario(hover) = Flyable::load("h.toml", HOVER)? else {
        return Err("a scenario".into());
    };
    let other = fly(&hover, &x8);
    assert!(matches!(other, Err(FlyError::Rotors { .. })), "{other:?}");
    // Too slow for the aircraft, though the route itself is sound.
    let body = format!(
        "{}{HOME}",
        OUT.replace("-100.0]", "-100.0], airspeed_m_s = 8.0")
    );
    let slow = load_route("r.toml", &file(60.0, 18.0, &body))?;
    let found = fly_route(&slow, &x8);
    assert!(matches!(found, Err(FlyError::State(_))), "{found:?}");
    Ok(())
}
