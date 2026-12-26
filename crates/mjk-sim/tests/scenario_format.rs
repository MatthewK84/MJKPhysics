//! Scenario documents (#28): every field is read into SI units and ticks, the mission is
//! planned on loading, defaults fill what is left out, and every mistake is refused naming the
//! field at fault.

use core::f64::consts::FRAC_PI_2;

use mjk_aero::rotor::RotorTier;
use mjk_control::multirotor::{Primitive, Trajectory};
use mjk_core::EngineError;
use mjk_env::wind::{Profile, Spectrum, SteadyWind};
use mjk_math::{Body, Vec3, World};
use mjk_sim::config::{
    Action, Check, InflowKind, MAX_DURATION_S, REPORTED_M, Scenario, load_scenario,
    tick_at_or_after,
};
use mjk_sim::validation::determinism::MASTER_SEED;

/// A scenario's top-level fields; the mission and the rest are appended.
const BASE: &str = "\
schema_version = 1
kind = \"scenario\"
name = \"test\"
airframe = \"quad.toml\"
duration_s = 30.0
start_m = [0.0, 0.0, -5.0]
cruise_m_s = 2.0
";

/// A hold, so that the mission takes 10 s of the 30.
const HOLD: &str = "[[mission]]\nhold = { duration_s = 10.0 }\n";

fn load(text: &str) -> Result<Scenario, EngineError> {
    load_scenario("test.toml", text)
}

/// The base with `top` replacing `field`'s line, then `rest`.
fn with(field: &str, top: &str, rest: &str) -> String {
    let line = BASE
        .lines()
        .find(|line| line.starts_with(field))
        .unwrap_or("");
    format!("{}{rest}", BASE.replace(line, top))
}

/// The base with the hold and `rest` appended.
fn holding(rest: &str) -> String {
    format!("{BASE}{HOLD}{rest}")
}

/// The field and reason `text` is refused with, if it is.
fn refusal(text: &str) -> Option<(String, String)> {
    match load(text) {
        Err(EngineError::Config { path, reason, .. }) => Some((path.to_string(), reason)),
        _ => None,
    }
}

/// True if `text` is refused at `field` with a reason containing `part`.
fn refused(text: &str, field: &str, part: &str) -> bool {
    refusal(text).is_some_and(|(path, reason)| path == field && reason.contains(part))
}

#[test]
fn a_scenario_reads_its_fields_and_fills_in_the_defaults() {
    let scenario = load(&holding("")).expect("loads");
    assert_eq!(scenario.name, "test");
    assert_eq!(scenario.airframe, "quad.toml");
    assert_eq!(scenario.rotor_tier, None);
    assert_eq!(scenario.rotor_inflow, None);
    assert_eq!(scenario.seed, MASTER_SEED);
    assert_eq!(scenario.duration_s.to_bits(), 30.0_f64.to_bits());
    assert_eq!(scenario.ticks, 30_000);
    assert_eq!(scenario.start_m, Vec3::new(0.0, 0.0, -5.0));
    assert!(scenario.events.is_empty());
    assert!(scenario.assertions.is_empty());
    let seeded = load(&format!("seed = 7\n{}", holding(""))).expect("loads");
    assert_eq!(seeded.seed, 7);
    let empty = load(&format!("{BASE}mission = []\n")).expect("loads");
    assert_eq!(empty.trajectory.duration_s().to_bits(), 0.0_f64.to_bits());
}

#[test]
fn every_kind_of_step_is_planned_as_its_primitive() {
    let text = format!(
        "{BASE}\
         [[mission]]\ntakeoff = {{ altitude_m = 8.0 }}\n\
         [[mission]]\nwaypoint = {{ position_m = [4.0, 0.0, -8.0], yaw_deg = 90.0 }}\n\
         [[mission]]\nwaypoint = {{ position_m = [4.0, 3.0, -8.0], stop = true }}\n\
         [[mission]]\nhold = {{ duration_s = 1.5 }}\n\
         [[mission]]\norbit = {{ center_m = [4.0, 6.0, -8.0], radius_m = 3.0, turns = -0.5 }}\n\
         [[mission]]\nland = {{}}\n"
    );
    let scenario = load(&text).expect("loads");
    let primitives = [
        Primitive::Takeoff { altitude_m: 8.0 },
        Primitive::Waypoint {
            position_m: Vec3::new(4.0, 0.0, -8.0),
            yaw_rad: Some(FRAC_PI_2),
            stop: false,
        },
        Primitive::Waypoint {
            position_m: Vec3::new(4.0, 3.0, -8.0),
            yaw_rad: None,
            stop: true,
        },
        Primitive::Hold { duration_s: 1.5 },
        Primitive::Orbit {
            center_m: Vec3::new(4.0, 6.0, -8.0),
            radius_m: 3.0,
            turns: -0.5,
        },
        Primitive::Land,
    ];
    let planned = Trajectory::plan(Vec3::new(0.0, 0.0, -5.0), 0.0, &primitives, 2.0);
    assert_eq!(planned.ok(), Some(scenario.trajectory));
}

#[test]
fn the_rotor_model_is_named_as_an_airframe_names_a_tier() {
    for tier in RotorTier::ALL {
        let top = format!("rotor_model = \"{}\"\n", tier.name());
        let scenario = load(&format!("{top}{}", holding(""))).expect("loads");
        assert_eq!(scenario.rotor_tier, Some(tier));
    }
    assert_eq!(
        refusal(&format!("rotor_model = \"blades\"\n{}", holding(""))),
        Some((
            "rotor_model".to_owned(),
            "unknown model `blades`; expected coefficients, table, bemt, bemt-oblique".to_owned()
        ))
    );
}

#[test]
fn the_rotor_inflow_is_named_and_needs_tier_three() {
    let with = |top: &str| format!("{top}\n{}", holding(""));
    let loaded = |top: &str| load(&with(top)).expect("loads").rotor_inflow;
    let (quick, slow) = (InflowKind::QuasiSteady, InflowKind::Dynamic);
    assert_eq!(loaded("rotor_inflow = \"quasi-steady\""), Some(quick));
    assert_eq!(loaded("rotor_inflow = \"dynamic\""), Some(slow));
    let tier_three = "rotor_model = \"bemt-oblique\"\nrotor_inflow = \"dynamic\"";
    assert_eq!(loaded(tier_three), Some(slow));
    let table = "rotor_model = \"table\"\nrotor_inflow =";
    assert_eq!(loaded(&format!("{table} \"quasi-steady\"")), Some(quick));
    assert_eq!(
        refusal(&with(&format!("{table} \"dynamic\""))),
        Some((
            "rotor_inflow".to_owned(),
            "`dynamic` inflow needs the `bemt-oblique` model, not `table`".to_owned()
        ))
    );
    assert_eq!(
        refusal(&with("rotor_inflow = \"slow\"")),
        Some((
            "rotor_inflow".to_owned(),
            "unknown inflow `slow`; expected quasi-steady, dynamic".to_owned()
        ))
    );
}

#[test]
fn the_header_and_the_shape_are_checked_with_the_field_at_fault() {
    let airframe = holding("").replace("kind = \"scenario\"", "kind = \"airframe\"");
    assert!(refused(&airframe, "kind", "expected \"scenario\""));
    let windy = format!("wind = 3.0\n{}", holding(""));
    assert!(
        refused(&windy, "wind", "expected struct WindConfig"),
        "{:?}",
        refusal(&windy)
    );
    let breezy = format!("breeze = 3.0\n{}", holding(""));
    assert!(
        refused(&breezy, "breeze", "unknown field `breeze`"),
        "{:?}",
        refusal(&breezy)
    );
    let stray = holding("wind = 3.0\n");
    assert_eq!(
        refusal(&stray),
        Some((
            "mission[0]".to_owned(),
            "must hold exactly one key, naming its kind (line 8, column 1)".to_owned()
        ))
    );
    let blank = format!("{BASE}[[mission]]\n");
    assert!(
        refused(&blank, "mission[0]", "must hold exactly one key"),
        "{:?}",
        refusal(&blank)
    );
    let misspelled = format!("{BASE}[[mission]]\nwaypoint = {{ point_m = [1.0, 0.0, -5.0] }}\n");
    assert!(
        refused(
            &misspelled,
            "mission[0].waypoint.point_m",
            "unknown field `point_m`, expected one of `position_m`, `yaw_deg`, `stop`"
        ),
        "{:?}",
        refusal(&misspelled)
    );
    let unknown = format!("{BASE}[[mission]]\nclimb = {{ altitude_m = 3.0 }}\n");
    assert!(
        refused(&unknown, "mission[0]", "unknown variant `climb`"),
        "{:?}",
        refusal(&unknown)
    );
    let missing = with("duration_s", "", HOLD);
    assert!(refused(
        &missing,
        "(document)",
        "missing field `duration_s`"
    ));
}

#[test]
fn names_must_not_be_empty() {
    let unnamed = with("name", "name = \" \"", HOLD);
    assert!(refused(&unnamed, "name", "must not be empty"));
    let no_airframe = with("airframe", "airframe = \"\"", HOLD);
    assert!(refused(&no_airframe, "airframe", "must not be empty"));
}

#[test]
fn the_duration_is_positive_bounded_and_covers_the_mission() {
    for bad in ["0.0", "-1.0", "600.001", "nan", "inf"] {
        let text = with("duration_s", &format!("duration_s = {bad}"), HOLD);
        assert!(
            refused(
                &text,
                "duration_s",
                "must be more than 0 s and at most 600 s"
            ),
            "{bad}"
        );
    }
    let longest = with(
        "duration_s",
        &format!("duration_s = {MAX_DURATION_S:?}"),
        HOLD,
    );
    assert_eq!(
        load(&longest).map(|scenario| scenario.ticks).ok(),
        Some(600_000)
    );
    let short = with("duration_s", "duration_s = 9.5", HOLD);
    assert_eq!(
        refusal(&short),
        Some((
            "duration_s".to_owned(),
            "the mission takes 10.000 s, so the run must last at least that long; found 9.5 s"
                .to_owned()
        ))
    );
    let exact = with("duration_s", "duration_s = 10.0", HOLD);
    assert_eq!(
        load(&exact).map(|scenario| scenario.ticks).ok(),
        Some(10_000)
    );
}

#[test]
fn a_mission_that_cannot_be_planned_is_refused_at_its_step() {
    let orbit = holding(
        "[[mission]]\norbit = { center_m = [0.0, 0.0, -5.0], radius_m = 2.0, turns = 0.0 }\n",
    );
    assert!(refused(
        &orbit,
        "mission[1]",
        "the orbit's turns must be finite, not zero"
    ));
    let stalled = with("cruise_m_s", "cruise_m_s = 0.0", HOLD);
    assert!(refused(
        &stalled,
        "cruise_m_s",
        "the cruise speed must be positive and finite"
    ));
    let lost = with("start_m", "start_m = [nan, 0.0, -5.0]", HOLD);
    assert_eq!(
        refusal(&lost),
        Some(("start_m".to_owned(), "must be finite".to_owned()))
    );
}

#[test]
fn events_fall_on_the_first_tick_at_or_after_their_time() {
    let text = holding(
        "[[events]]\npush = { time_s = 0.0, velocity_m_s = [1.0, -2.0, 0.5] }\n\
         [[events]]\nknock = { time_s = 0.0012, axis = [0.0, 2.0, 0.0], angle_deg = -90.0 }\n\
         [[events]]\npush = { time_s = 0.1, velocity_m_s = [0.0, 0.0, 0.0] }\n\
         [[events]]\npush = { time_s = 30.0, velocity_m_s = [0.0, 0.0, 0.0] }\n",
    );
    let scenario = load(&text).expect("loads");
    let ticks: Vec<u64> = scenario.events.iter().map(|event| event.tick).collect();
    assert_eq!(ticks, [0, 2, 100, 30_000]);
    let actions: Vec<Action> = scenario.events.iter().map(|event| event.action).collect();
    assert_eq!(
        actions.first(),
        Some(&Action::Push {
            velocity_m_s: Vec3::<World>::new(1.0, -2.0, 0.5)
        })
    );
    assert_eq!(
        actions.get(1),
        Some(&Action::Knock {
            turn_rad: Vec3::<Body>::new(0.0, -FRAC_PI_2, 0.0)
        })
    );
    let times: Vec<f64> = scenario.events.iter().map(|event| event.time_s).collect();
    assert_eq!(
        times.get(1).map(|time| time.to_bits()),
        Some(0.0012_f64.to_bits())
    );
}

#[test]
fn unusable_events_are_refused_at_their_field() {
    let cases = [
        (
            "push = { time_s = -0.5, velocity_m_s = [1.0, 0.0, 0.0] }",
            "events[0].push.time_s",
            "must be from 0 s to the run's 30 s; found -0.5",
        ),
        (
            "push = { time_s = 30.5, velocity_m_s = [1.0, 0.0, 0.0] }",
            "events[0].push.time_s",
            "found 30.5",
        ),
        (
            "push = { time_s = 1.0, velocity_m_s = [nan, 0.0, 0.0] }",
            "events[0].push.velocity_m_s",
            "must be finite",
        ),
        (
            "knock = { time_s = 1.0, axis = [0.0, 0.0, 0.0], angle_deg = 10.0 }",
            "events[0].knock.axis",
            "must be finite and not zero",
        ),
        (
            "knock = { time_s = 1.0, axis = [inf, 0.0, 0.0], angle_deg = 10.0 }",
            "events[0].knock.axis",
            "must be finite and not zero",
        ),
        (
            "knock = { time_s = 1.0, axis = [1.0, 0.0, 0.0], angle_deg = 180.5 }",
            "events[0].knock.angle_deg",
            "must be from −180° to 180°; found 180.5",
        ),
        (
            "knock = { time_s = 1.0, axis = [1.0, 0.0, 0.0], angle_deg = nan }",
            "events[0].knock.angle_deg",
            "found NaN",
        ),
    ];
    for (event, field, part) in cases {
        let text = holding(&format!("[[events]]\n{event}\n"));
        assert!(refused(&text, field, part), "{event}: {:?}", refusal(&text));
    }
    let turned = holding(
        "[[events]]\nknock = { time_s = 1.0, axis = [1.0, 0.0, 0.0], angle_deg = -180.0 }\n",
    );
    assert!(load(&turned).is_ok());
}

#[test]
fn events_must_be_in_time_order() {
    let text = holding(
        "[[events]]\npush = { time_s = 5.0, velocity_m_s = [1.0, 0.0, 0.0] }\n\
         [[events]]\npush = { time_s = 5.0, velocity_m_s = [1.0, 0.0, 0.0] }\n\
         [[events]]\nknock = { time_s = 4.0, axis = [1.0, 0.0, 0.0], angle_deg = 10.0 }\n",
    );
    assert_eq!(
        refusal(&text),
        Some((
            "events[2].knock.time_s".to_owned(),
            "events are listed in time order; this one is at 4 s, after one at 5 s".to_owned()
        ))
    );
}

#[test]
fn assertion_windows_default_to_the_whole_run() {
    let text = holding(
        "[[assertions]]\ntracking = { max_m = 0.5 }\n\
         [[assertions]]\ntilt = { max_deg = 180.0, from_s = 2.5 }\n\
         [[assertions]]\nposition = { at_m = [1.0, 2.0, -3.0], max_m = 0.1, from_s = 4.0, to_s = 4.0 }\n",
    );
    let scenario = load(&text).expect("loads");
    let windows: Vec<(u64, u64)> = scenario
        .assertions
        .iter()
        .map(|assertion| (assertion.from_tick, assertion.to_tick))
        .collect();
    assert_eq!(windows, [(0, 30_000), (2500, 30_000), (4000, 4000)]);
    let checks: Vec<Check> = scenario
        .assertions
        .iter()
        .map(|assertion| assertion.check)
        .collect();
    assert_eq!(
        checks,
        [
            Check::Tracking { max_m: 0.5 },
            Check::Tilt { max_deg: 180.0 },
            Check::Position {
                at_m: Vec3::new(1.0, 2.0, -3.0),
                max_m: 0.1
            },
        ]
    );
    let bounds: Vec<(f64, f64)> = scenario
        .assertions
        .iter()
        .map(|assertion| (assertion.from_s, assertion.to_s))
        .collect();
    assert_eq!(bounds, [(0.0, 30.0), (2.5, 30.0), (4.0, 4.0)]);
}

/// A `[wind]` table of 5 m/s from the east, then `rest`.
fn breeze(rest: &str) -> String {
    holding(&format!("[wind]\nspeed_m_s = 5.0\nfrom_deg = 90.0\n{rest}"))
}

#[test]
fn a_wind_is_the_same_at_every_height_unless_told_otherwise() {
    assert_eq!(load(&holding("")).expect("loads").wind, None);
    let plain = load(&breeze("")).expect("loads").wind.expect("wind");
    let steady = |height_m: f64, profile: Profile| {
        SteadyWind::new(5.0, FRAC_PI_2, height_m, profile).expect("valid")
    };
    assert_eq!(plain.steady, steady(REPORTED_M, Profile::Uniform));
    assert_eq!(plain.turbulence, None);
    assert!(plain.gusts.is_empty());
    let shaped = "reference_height_m = 6.0\nprofile = { power = { exponent = 0.2 } }\n";
    let shaped = load(&breeze(shaped)).expect("loads").wind.expect("wind");
    let power = Profile::Power { exponent: 0.2 };
    assert_eq!(shaped.steady, steady(6.0, power));
}

/// The intensity follows the steady wind 20 ft up, unless the file gives another.
#[test]
fn turbulence_takes_its_strength_from_the_wind_at_twenty_feet() {
    let loaded = |rest: &str| {
        let wind = load(&breeze(rest)).expect("loads").wind;
        wind.expect("wind").turbulence.expect("turbulence")
    };
    let sheared = "profile = { power = { exponent = 1.0 } }\n\
                   turbulence = { spectrum = \"von-karman\" }\n";
    let (spectrum, w20_m_s) = loaded(sheared);
    assert_eq!(spectrum, Spectrum::VonKarman);
    assert!((w20_m_s - 5.0 * 0.6096).abs() < 1e-12, "{w20_m_s}");
    let given = "turbulence = { spectrum = \"dryden\", w20_m_s = 0.0 }\n";
    assert_eq!(loaded(given), (Spectrum::Dryden, 0.0));
}

/// Each `rest` of a breeze is refused at `field` of its table with a reason containing `part`.
fn breezes_refused(cases: &[(&str, &str, &str)]) {
    for (rest, field, part) in cases {
        let text = breeze(rest);
        let path = format!("wind.{field}");
        assert!(refused(&text, &path, part), "{rest}: {:?}", refusal(&text));
    }
}

#[test]
fn a_wind_the_models_refuse_is_refused_at_its_field() {
    breezes_refused(&[
        ("reference_height_m = 0.0", "reference_height_m", "found 0"),
        (
            "profile = { log = { roughness_m = -1.0 } }",
            "profile.log.roughness_m",
            "found -1",
        ),
        (
            "profile = { power = { exponent = 1.5 } }",
            "profile.power.exponent",
            "found 1.5",
        ),
        (
            "profile = { cubic = {} }",
            "profile",
            "unknown variant `cubic`",
        ),
    ]);
    let slow = breeze("").replace("speed_m_s = 5.0", "speed_m_s = -5.0");
    assert!(refused(&slow, "wind.speed_m_s", "found -5"));
    let lost = breeze("").replace("from_deg = 90.0", "from_deg = inf");
    assert!(refused(&lost, "wind.from_deg", "must be"));
}

#[test]
fn turbulence_and_gusts_the_models_refuse_are_refused_at_their_field() {
    breezes_refused(&[
        (
            "turbulence = { spectrum = \"kaimal\" }",
            "turbulence.spectrum",
            "unknown spectrum `kaimal`; expected dryden, von-karman",
        ),
        (
            "turbulence = { spectrum = \"dryden\", w20_m_s = -1.0 }",
            "turbulence.w20_m_s",
            "must be zero or more; found -1",
        ),
        (
            "turbulence = { spectrum = \"dryden\", w20_m_s = inf }",
            "turbulence.w20_m_s",
            "found inf",
        ),
        (
            "gusts = [{ step = { time_s = 31.0, velocity_m_s = [1.0, 0.0, 0.0], length_m = 5.0 } }]",
            "gusts[0].step.time_s",
            "found 31",
        ),
        (
            "gusts = [{ pulse = { time_s = 1.0, velocity_m_s = [nan, 0.0, 0.0], length_m = 5.0 } }]",
            "gusts[0].pulse.velocity_m_s",
            "must be",
        ),
        (
            "gusts = [{ step = { time_s = 1.0, velocity_m_s = [1.0, 0.0, 0.0], length_m = 0.0 } }]",
            "gusts[0].step.length_m",
            "found 0",
        ),
    ]);
}

/// Each `entry` of a `table`, added to the hold, is refused at `field` with a reason containing
/// `part`.
fn each_refused(table: &str, cases: &[(&str, &str, &str)]) {
    for (entry, field, part) in cases {
        let text = holding(&format!("[[{table}]]\n{entry}\n"));
        assert!(refused(&text, field, part), "{entry}: {:?}", refusal(&text));
    }
}

#[test]
fn unusable_assertion_limits_are_refused_at_their_field() {
    let cases = [
        (
            "tracking = { max_m = 0.0 }",
            "assertions[0].tracking.max_m",
            "must be more than 0",
        ),
        (
            "tracking = { max_m = nan }",
            "assertions[0].tracking.max_m",
            "found NaN",
        ),
        (
            "tilt = { max_deg = 180.5 }",
            "assertions[0].tilt.max_deg",
            "at most 180; found 180.5",
        ),
        (
            "tilt = { max_deg = -1.0 }",
            "assertions[0].tilt.max_deg",
            "found -1",
        ),
        (
            "position = { at_m = [0.0, nan, 0.0], max_m = 1.0 }",
            "assertions[0].position.at_m",
            "must be finite",
        ),
        (
            "position = { at_m = [0.0, 0.0, 0.0], max_m = -1.0 }",
            "assertions[0].position.max_m",
            "must be more than 0",
        ),
    ];
    each_refused("assertions", &cases);
}

#[test]
fn assertion_windows_outside_the_run_are_refused_at_their_field() {
    let cases = [
        (
            "tracking = { max_m = 1.0, from_s = -1.0 }",
            "assertions[0].tracking.from_s",
            "must be from 0 s to the run's 30 s; found -1",
        ),
        (
            "tracking = { max_m = 1.0, to_s = 31.0 }",
            "assertions[0].tracking.to_s",
            "found 31",
        ),
        (
            "tilt = { max_deg = 10.0, from_s = 5.0, to_s = 4.0 }",
            "assertions[0].tilt.to_s",
            "must not be before from_s, 5 s; found 4",
        ),
    ];
    each_refused("assertions", &cases);
}

#[test]
fn checks_name_their_limit_and_unit() {
    let tracking = Check::Tracking { max_m: 0.25 };
    let tilt = Check::Tilt { max_deg: 30.0 };
    let position = Check::Position {
        at_m: Vec3::new(1.0, -2.5, 0.0),
        max_m: 0.1,
    };
    assert_eq!(tracking.to_string(), "tracking within 0.25 m");
    assert_eq!(tilt.to_string(), "tilt within 30°");
    assert_eq!(
        position.to_string(),
        "position within 0.1 m of (1, -2.5, 0) m"
    );
    let limits = [tracking.limit(), tilt.limit(), position.limit()].map(f64::to_bits);
    assert_eq!(limits, [0.25_f64, 30.0, 0.1].map(f64::to_bits));
    assert_eq!(
        [tracking.unit(), tilt.unit(), position.unit()],
        ["m", "°", "m"]
    );
}

#[test]
fn times_become_whole_ticks() {
    let cases: [(f64, Option<u64>); 12] = [
        (0.0, Some(0)),
        (-0.0, Some(0)),
        (0.0005, Some(1)),
        (0.001, Some(1)),
        (0.0011, Some(2)),
        (0.003, Some(3)),
        (0.1, Some(100)),
        (1.024, Some(1024)),
        (123.4567, Some(123_457)),
        (1e9, Some(1_000_000_000_000)),
        (-0.001, None),
        (2e9, None),
    ];
    for (time_s, ticks) in cases {
        assert_eq!(tick_at_or_after(time_s), ticks, "{time_s}");
    }
    for time_s in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(tick_at_or_after(time_s), None);
    }
}
