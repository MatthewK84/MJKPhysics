//! Flying scenarios (#28): the example scenarios pass their assertions; events change the state
//! at their tick and count in the fingerprint; verdicts hold the worst value and when it came;
//! and only quadrotors fly.

use core::f64::consts::FRAC_PI_4;

use mjk_dynamics::RateError;
use mjk_math::{Vec3, World};
use mjk_sim::config::{Airframe, Scenario, load_airframe, load_scenario};
use mjk_sim::log::LogError;
use mjk_sim::scenario::{Flown, FlyError, ROTORS, fly};

/// The example quadrotor.
const AIRFRAME: &str = include_str!("../../../airframes/example-quadrotor.toml");

/// The example scenarios, by name.
const EXAMPLES: [(&str, &str); 3] = [
    ("hover", include_str!("../../../scenarios/hover.toml")),
    ("square", include_str!("../../../scenarios/square.toml")),
    (
        "figure-eight",
        include_str!("../../../scenarios/figure-eight.toml"),
    ),
];

fn example() -> Option<Airframe> {
    load_airframe("example-quadrotor.toml", AIRFRAME)
        .ok()
        .map(|loaded| loaded.airframe)
}

/// A one-second hold at 5 m with the coefficient rotor model, then `rest`.
fn holding(rest: &str) -> String {
    format!(
        "schema_version = 1\n\
         kind = \"scenario\"\n\
         name = \"hold\"\n\
         airframe = \"quad.toml\"\n\
         rotor_model = \"coefficients\"\n\
         duration_s = 1.0\n\
         start_m = [0.0, 0.0, -5.0]\n\
         cruise_m_s = 2.0\n\
         [[mission]]\n\
         hold = {{ duration_s = 1.0 }}\n\
         {rest}"
    )
}

fn scenario(text: &str) -> Option<Scenario> {
    load_scenario("hold.toml", text).ok()
}

/// `text` flown with the example.
fn flown(text: &str) -> Option<Flown> {
    fly(&scenario(text)?, &example()?).ok()
}

/// `column` of the state log at `row`.
fn logged(flown: &Flown, column: usize, row: usize) -> f64 {
    flown
        .log
        .column(column)
        .and_then(|values| values.get(row))
        .copied()
        .unwrap_or(f64::NAN)
}

/// The column of each channel of the state log.
const EAST_VELOCITY: usize = 5;
const ATTITUDE_W: usize = 7;

#[test]
fn the_example_scenarios_pass_their_assertions() {
    let airframe = example().expect("the example airframe loads");
    for (name, text) in EXAMPLES {
        let scenario = load_scenario(name, text).expect("the example loads");
        assert_eq!(scenario.airframe, "../airframes/example-quadrotor.toml");
        let flown = fly(&scenario, &airframe).expect("the example flies");
        assert!(!flown.verdicts.is_empty(), "{name}");
        assert_eq!(flown.verdicts.len(), scenario.assertions.len(), "{name}");
        for verdict in &flown.verdicts {
            assert!(verdict.passed(), "{name}: {verdict}");
        }
    }
}

#[test]
fn only_quadrotors_fly() {
    let scenario = scenario(&holding("")).expect("loads");
    let mut tricopter = example().expect("loads");
    tricopter.rotors.pop();
    let error = fly(&scenario, &tricopter).err();
    assert!(
        matches!(error, Some(FlyError::Rotors { found: 3 })),
        "{error:?}"
    );
    assert_eq!(
        error.map(|error| error.to_string()).as_deref(),
        Some("scenarios fly quadrotors only so far; the airframe has 3 rotors")
    );
    assert_eq!(ROTORS, 4);
}

#[test]
fn a_run_takes_a_checkpoint_a_second_and_logs_every_ten_ticks() {
    let text = holding("").replace("duration_s = 1.0\n", "duration_s = 2.005\n");
    let run = flown(&text).expect("flies");
    let ticks: Vec<u64> = run
        .checkpoints
        .iter()
        .map(|checkpoint| checkpoint.tick)
        .collect();
    assert_eq!(ticks, [0, 1000, 2000]);
    assert_eq!(run.log.rows(), 201);
    assert_eq!(logged(&run, 0, 200).to_bits(), 2.0_f64.to_bits());
    assert!(run.verdicts.is_empty());
}

#[test]
fn a_push_adds_its_velocity_at_its_tick() {
    let run = flown(&holding(
        "[[events]]\npush = { time_s = 0.0, velocity_m_s = [0.0, 0.5, 0.0] }\n\
         [[events]]\npush = { time_s = 0.0, velocity_m_s = [0.0, 0.25, 0.0] }\n\
         [[events]]\npush = { time_s = 0.5, velocity_m_s = [0.0, 1.0, 0.0] }\n\
         [[events]]\npush = { time_s = 0.5, velocity_m_s = [0.0, 0.5, 0.0] }\n",
    ))
    .expect("flies");
    assert_eq!(logged(&run, EAST_VELOCITY, 0).to_bits(), 0.75_f64.to_bits());
    let before = logged(&run, EAST_VELOCITY, 49);
    let after = logged(&run, EAST_VELOCITY, 50);
    assert!((after - before - 1.5).abs() < 0.02, "{before} then {after}");
    let next = logged(&run, EAST_VELOCITY, 51);
    assert!((next - after).abs() < 0.02, "{after} then {next}");
}

#[test]
fn knocks_turn_the_vehicle_about_its_own_axes_in_order() {
    let run = flown(&holding(
        "[[events]]\nknock = { time_s = 0.0, axis = [0.0, 0.0, 3.0], angle_deg = 90.0 }\n\
         [[events]]\nknock = { time_s = 0.0, axis = [1.0, 0.0, 0.0], angle_deg = 30.0 }\n",
    ))
    .expect("flies");
    let (half_yaw, half_roll) = (FRAC_PI_4, 15.0_f64.to_radians());
    let expected = [
        libm::cos(half_yaw) * libm::cos(half_roll),
        libm::cos(half_yaw) * libm::sin(half_roll),
        libm::sin(half_yaw) * libm::sin(half_roll),
        libm::sin(half_yaw) * libm::cos(half_roll),
    ];
    for (offset, wanted) in expected.into_iter().enumerate() {
        let found = logged(&run, ATTITUDE_W + offset, 0);
        assert!(
            (found - wanted).abs() < 1e-12,
            "{offset}: {found} for {wanted}"
        );
    }
    let later = flown(&holding(
        "[[events]]\nknock = { time_s = 0.5, axis = [1.0, 0.0, 0.0], angle_deg = 30.0 }\n",
    ))
    .expect("flies");
    let roll_deg = |row: usize| {
        let (w, x) = (
            logged(&later, ATTITUDE_W, row),
            logged(&later, ATTITUDE_W + 1, row),
        );
        2.0 * libm::atan2(x, w).to_degrees()
    };
    assert!(roll_deg(49).abs() < 0.01, "{}", roll_deg(49));
    assert!((roll_deg(50) - 30.0).abs() < 0.01, "{}", roll_deg(50));
}

#[test]
fn applied_events_count_in_the_fingerprint() {
    let plain = flown(&holding("")).expect("flies");
    let nudged = flown(&holding(
        "[[events]]\npush = { time_s = 0.5, velocity_m_s = [0.0, 0.0, 0.0] }\n",
    ))
    .expect("flies");
    assert_eq!(plain.log, nudged.log);
    assert_eq!(plain.checkpoints.first(), nudged.checkpoints.first());
    assert_ne!(plain.checkpoints.get(1), nudged.checkpoints.get(1));
    assert_ne!(plain.final_hash, nudged.final_hash);
    let again = flown(&holding("")).expect("flies");
    assert_eq!(plain, again);
}

#[test]
fn the_scenarios_rotor_model_is_flown() {
    let coefficients = flown(&holding("")).expect("flies");
    let table = flown(&holding("").replace("\"coefficients\"", "\"table\"")).expect("flies");
    assert_ne!(coefficients.final_hash, table.final_hash);
}

/// A twentieth of a second at tier 3, long enough to tell the lagged flow from the other.
#[test]
fn the_scenarios_rotor_inflow_is_flown() {
    let short = |inflow: &str| {
        holding("")
            .replace("\"coefficients\"", &format!("\"bemt-oblique\"\n{inflow}"))
            .replace("duration_s = 1.0", "duration_s = 0.05")
    };
    let quick = flown(&short("")).expect("flies");
    let lagged = flown(&short("rotor_inflow = \"dynamic\"")).expect("flies");
    assert_ne!(quick.final_hash, lagged.final_hash);
    let again = flown(&short("rotor_inflow = \"dynamic\"")).expect("flies");
    assert_eq!(lagged, again);
    let named = flown(&short("rotor_inflow = \"quasi-steady\"")).expect("flies");
    assert_eq!(quick, named);
}

/// The example's propeller names tier 2, which cannot lag: the flight is refused, not changed.
#[test]
fn a_lag_the_airframe_cannot_have_is_refused() {
    let text = holding("").replace(
        "rotor_model = \"coefficients\"",
        "rotor_inflow = \"dynamic\"",
    );
    let scenario = scenario(&text).expect("loads");
    let refused = fly(&scenario, &example().expect("loads"));
    let reason = refused.err().map(|error| error.to_string());
    let expected = "`dynamic` inflow needs the `bemt-oblique` model, not `bemt`";
    assert!(reason.is_some_and(|reason| reason.ends_with(expected)));
}

/// A hold pushed east at 0.5 s, checked against the start over `window`.
fn pushed_and_checked(window: &str) -> Option<Flown> {
    flown(&holding(&format!(
        "[[events]]\npush = {{ time_s = 0.5, velocity_m_s = [0.0, 1.0, 0.0] }}\n\
         [[assertions]]\nposition = {{ at_m = [0.0, 0.0, -5.0], max_m = 0.01, {window} }}\n\
         [[assertions]]\ntilt = {{ max_deg = 10.0, to_s = 0.4 }}\n"
    )))
}

/// The distance from the start at `row` of the state log.
fn away_m(flown: &Flown, row: usize) -> f64 {
    let at = Vec3::<World>::new(
        logged(flown, 1, row),
        logged(flown, 2, row),
        logged(flown, 3, row),
    );
    (at - Vec3::new(0.0, 0.0, -5.0)).norm()
}

#[test]
fn a_verdict_holds_the_worst_value_in_its_window_and_when_it_first_came() {
    let run = pushed_and_checked("from_s = 0.6").expect("flies");
    let [position, tilt] = run.verdicts.as_slice() else {
        panic!("two verdicts: {:?}", run.verdicts);
    };
    let farthest = (60..=100).map(|row| away_m(&run, row)).fold(0.0, f64::max);
    assert!(position.worst >= farthest, "{position}");
    assert!(position.worst < farthest + 1e-3, "{position}");
    assert!((0.6..=1.0).contains(&position.worst_s), "{position}");
    assert!(!position.passed());
    assert_eq!(tilt.worst.to_bits(), 0.0_f64.to_bits(), "{tilt}");
    assert_eq!(tilt.worst_s.to_bits(), 0.0_f64.to_bits(), "{tilt}");
    assert!(tilt.passed());
    assert_eq!(
        tilt.to_string(),
        "tilt within 10° from 0 s to 0.4 s: worst 0.000° at 0.000 s"
    );
    assert!(
        position
            .to_string()
            .starts_with("position within 0.01 m of (0, 0, -5) m from 0.6 s to 1 s: worst 0."),
        "{position}"
    );
}

#[test]
fn a_one_tick_window_checks_that_tick() {
    let run = pushed_and_checked("from_s = 0.7, to_s = 0.7").expect("flies");
    let position = run.verdicts.first().expect("a verdict");
    assert_eq!(position.worst.to_bits(), away_m(&run, 70).to_bits());
    assert_eq!(position.worst_s.to_bits(), 0.7_f64.to_bits());
}

#[test]
fn fly_errors_explain_themselves() {
    let rate: Option<RateError> = mjk_dynamics::Rate::new(1000, 3).err();
    let rate = rate.expect("3 Hz does not divide 1000 Hz");
    assert_eq!(FlyError::Rate(rate).to_string(), rate.to_string());
    let full = LogError::Full { capacity: 3 };
    assert_eq!(FlyError::Log(full).to_string(), full.to_string());
}
