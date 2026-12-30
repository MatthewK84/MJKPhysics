//! Many runs of one flight with its numbers varied
//! ([#77](https://github.com/MatthewK84/MJKPhysics/issues/77)).

use std::num::NonZeroUsize;

use mjk_core::EngineError;
use mjk_sim::batch::{
    BatchError, BatchPlan, BatchSummary, CUT, ENVELOPE, MAX_RUNS, PERCENTILES, VariedFile,
    VariedNumber, fly_batch,
};
use mjk_sim::config::load_airframe;
use mjk_sim::flight::Craft;
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::run_log::{ScenarioSource, hex, record_scenario, replay_run};
use mjk_sim::scenario::FlyError;
use mjk_sim::snapshot::fields;

const QUAD: &str = include_str!("../../../airframes/example-quadrotor.toml");
const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const CROSSWIND: &str = include_str!("../../../scenarios/fixed-wing/x8-crosswind.toml");

/// Two seconds of hover in a wind.
const HOVER: &str = "schema_version = 1\n\
    kind = \"scenario\"\n\
    name = \"hover\"\n\
    airframe = \"quad.toml\"\n\
    rotor_model = \"coefficients\"\n\
    seed = 5\n\
    duration_s = 2.0\n\
    start_m = [0.0, 0.0, -10.0] # over the pad\n\
    cruise_m_s = 2.0\n\
    mission = []\n\
    [wind]\n\
    speed_m_s = 3.0\n\
    from_deg = 270.0\n\
    turbulence = { spectrum = \"dryden\" }\n\
    [[assertions]]\n\
    position = { at_m = [0.0, 0.0, -10.0], max_m = 0.01 }\n";

type Failure = Box<dyn std::error::Error>;

fn source(scenario: &str, airframe: &str) -> ScenarioSource {
    ScenarioSource {
        scenario_file: "hover.toml".to_owned(),
        scenario_text: scenario.to_owned(),
        airframe_file: "quad.toml".to_owned(),
        airframe_text: airframe.to_owned(),
        design_text: None,
        terrain: None,
    }
}

/// The hover with `dispersions`.
fn varied(dispersions: &str) -> ScenarioSource {
    source(&format!("{HOVER}[dispersions]\n{dispersions}\n"), QUAD)
}

fn plan(dispersions: &str, runs: u32) -> Result<BatchPlan, EngineError> {
    BatchPlan::new(varied(dispersions), runs, None)
}

fn fly(plan: &BatchPlan, threads: usize) -> Result<BatchSummary, Failure> {
    let threads = NonZeroUsize::new(threads).ok_or("at least one")?;
    Ok(fly_batch(plan, threads)?)
}

const WINDS: &str = "uncertainties = true\n\
    scenario = { \"wind.speed_m_s\" = 1.0, \"wind.from_deg\" = 20 }";

/// The acceptance criterion of #77.
#[test]
fn a_batch_does_not_depend_on_how_many_threads_fly_it() -> Result<(), Failure> {
    let plan = plan(WINDS, 9)?;
    let alone = fly(&plan, 1)?;
    let numbers: Vec<u32> = alone.runs.iter().map(|own| own.run).collect();
    assert_eq!(numbers, (1..=9).collect::<Vec<u32>>());
    for threads in [2, 3, 32] {
        let shared = fly(&plan, threads)?;
        assert_eq!(
            (shared.passed, &shared.checks),
            (alone.passed, &alone.checks)
        );
        assert_eq!(shared.envelope, alone.envelope);
        for (one, other) in shared.runs.iter().zip(&alone.runs) {
            assert_eq!((one.run, one.seed), (other.run, other.seed));
            assert_eq!(one.values, other.values);
            assert_eq!(one.ended.as_ref().ok(), other.ended.as_ref().ok());
            assert!(one.ended.is_ok());
        }
    }
    Ok(())
}

/// A run flown on its own, from the files a batch makes for it, is the run in the batch, and its log
/// replays.
#[test]
fn a_run_flies_the_same_on_its_own() -> Result<(), Failure> {
    let batch = plan(WINDS, 4)?;
    assert_eq!(batch.seed(), 5, "the scenario's own");
    let summary = fly(&batch, 2)?;
    let larger = plan(WINDS, 400)?;
    for own in &summary.runs {
        let drawn = larger.draw(own.run);
        assert_eq!((drawn.seed, &drawn.values), (own.seed, &own.values));
        let record =
            record_scenario(&drawn.source, Some(drawn.seed)).map_err(|error| error.to_string())?;
        let ended = own.ended.as_ref().map_err(ToString::to_string)?;
        assert_eq!(record.log.final_hash, hex(ended.final_hash));
        assert_eq!(record.verdicts, ended.verdicts);
        assert_eq!(own.passed(), ended.passed());
        let replayed = replay_run("log.json", &record.log).map_err(|error| error.to_string())?;
        assert_eq!(replayed.divergence, None);
    }
    let hashes: Vec<u64> = summary
        .runs
        .iter()
        .filter_map(|own| Some(own.ended.as_ref().ok()?.final_hash))
        .collect();
    assert!(hashes.windows(2).all(|pair| pair[0] != pair[1]));
    Ok(())
}

fn number<'a>(plan: &'a BatchPlan, path: &str) -> Result<(usize, &'a VariedNumber), Failure> {
    let mut all = plan.varied().iter().enumerate();
    let found = all.find(|(_, own)| own.path == path);
    found.ok_or_else(|| format!("{path} varies").into())
}

/// Eq. (MC-2). A normal distribution cut off at three standard deviations has 0.98658 of its own.
#[test]
fn numbers_are_drawn_from_a_normal_distribution_cut_off_at_three() -> Result<(), Failure> {
    let plan = plan(WINDS, 1)?;
    let (index, own) = number(&plan, "wind.from_deg")?;
    assert_eq!((own.middle, own.deviation), (270.0, 20.0));
    let count = 20_000_u32;
    let draws: Vec<f64> = (1..=count)
        .map(|run| (plan.draw(run).values[index] - 270.0) / 20.0)
        .collect();
    let mean = draws.iter().sum::<f64>() / f64::from(count);
    let deviation = (draws.iter().map(|z| z * z).sum::<f64>() / f64::from(count)).sqrt();
    // Four standard errors.
    assert!(mean.abs() < 0.028, "{mean}");
    assert!((deviation - 0.986_58).abs() < 0.02, "{deviation}");
    let widest = draws.iter().fold(0.0_f64, |most, z| most.max(z.abs()));
    assert!((2.9..=CUT).contains(&widest), "{widest}");
    Ok(())
}

/// Each number has a random stream of its own.
#[test]
fn a_number_is_the_same_whatever_else_varies() -> Result<(), Failure> {
    let few = plan(
        "uncertainties = false\nscenario = { \"wind.from_deg\" = 20 }",
        1,
    )?;
    let many = plan(WINDS, 1)?;
    assert_eq!(few.varied().len(), 1);
    let (index, _) = number(&many, "wind.from_deg")?;
    let speed = number(&many, "wind.speed_m_s")?.0;
    for run in 1..20 {
        let all = many.draw(run).values;
        assert_eq!(few.draw(run).values[0].to_bits(), all[index].to_bits());
        assert!((all[index] - 270.0 - 20.0 * (all[speed] - 3.0)).abs() > 1e-3);
    }
    Ok(())
}

/// The airframe file's uncertainties vary unless the scenario says otherwise, and by what the scenario
/// says where it says something.
#[test]
fn uncertainties_vary_by_themselves() -> Result<(), Failure> {
    let unasked = BatchPlan::new(source(HOVER, QUAD), 1, None)?;
    let spreads = |plan: &BatchPlan| -> Vec<(String, f64, f64)> {
        let all = plan.varied().iter();
        all.map(|own| (own.path.clone(), own.middle, own.deviation))
            .collect()
    };
    let written = [
        ("crash.battery.mass", 350.0, 5.0),
        ("mass.components[1].mass", 350.0, 5.0),
        ("propellers.10x4.7.max_thrust", 1000.0, 50.0),
    ];
    let expected = |all: &[(&str, f64, f64)]| -> Vec<(String, f64, f64)> {
        all.iter()
            .map(|own| (own.0.to_owned(), own.1, own.2))
            .collect()
    };
    assert_eq!(spreads(&unasked), expected(&written));
    assert!(
        unasked
            .varied()
            .iter()
            .all(|own| own.file == VariedFile::Airframe)
    );
    let own = plan("airframe = { \"mass.components[1].mass\" = 7.5 }", 1)?;
    let mut changed = written;
    changed[1].2 = 7.5;
    assert_eq!(spreads(&own), expected(&changed));
    let fixed = plan("airframe = { \"mass.components[1].mass\" = 0 }", 1)?;
    assert_eq!(spreads(&fixed), expected(&[written[0], written[2]]));
    assert!(plan("uncertainties = false", 1)?.varied().is_empty());
    Ok(())
}

/// Only the numbers change in the text of a file, and a list needs a deviation for each or one for all.
#[test]
fn a_file_changes_only_where_its_numbers_are() -> Result<(), Failure> {
    let own = plan(
        "uncertainties = false\nscenario = { start_m = [0.5, 0, 0.25] }",
        1,
    )?;
    let paths: Vec<&str> = own.varied().iter().map(|own| own.path.as_str()).collect();
    assert_eq!(paths, ["start_m[0]", "start_m[2]"]);
    let drawn = own.draw(3);
    let [north, down] = drawn.values[..] else {
        return Err("two numbers".into());
    };
    let given = varied("uncertainties = false\nscenario = { start_m = [0.5, 0, 0.25] }");
    let expected = given.scenario_text.replace(
        "[0.0, 0.0, -10.0] #",
        &format!("[{north:?}, 0.0, {down:?}] #"),
    );
    assert_eq!(drawn.source.scenario_text, expected);
    // Nothing about the aircraft varies, so its controllers know it.
    assert_eq!(
        (
            drawn.source.airframe_text.as_str(),
            &drawn.source.design_text
        ),
        (QUAD, &None)
    );
    let same = plan("uncertainties = false\nscenario = { start_m = 0.5 }", 1)?;
    assert_eq!(same.varied().len(), 3);
    Ok(())
}

#[test]
fn a_symmetric_matrix_stays_symmetric() -> Result<(), Failure> {
    let text = format!(
        "{HOVER}[dispersions]\nairframe = {{ \"mass.inertia\" = [0.5, 0.1, 0.1, 0.1, 0.5, 0.1, 0.1, 0.1, 0.5] }}\n"
    );
    let plan = BatchPlan::new(source(&text, CRAZYFLIE), 1, None)?;
    assert_eq!(plan.varied()[1].path, "mass.inertia[0][1]");
    let drawn = plan.draw(1);
    let [xx, xy, xz, yx, yy, yz, zx, zy, zz] = drawn.values[..] else {
        return Err("nine numbers".into());
    };
    assert_eq!(
        [xy, xz, yz].map(f64::to_bits),
        [yx, zx, zy].map(f64::to_bits)
    );
    let z = [
        (xx - 16.655_602) / 0.5,
        xy / 0.1,
        xz / 0.1,
        (yy - 16.571_71) / 0.5,
        yz / 0.1,
        (zz - 29.261_652) / 0.5,
    ];
    for (index, one) in z.iter().enumerate() {
        assert!(
            z[index + 1..]
                .iter()
                .all(|other| (one - other).abs() > 1e-6),
            "{z:?}"
        );
    }
    assert!(drawn.source.load().is_ok());
    assert_eq!(drawn.source.design_text.as_deref(), Some(CRAZYFLIE));
    Ok(())
}

#[test]
fn what_cannot_vary_is_refused_at_its_place() {
    let cases = [
        (
            "airframe = { \"mass.cog\" = 1.0 }",
            "hover.toml: dispersions.airframe.\"mass.cog\": there is no mass.cog in quad.toml",
        ),
        (
            "airframe = { \"mass.components[99].mass\" = 1.0 }",
            "there is no mass.components[99].mass",
        ),
        (
            "airframe = { \"mass.components[x].mass\" = 1.0 }",
            "there is no mass.components[x].mass",
        ),
        (
            "airframe = { \"mass.components.mass\" = 1.0 }",
            "there is no mass.components.mass",
        ),
        (
            "scenario = { airframe = 1.0 }",
            "dispersions.scenario.airframe: only numbers vary, and airframe is not made of them",
        ),
        (
            "scenario = { start_m = [1.0, 2.0] }",
            "dispersions.scenario.start_m: start_m has 3 entries, and needs a standard deviation for each",
        ),
        (
            "scenario = { duration_s = -1 }",
            "dispersions.scenario.duration_s: a standard deviation is a finite number from 0 up",
        ),
        (
            "scenario = { start_m = [1.0, inf, 0.0] }",
            "a finite number from 0 up",
        ),
        (
            "scenario = { duration_s = \"long\" }",
            "a standard deviation, or a list with one for each entry",
        ),
        ("spread = 1", "spread"),
    ];
    for (dispersions, expected) in cases {
        let error = plan(dispersions, 1).expect_err(dispersions).to_string();
        assert!(error.contains(expected), "{error} for {dispersions}");
    }
}

/// `mjk run` says so too, where it can without the airframe.
#[test]
fn a_flight_on_its_own_checks_its_dispersions() {
    let text = varied("scenario = { duration_s = -1 }").scenario_text;
    assert!(Flyable::load("hover.toml", &text).is_err());
    let route = format!("{CROSSWIND}\n[dispersions]\nscenario = {{ duration_s = -1 }}\n");
    assert!(Flyable::load("route.toml", &route).is_err());
}

#[test]
fn a_batch_has_a_bounded_number_of_runs() {
    for runs in [0, MAX_RUNS + 1] {
        let error = plan("", runs).expect_err("the runs").to_string();
        assert!(
            error.contains("runs: a batch has from 1 to 100000 runs"),
            "{error}"
        );
    }
    assert_eq!(
        plan("", MAX_RUNS).map(|own| own.runs()).ok(),
        Some(MAX_RUNS)
    );
}

/// Numbers that make no file are the first run's that has them, whichever thread finds it.
#[test]
fn the_first_run_that_cannot_be_loaded_is_named() -> Result<(), Failure> {
    let plan = plan("airframe = { \"mass.components[1].mass\" = 300.0 }", 40)?;
    let index = number(&plan, "mass.components[1].mass")?.0;
    let first = (1..=40)
        .find(|run| plan.draw(*run).source.load().is_err())
        .ok_or("one")?;
    // Lighter than its other parts allow, or below zero.
    assert!(first > 1 && plan.draw(first).values[index] < 250.0);
    for threads in [1, 4] {
        let threads = NonZeroUsize::new(threads).ok_or("some")?;
        let Err(BatchError::Drawn { run, error }) = fly_batch(&plan, threads) else {
            return Err("a mass below zero".into());
        };
        assert_eq!(run, first);
        let told = BatchError::Drawn { run, error }.to_string();
        assert!(
            told.starts_with(&format!(
                "the numbers drawn for run {first} cannot be flown: quad.toml: "
            )),
            "{told}"
        );
    }
    Ok(())
}

/// The aircraft that flies, 50 g heavier than its controllers take it for, falls at first. One whose
/// controllers know does not.
#[test]
fn controllers_do_not_know_what_varied() -> Result<(), Failure> {
    let flyable = Flyable::load(
        "hover.toml",
        &HOVER
            .replace("speed_m_s = 3.0", "speed_m_s = 0.0")
            .replace("turbulence = { spectrum = \"dryden\" }\n", ""),
    )?;
    let airframe = load_airframe("quad.toml", QUAD)?.airframe;
    let heavier = QUAD.replacen("mass = { value = 350,", "mass = { value = 400,", 1);
    assert_ne!(heavier, QUAD);
    let heavier = load_airframe("quad.toml", &heavier)?.airframe;
    let (own_kg, design_kg) = (heavier.mass.mass_kg(), airframe.mass.mass_kg());
    assert!((own_kg - design_kg - 0.05).abs() < 1e-12);
    let falls = |craft: Craft<'_>| -> Result<f64, Failure> {
        let mut session = AnySession::new(&flyable, craft).map_err(|error| error.to_string())?;
        session.step(1).map_err(|error| error.to_string())?;
        let [_, _, _, _, _, _, v_down, ..] = session.snapshot();
        Ok(v_down / 1e-3)
    };
    let unknown = falls(Craft {
        airframe: &heavier,
        design: &airframe,
    })?;
    let expected = 9.806_65 * (1.0 - design_kg / own_kg);
    // The rotors' coefficients are found at the hover of the aircraft that they carry, so they give
    // 0.3 % more thrust under the heavier one.
    assert!(
        (unknown - expected).abs() < 0.08 * expected,
        "{unknown} for {expected}"
    );
    assert!(falls(Craft::from(&heavier))?.abs() < 0.02 * expected);
    assert!(falls(Craft::from(&airframe))?.abs() < 0.02 * expected);
    Ok(())
}

/// Percentiles of one run are the run, and those of three are its lowest, middle and highest.
#[test]
fn an_envelope_holds_every_run() -> Result<(), Failure> {
    let batch = plan(WINDS, 3)?;
    let summary = fly(&batch, 1)?;
    assert_eq!(summary.envelope.len(), 21);
    let mut sessions = Vec::new();
    for run in 1..=3 {
        let drawn = batch.draw(run);
        let loaded = drawn.source.load()?;
        let flyable = loaded.flyable.clone().seeded(Some(drawn.seed));
        sessions
            .push(AnySession::new(&flyable, loaded.craft()).map_err(|error| error.to_string())?);
    }
    let names: Vec<&str> = fields().map(|own| own.name).collect();
    for (row, tenths) in summary.envelope.iter().zip(0_u32..) {
        assert!((row.time_s - f64::from(tenths) / 10.0).abs() < 1e-12);
        for (quantity, found) in ENVELOPE.iter().zip(&row.quantities) {
            // The others are made of what the telemetry says.
            let Some(place) = names.iter().position(|name| *name == quantity.name) else {
                continue;
            };
            let mut each: Vec<f64> = sessions.iter().map(|own| own.snapshot()[place]).collect();
            each.sort_by(f64::total_cmp);
            let found = found.ok_or(quantity.name)?;
            let ends = [found[0], found[2], found[4]].map(f64::to_bits);
            assert_eq!(
                ends.to_vec(),
                each.iter().map(|own| own.to_bits()).collect::<Vec<_>>()
            );
        }
        for session in &mut sessions {
            session.step(100).map_err(|error| error.to_string())?;
        }
    }
    assert_eq!(
        names
            .iter()
            .filter(|name| ENVELOPE.iter().any(|own| own.name == **name))
            .count(),
        5
    );
    assert_eq!(
        PERCENTILES.map(f64::to_bits),
        [0.0_f64, 5.0, 50.0, 95.0, 100.0].map(f64::to_bits)
    );
    Ok(())
}

/// What the envelope works out from the velocity and the attitude.
#[test]
fn an_envelope_has_speeds_and_angles() -> Result<(), Failure> {
    let batch = plan(WINDS, 1)?;
    let summary = fly(&batch, 1)?;
    let drawn = batch.draw(1);
    let loaded = drawn.source.load()?;
    let flyable = loaded.flyable.clone().seeded(Some(drawn.seed));
    let mut session =
        AnySession::new(&flyable, loaded.craft()).map_err(|error| error.to_string())?;
    session.step(1500).map_err(|error| error.to_string())?;
    let [_, _, _, _, north, east, down, ..] = session.snapshot();
    let [roll, pitch, ..] = session.telemetry();
    let row = summary.envelope.get(15).ok_or("1.5 s")?;
    let expected = [(north * north + east * east).sqrt(), -down, roll, pitch];
    for (found, right) in row.quantities[3..7].iter().zip(expected) {
        let found = found.ok_or("a number")?;
        assert!(found.iter().all(|own| (own - right).abs() < 1e-12));
        assert!(right.abs() > 1e-6);
    }
    Ok(())
}

/// Assertions are counted run by run, and their worst values are the runs'.
#[test]
fn a_summary_counts_what_held() -> Result<(), Failure> {
    let summary = fly(&plan(WINDS, 12)?, 4)?;
    let [check] = summary.checks[..] else {
        return Err("one assertion".into());
    };
    let held = summary.runs.iter().filter(|own| own.passed()).count();
    assert!((1..12).contains(&held), "{held}");
    assert_eq!(
        (summary.passed, check.passed),
        (u32::try_from(held)?, u32::try_from(held)?)
    );
    let ended = summary
        .runs
        .iter()
        .filter_map(|own| own.ended.as_ref().ok());
    let worst: Vec<f64> = ended.map(|own| own.verdicts[0].worst).collect();
    let [least, .., most] = check.worst.ok_or("twelve flights")?;
    let bits = |own: f64| own.to_bits();
    assert_eq!(
        bits(least),
        bits(worst.iter().copied().fold(f64::INFINITY, f64::min))
    );
    assert_eq!(bits(most), bits(worst.iter().copied().fold(0.0, f64::max)));
    Ok(())
}

/// A route varies too: its autopilot was designed for the aircraft in the file. A run that cannot start,
/// here in a wind as fast as the aircraft, is an outcome of the batch and did not pass.
#[test]
fn a_route_that_cannot_be_flown_is_an_outcome() -> Result<(), Failure> {
    let short = CROSSWIND
        .replace("duration_s = 120.0", "duration_s = 1.0")
        .replace("speed_m_s = 6.0", "speed_m_s = 9.0")
        .replace("to_s = 30.0", "to_s = 1.0");
    let spread = "\n[dispersions.scenario]\n\"wind.speed_m_s\" = 2.9\n";
    let steady = short.replace("turbulence = { spectrum = \"dryden\" }", "");
    let plan = BatchPlan::new(source(&(steady + spread), X8), 30, None)?;
    assert_eq!(plan.varied().len(), 30);
    let summary = fly(&plan, 4)?;
    let speed = number(&plan, "wind.speed_m_s")?.0;
    let mut outblown = 0;
    for own in &summary.runs {
        if own.values[speed].abs() < 12.8 {
            assert!(own.ended.is_ok(), "{own:?}");
            continue;
        }
        if own.values[speed].abs() > 13.0 {
            assert!(matches!(own.ended, Err(FlyError::Outblown { .. })) && !own.passed());
            outblown += 1;
        }
    }
    assert!(outblown > 0);
    let north = summary.envelope.first().ok_or("a start")?.quantities[0].ok_or("the flown")?;
    assert!(north.iter().all(|own| own.abs() < 1e-12));
    Ok(())
}
