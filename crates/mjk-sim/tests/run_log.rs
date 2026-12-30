//! Recorded runs (#17, #28): a record of the reference scenario holds its inputs, fingerprints
//! and state log, and a record of a scenario file holds the scenario and airframe it flew;
//! replaying either reproduces every sample to the bit; and any change to the record is found at
//! the first tick it affects, or rejected with the field at fault.

use mjk_control::multirotor::{PilotCommand, Sticks};
use mjk_core::EngineError;
use mjk_math::Vec3;
use mjk_sim::config::load_airframe;
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::log::{LogError, Sample};
use mjk_sim::run_log::{
    Divergence, FORMAT_VERSION, LoggedCommand, LoggedSticks, REFERENCE, RecordScenarioError,
    ReplayError, ReplayReport, RunLog, ScenarioSource, hex, record_reference, record_scenario,
    record_session, replay_run, watch_run,
};
use mjk_sim::scenario::FlyError;
use mjk_sim::validation::determinism::{
    CHANNELS, MASTER_SEED, PHYSICS_HZ, SAMPLE_HZ, ScenarioError, TICKS, determinism_study,
};

fn recorded() -> Result<RunLog, ScenarioError> {
    record_reference(MASTER_SEED)
}

/// Records the reference run, applies `change` to the record, and replays it.
fn replay_after(change: impl FnOnce(&mut RunLog)) -> Option<Result<ReplayReport, ReplayError>> {
    let mut log = recorded().ok()?;
    change(&mut log);
    Some(replay_run("run.json", &log))
}

/// Where the changed record's replay first differs from it, if anywhere.
fn divergence_after(change: impl FnOnce(&mut RunLog)) -> Option<Divergence> {
    replay_after(change)?.ok()?.divergence
}

/// The field and message with which the changed record is refused, if it is.
fn refusal_after(change: impl FnOnce(&mut RunLog)) -> Option<(String, String)> {
    match replay_after(change)? {
        Err(ReplayError::Log(EngineError::Config { path, reason, .. })) => {
            Some((path.to_string(), reason))
        }
        _ => None,
    }
}

/// A change to a record.
type Change = fn(&mut RunLog);

fn refusal(field: &str, reason: &str) -> (String, String) {
    (field.to_owned(), reason.to_owned())
}

#[test]
fn a_record_holds_the_header_inputs_fingerprints_and_state_log() {
    let log = recorded().expect("the reference scenario runs");
    assert_eq!(log.format_version, FORMAT_VERSION);
    assert_eq!(log.scenario, REFERENCE);
    assert_eq!(
        (log.seed, log.physics_hz, log.ticks, log.sample_hz),
        (MASTER_SEED, PHYSICS_HZ, TICKS, SAMPLE_HZ)
    );
    assert_eq!(log.inputs.len(), 20);
    assert_eq!(log.inputs[1].tick, 500);
    assert_eq!(log.checkpoints.len(), 11);
    assert_eq!(log.checkpoints[10].tick, TICKS);
    let (study, _) = determinism_study().expect("the study runs");
    assert_eq!(log.final_hash, hex(study.final_hash));
    assert_eq!(log.checkpoints[3].hash, hex(study.checkpoints[3].hash));
    assert_eq!(log.channels.len(), CHANNELS.len());
    for (channel, expected) in log.channels.iter().zip(CHANNELS) {
        assert_eq!(
            (channel.name.as_str(), channel.unit.as_str()),
            (expected.name, expected.unit)
        );
        assert_eq!(channel.values.len(), 1001);
    }
    // Tick 0 is the initial state: at rest 10 m up, spinning.
    let first: Vec<f64> = log.channels.iter().map(|c| c.values[0].0).collect();
    assert_eq!(first[0..4], [0.0, 0.0, 0.0, -10.0]);
    assert_eq!(first[11..14], [0.4, -0.3, 1.5]);
    assert_eq!(log.channels[0].values[1000], Sample(10.0));
}

#[test]
fn fingerprints_are_sixteen_hexadecimal_digits() {
    assert_eq!(hex(0xba), "00000000000000ba");
    assert_eq!(hex(u64::MAX), "ffffffffffffffff");
}

#[test]
fn another_seed_records_another_run() {
    let other = record_reference(MASTER_SEED + 1).expect("runs");
    let reference = recorded().expect("runs");
    assert_eq!(other.seed, MASTER_SEED + 1);
    assert_ne!(other.final_hash, reference.final_hash);
}

#[test]
fn a_replay_reproduces_its_record_to_the_bit() {
    let report = replay_after(|_| {}).expect("records").expect("replays");
    assert_eq!(
        report,
        ReplayReport {
            ticks: TICKS,
            checkpoints: 11,
            samples: 14 * 1001,
            divergence: None,
        }
    );
}

#[test]
fn a_changed_input_is_found_at_the_first_sample_after_it() {
    let divergence = divergence_after(|log| {
        if let LoggedCommand::Reference { thrust_n, .. } = &mut log.inputs[1].command {
            *thrust_n *= 1.0 + 1e-9;
        }
    });
    assert!(
        matches!(&divergence, Some(Divergence::Sample { tick: 510, channel, .. }) if channel == "north"),
        "{divergence:?}"
    );
}

#[test]
fn a_changed_sample_is_found_at_its_tick() {
    let reference = recorded().expect("runs");
    let divergence = divergence_after(|log| log.channels[3].values[700] = Sample(1.5));
    let expected = Divergence::Sample {
        tick: 7000,
        channel: "down".to_owned(),
        recorded: 1.5,
        replayed: reference.channels[3].values[700].0,
    };
    assert_eq!(divergence, Some(expected));
}

#[test]
fn a_nan_sample_differs_from_a_number() {
    let divergence = divergence_after(|log| log.channels[13].values[2] = Sample(f64::NAN));
    assert_eq!(divergence.map(|d| d.tick()), Some(20));
}

#[test]
fn a_changed_checkpoint_or_final_fingerprint_is_found() {
    let checkpoint = divergence_after(|log| log.checkpoints[3].hash = hex(0x0123_4567_89ab_cdef));
    assert!(
        matches!(
            checkpoint,
            Some(Divergence::Checkpoint {
                tick: 3000,
                recorded: 0x0123_4567_89ab_cdef,
                ..
            })
        ),
        "{checkpoint:?}"
    );
    let last = divergence_after(|log| log.final_hash = hex(7));
    assert!(
        matches!(
            last,
            Some(Divergence::Final {
                tick: TICKS,
                recorded: 7,
                ..
            })
        ),
        "{last:?}"
    );
}

#[test]
fn the_earliest_difference_is_reported_and_a_sample_wins_a_tie() {
    let checkpoint_first = divergence_after(|log| {
        log.channels[1].values[900] = Sample(0.0);
        log.checkpoints[3].hash = hex(1);
    });
    assert!(
        matches!(
            checkpoint_first,
            Some(Divergence::Checkpoint { tick: 3000, .. })
        ),
        "{checkpoint_first:?}"
    );
    let tie = divergence_after(|log| {
        log.channels[5].values[100] = Sample(0.0);
        log.checkpoints[1].hash = hex(1);
    });
    assert!(
        matches!(tie, Some(Divergence::Sample { tick: 1000, .. })),
        "{tie:?}"
    );
    let at_the_end = divergence_after(|log| {
        log.channels[2].values[1000] = Sample(0.0);
        log.final_hash = hex(1);
    });
    assert!(
        matches!(at_the_end, Some(Divergence::Sample { tick: 10_000, .. })),
        "{at_the_end:?}"
    );
}

#[test]
fn divergences_explain_themselves() {
    let sample = Divergence::Sample {
        tick: 510,
        channel: "north".to_owned(),
        recorded: 0.25,
        replayed: f64::NAN,
    };
    assert_eq!(
        sample.to_string(),
        "tick 510: north was 0.25 and is NaN on replay"
    );
    let checkpoint = Divergence::Checkpoint {
        tick: 3000,
        recorded: 1,
        replayed: 0xff,
    };
    assert_eq!(
        checkpoint.to_string(),
        "tick 3000: the checkpoint fingerprint was 0000000000000001 and is 00000000000000ff on \
         replay"
    );
    let last = Divergence::Final {
        tick: 10_000,
        recorded: 2,
        replayed: 3,
    };
    assert_eq!(
        last.to_string(),
        "tick 10000: the final fingerprint was 0000000000000002 and is 0000000000000003 on replay"
    );
    assert_eq!(last.tick(), 10_000);
    assert_eq!(checkpoint.tick(), 3000);
}

#[test]
fn a_run_this_build_cannot_fly_is_refused_with_the_field_at_fault() {
    let cases: [(&str, &str, Change); 5] = [
        ("format_version", "3; found 4", |log| log.format_version = 4),
        ("scenario", "reference; found hover", |log| {
            log.scenario = "hover".to_owned();
        }),
        ("physics_hz", "1000; found 500", |log| log.physics_hz = 500),
        ("ticks", "10000; found 9999", |log| log.ticks = 9999),
        ("sample_hz", "100; found 50", |log| log.sample_hz = 50),
    ];
    for (field, values, change) in cases {
        assert_eq!(
            refusal_after(change),
            Some(refusal(field, &format!("this build replays only {values}")))
        );
    }
}

#[test]
fn other_channels_are_refused() {
    assert_eq!(
        refusal_after(|log| {
            log.channels.pop();
        }),
        Some(refusal("channels", "a run logs 14 channels; found 13"))
    );
    assert_eq!(
        refusal_after(|log| log.channels[4].name = "speed".to_owned()),
        Some(refusal(
            "channels[4]",
            "expected channel `velocity_north` with its unit here"
        ))
    );
    assert_eq!(
        refusal_after(|log| log.channels[0].unit = "ms".to_owned()),
        Some(refusal(
            "channels[0]",
            "expected channel `time` with its unit here"
        ))
    );
}

#[test]
fn a_truncated_record_is_refused_rather_than_called_a_divergence() {
    assert_eq!(
        refusal_after(|log| {
            log.checkpoints.pop();
        }),
        Some(refusal(
            "checkpoints",
            "the run takes 11 checkpoints; found 10"
        ))
    );
    assert_eq!(
        refusal_after(|log| {
            log.channels[6].values.pop();
        }),
        Some(refusal(
            "channels[6].values",
            "the run logs 1001 samples per channel"
        ))
    );
}

#[test]
fn malformed_fingerprints_are_refused() {
    for bad in [
        "abc",
        "0123456789abcdef0",
        "+123456789abcdef",
        "0123456789abcdeg",
    ] {
        assert_eq!(
            refusal_after(|log| log.checkpoints[2].hash = bad.to_owned()),
            Some(refusal(
                "checkpoints[2].hash",
                &format!("a fingerprint is 16 hexadecimal digits; found \"{bad}\"")
            ))
        );
    }
    assert_eq!(
        refusal_after(|log| log.final_hash = "x".to_owned()).map(|(field, _)| field),
        Some("final_hash".to_owned())
    );
    let upper = divergence_after(|log| log.final_hash = log.final_hash.to_uppercase());
    assert_eq!(upper, None, "upper-case digits are the same fingerprint");
}

#[test]
fn inputs_out_of_order_are_refused() {
    let (field, reason) = refusal_after(|log| log.inputs[5].tick = 100).expect("refused");
    assert_eq!(field, "inputs[5].tick");
    assert!(
        reason.contains("tick 100 comes before tick 2000"),
        "{reason}"
    );
}

#[test]
fn replay_errors_explain_themselves() {
    let error = replay_after(|log| log.ticks = 1)
        .expect("records")
        .expect_err("refused");
    assert_eq!(
        error.to_string(),
        "run.json: ticks: this build replays only 10000; found 1"
    );
    let scenario = ReplayError::Scenario(ScenarioError::Log(LogError::Full { capacity: 3 }));
    assert_eq!(
        scenario.to_string(),
        "the scenario's state log is too small: the log is full at 3 rows; size it for the whole \
         run"
    );
}

#[test]
fn an_older_record_is_refused_with_a_way_forward() {
    assert_eq!(
        refusal_after(|log| log.format_version = 2),
        Some(refusal(
            "format_version",
            "format version 2 is no longer replayed; record the run again"
        ))
    );
    assert_eq!(FORMAT_VERSION, 3);
}

#[test]
fn a_reference_record_has_no_source() {
    assert_eq!(recorded().map(|log| log.source).ok(), Some(None));
}

/// The example quadrotor.
const AIRFRAME: &str = include_str!("../../../airframes/example-quadrotor.toml");

/// A one-second hold at 5 m, pushed east at half a second.
const SCENARIO: &str = "\
schema_version = 1
kind = \"scenario\"
name = \"pushed\"
airframe = \"quad.toml\"
rotor_model = \"coefficients\"
duration_s = 1.0
start_m = [0.0, 0.0, -5.0]
cruise_m_s = 2.0
[[mission]]
hold = { duration_s = 1.0 }
[[events]]
push = { time_s = 0.5, velocity_m_s = [0.0, 1.0, 0.0] }
[[assertions]]
position = { at_m = [0.0, 0.0, -5.0], max_m = 0.05 }
";

fn source(scenario_text: &str) -> ScenarioSource {
    ScenarioSource {
        scenario_file: "pushed.toml".to_owned(),
        scenario_text: scenario_text.to_owned(),
        airframe_file: "quad.toml".to_owned(),
        airframe_text: AIRFRAME.to_owned(),
        design_text: None,
        terrain: None,
    }
}

/// The scenario's record, with `change` applied, replayed.
fn scenario_replay_after(
    change: impl FnOnce(&mut RunLog),
) -> Option<Result<ReplayReport, ReplayError>> {
    let mut log = record_scenario(&source(SCENARIO), None).ok()?.log;
    change(&mut log);
    Some(replay_run("run.json", &log))
}

fn scenario_refusal_after(change: impl FnOnce(&mut RunLog)) -> Option<(String, String)> {
    match scenario_replay_after(change)? {
        Err(ReplayError::Log(EngineError::Config { path, reason, .. })) => {
            Some((path.to_string(), reason))
        }
        _ => None,
    }
}

#[test]
fn a_scenario_record_holds_its_source_and_its_verdicts() {
    let record = record_scenario(&source(SCENARIO), None).expect("records");
    let log = &record.log;
    assert_eq!(log.format_version, FORMAT_VERSION);
    assert_eq!(log.scenario, "pushed");
    assert_eq!(log.seed, MASTER_SEED);
    assert_eq!(
        (log.physics_hz, log.ticks, log.sample_hz),
        (PHYSICS_HZ, 1000, SAMPLE_HZ)
    );
    assert_eq!(log.source, Some(source(SCENARIO)));
    assert!(log.inputs.is_empty());
    assert_eq!(log.checkpoints.len(), 2);
    assert_eq!(log.channels.len(), CHANNELS.len());
    assert_eq!(record.verdicts.len(), 1);
    let seeded = record_scenario(&source(SCENARIO), Some(99)).expect("records");
    assert_eq!(seeded.log.seed, 99);
    let own = SCENARIO.replacen("duration_s = 1.0", "seed = 5\nduration_s = 1.0", 1);
    let reseeded = record_scenario(&source(&own), None).expect("records");
    assert_eq!(reseeded.log.seed, 5);
}

const TURBULENCE: &str = "\n[wind]\nspeed_m_s = 6.0\nfrom_deg = 90.0\n\
    turbulence = { spectrum = \"dryden\" }\n";

/// The final fingerprint of `text` flown with `seed`, once its log has replayed to the bit.
fn seeded_flight(text: &str, seed: Option<u64>) -> Result<String, String> {
    let record = record_scenario(&source(text), seed).map_err(|error| error.to_string())?;
    let log = record.log;
    let report = replay_run("run.json", &log).map_err(|error| error.to_string())?;
    assert_eq!(report.divergence, None);
    Ok(log.final_hash)
}

/// The seed is flown and not only written down, and a log is flown again with its own.
#[test]
fn the_seed_sets_the_turbulence_of_a_scenario_and_of_its_replay() -> Result<(), String> {
    let windy = format!("{SCENARIO}{TURBULENCE}");
    let own = windy.replacen("duration_s = 1.0", "seed = 5\nduration_s = 1.0", 1);
    let five = seeded_flight(&windy, Some(5))?;
    assert_eq!(seeded_flight(&own, None)?, five);
    assert_ne!(seeded_flight(&windy, None)?, five);
    assert_ne!(seeded_flight(&own, Some(6))?, five);
    let record = record_scenario(&source(&windy), Some(5)).map_err(|error| error.to_string())?;
    let mut log = record.log;
    log.seed = 6;
    let report = replay_run("run.json", &log).map_err(|error| error.to_string())?;
    assert!(report.divergence.is_some());
    Ok(())
}

#[test]
fn a_scenario_record_replays_to_the_bit_and_a_change_is_found() {
    let report = scenario_replay_after(|_| {})
        .expect("records")
        .expect("replays");
    assert_eq!(report.divergence, None);
    assert_eq!(
        (report.ticks, report.checkpoints, report.samples),
        (1000, 2, 101 * 14)
    );
    let reseeded = scenario_replay_after(|log| log.seed = 99).expect("records");
    assert_eq!(reseeded.expect("replays").divergence, None);
    let pushed_harder = scenario_replay_after(|log| {
        if let Some(source) = &mut log.source {
            source.scenario_text = source
                .scenario_text
                .replace("[0.0, 1.0, 0.0]", "[0.0, 2.0, 0.0]");
        }
    })
    .expect("records")
    .expect("replays");
    let divergence = pushed_harder.divergence.expect("diverges");
    assert_eq!(divergence.tick(), 500, "{divergence}");
}

#[test]
fn a_scenario_record_that_does_not_match_its_source_is_refused() {
    let cases: [(&str, &str, Change); 3] = [
        (
            "scenario",
            "the scenario in the log is named \"pushed\"; found \"hover\"",
            |log| {
                log.scenario = "hover".to_owned();
            },
        ),
        (
            "ticks",
            "the scenario in the log takes 1000 ticks; found 999",
            |log| log.ticks = 999,
        ),
        (
            "inputs[0].command",
            "this scenario takes other commands",
            |log| {
                log.inputs = recorded()
                    .map(|reference| reference.inputs)
                    .unwrap_or_default();
                log.inputs.truncate(1);
            },
        ),
    ];
    for (field, reason, change) in cases {
        assert_eq!(scenario_refusal_after(change), Some(refusal(field, reason)));
    }
}

#[test]
fn an_embedded_file_that_does_not_load_is_refused_naming_it() {
    let broken = scenario_replay_after(|log| {
        if let Some(source) = &mut log.source {
            source.airframe_text = source
                .airframe_text
                .replace("kind = \"airframe\"", "kind = \"x\"");
        }
    })
    .expect("records");
    let airframe_error = broken.err().map(|error| error.to_string());
    assert!(
        airframe_error.as_deref().is_some_and(
            |message| message.starts_with("quad.toml in run.json: kind: expected \"airframe\"")
        ),
        "{airframe_error:?}"
    );
    let unplanned = scenario_replay_after(|log| {
        if let Some(source) = &mut log.source {
            source.scenario_text =
                source
                    .scenario_text
                    .replacen("duration_s = 1.0", "duration_s = 0.5", 1);
        }
    })
    .expect("records");
    let scenario_error = unplanned.err().map(|error| error.to_string());
    assert!(
        scenario_error
            .as_deref()
            .is_some_and(|message| message.starts_with("pushed.toml in run.json: duration_s: ")),
        "{scenario_error:?}"
    );
}

#[test]
fn recording_errors_explain_themselves() {
    let mut unplanned = source(SCENARIO);
    unplanned.scenario_text = SCENARIO.replacen("duration_s = 1.0", "duration_s = 0.5", 1);
    let config = record_scenario(&unplanned, None)
        .err()
        .map(|error| error.to_string());
    assert!(
        config
            .as_deref()
            .is_some_and(|message| message.starts_with("pushed.toml: duration_s: ")),
        "{config:?}"
    );
    assert_eq!(
        RecordScenarioError::Fly(FlyError::Rotors { found: 6 }).to_string(),
        "scenarios fly quadrotors only so far; the airframe has 6 rotors"
    );
}

#[test]
fn a_scenario_that_cannot_be_flown_is_an_error() {
    let mut tricopter = AIRFRAME.to_owned();
    let last_rotor = tricopter.rfind("[[rotors]]").unwrap_or(0);
    let after = tricopter
        .get(last_rotor..)
        .and_then(|rest| rest.find("\n\n"))
        .map_or(last_rotor, |end| last_rotor + end);
    tricopter.replace_range(last_rotor..after, "");
    let mut three = source(SCENARIO);
    three.airframe_text = tricopter;
    match record_scenario(&three, None) {
        Err(RecordScenarioError::Fly(FlyError::Rotors { found: 3 })) => {}
        Err(other) => panic!("refused otherwise: {other}"),
        Ok(_) => panic!("a tricopter flew"),
    }
    let mut log = record_scenario(&source(SCENARIO), None)
        .expect("records")
        .log;
    log.source = Some(three);
    let replay = replay_run("run.json", &log);
    assert!(
        matches!(replay, Err(ReplayError::Fly(FlyError::Rotors { found: 3 }))),
        "{replay:?}"
    );
    let error = replay.err().map(|error| error.to_string());
    assert_eq!(
        error.as_deref(),
        Some("scenarios fly quadrotors only so far; the airframe has 3 rotors")
    );
}

/// The pushed scenario, made 5 s long, flown by hand through every mode for `ticks`.
fn piloted(ticks: u32) -> Option<RunLog> {
    let long = source(&SCENARIO.replacen("duration_s = 1.0", "duration_s = 5.0", 1));
    let flyable = Flyable::load(&long.scenario_file, &long.scenario_text).ok()?;
    let airframe = load_airframe(&long.airframe_file, &long.airframe_text).ok()?;
    let mut session = AnySession::new(&flyable, &airframe.airframe).ok()?;
    let sticks = Sticks {
        roll: 0.3,
        pitch: -0.4,
        yaw: 0.5,
        throttle: 0.1,
    };
    let acro = PilotCommand::Acro {
        rates_rad_s: Vec3::new(0.2, 0.1, -0.3),
        throttle: 0.2,
    };
    let commands = [
        PilotCommand::Position(sticks),
        PilotCommand::Altitude(sticks),
        PilotCommand::Angle(sticks),
        acro,
    ];
    for command in commands {
        session.command(command).ok()?;
        session.step(ticks / 4).ok()?;
    }
    Some(record_session(&long, &flyable, &session))
}

fn piloted_refusal_after(change: impl FnOnce(&mut RunLog)) -> Option<(String, String)> {
    let mut log = piloted(1000)?;
    change(&mut log);
    match replay_run("run.json", &log) {
        Err(ReplayError::Log(EngineError::Config { path, reason, .. })) => {
            Some((path.to_string(), reason))
        }
        _ => None,
    }
}

#[test]
fn a_piloted_record_holds_the_commands_and_ends_where_the_flight_did() {
    let log = piloted(1700).expect("flies");
    assert_eq!((log.scenario.as_str(), log.ticks), ("pushed", 1700));
    assert_eq!(log.seed, MASTER_SEED);
    let sticks = LoggedSticks {
        roll: 0.3,
        pitch: -0.4,
        yaw: 0.5,
        throttle: 0.1,
    };
    let inputs: Vec<_> = log
        .inputs
        .iter()
        .map(|input| (input.tick, input.command))
        .collect();
    let acro = LoggedCommand::Acro {
        rates_rad_s: [0.2, 0.1, -0.3],
        throttle: 0.2,
    };
    assert_eq!(
        inputs,
        [
            (0, LoggedCommand::Position(sticks)),
            (440, LoggedCommand::Altitude(sticks)),
            (860, LoggedCommand::Angle(sticks)),
            (1280, acro),
        ]
    );
    let checkpoints: Vec<u64> = log.checkpoints.iter().map(|point| point.tick).collect();
    assert_eq!(checkpoints, [0, 1000]);
    assert_eq!(log.channels[0].values.len(), 171);
}

#[test]
fn a_piloted_record_replays_to_the_bit() {
    let log = piloted(1700).expect("flies");
    let report = replay_run("run.json", &log).expect("replays");
    assert_eq!(
        report,
        ReplayReport {
            ticks: 1700,
            checkpoints: 2,
            samples: 14 * 171,
            divergence: None,
        }
    );
}

#[test]
fn a_changed_command_is_found_even_if_the_flight_then_ends_at_another_time() {
    let mut log = piloted(1700).expect("flies");
    if let LoggedCommand::Altitude(sticks) = &mut log.inputs[1].command {
        sticks.roll = 0.31;
    }
    let report = replay_run("run.json", &log).expect("replays");
    let divergence = report.divergence.expect("diverges");
    assert!(
        (441..=460).contains(&divergence.tick()),
        "found at {divergence}"
    );
    let mut falling = piloted(3000).expect("flies");
    falling.inputs[1].command = LoggedCommand::Angle(LoggedSticks {
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        throttle: -1.0,
    });
    let fallen = replay_run("run.json", &falling).expect("replays");
    let fall = fallen.divergence.expect("diverges");
    assert!((751..800).contains(&fall.tick()), "found at {fall}");
}

#[test]
fn commands_a_pilot_cannot_give_are_refused_naming_them() {
    let range = piloted_refusal_after(|log| {
        if let LoggedCommand::Position(sticks) = &mut log.inputs[0].command {
            sticks.yaw = 1.5;
        }
    });
    assert_eq!(
        range,
        Some(refusal(
            "inputs[0].command",
            "yaw must be from -1 to 1; found 1.5"
        ))
    );
    let order = piloted_refusal_after(|log| log.inputs[2].tick = 3);
    assert_eq!(
        order.map(|(field, _)| field),
        Some("inputs[2].tick".to_owned())
    );
    let long = piloted_refusal_after(|log| log.ticks = 5001);
    assert_eq!(
        long,
        Some(refusal(
            "ticks",
            "the scenario in the log takes 5000 ticks; found 5001"
        ))
    );
    let none = piloted_refusal_after(|log| log.inputs.clear());
    assert_eq!(none.map(|(field, _)| field), Some("ticks".to_owned()));
}

#[test]
fn the_reference_scenario_takes_no_pilots_commands() {
    assert_eq!(
        refusal_after(|log| {
            log.inputs[3].command = LoggedCommand::Angle(LoggedSticks {
                roll: 0.0,
                pitch: 0.0,
                yaw: 0.0,
                throttle: 0.0,
            });
        }),
        Some(refusal(
            "inputs[3].command",
            "this scenario takes other commands"
        ))
    );
}

/// The refusal of `log` when it is to be watched.
fn unwatchable(log: &RunLog) -> Option<(String, String)> {
    match watch_run("run.json", log, &mut |_| {}) {
        Err(ReplayError::Log(EngineError::Config { path, reason, .. })) => {
            Some((path.to_string(), reason))
        }
        _ => None,
    }
}

#[test]
fn a_piloted_run_is_watched_at_every_tick_as_it_was_flown() {
    let log = piloted(1000).expect("flies");
    let mut rows = Vec::new();
    let watched = watch_run("run.json", &log, &mut |session| {
        rows.push(session.snapshot());
    });
    assert!(watched.is_ok());
    assert_eq!(rows.len(), 1001);
    for (row, snapshot) in rows.iter().step_by(10).enumerate() {
        let logged = log.channels.iter().map(|channel| channel.values[row]);
        let seen = snapshot.iter().map(|value| Sample(*value));
        assert!(logged.eq(seen.take(CHANNELS.len())), "row {row}");
    }
}

#[test]
fn a_run_that_does_not_end_as_recorded_is_not_watched() {
    let mut log = piloted(1000).expect("flies");
    let ended = log.final_hash.clone();
    log.final_hash = hex(0);
    let (field, reason) = unwatchable(&log).expect("refused");
    assert_eq!(field, "final_hash");
    assert!(reason.contains(&hex(0)) && reason.contains(&ended));
    assert!(reason.contains("`mjk replay` finds where they part"));
    log.final_hash = ended;
    log.format_version += 1;
    let refused = unwatchable(&log).map(|(own, _)| own);
    assert_eq!(refused.as_deref(), Some("format_version"));
}

#[test]
fn the_reference_run_has_no_vehicle_to_watch() {
    let log = recorded().expect("the reference scenario runs");
    let wanted = refusal("scenario", "reference has no vehicle to watch");
    assert_eq!(unwatchable(&log), Some(wanted));
}
