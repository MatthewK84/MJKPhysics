//! Both fixed-wing aircraft under their inner loops (#49): steps of attitude, the envelope, a
//! pilot's modes, and the gains against the linear model they come from.

use mjk_control::fixed_wing::{
    AttitudeDemand, WingFeedback, WingGains, WingPilot, WingPilotCommand, WingState,
};
use mjk_control::multirotor::Sticks;
use mjk_core::EngineError;
use mjk_dynamics::{Rkmk4, World};
use mjk_env::Air;
use mjk_math::state_hash;
use mjk_sim::analysis::{
    ADDED_DAMPING_PER_S, INTEGRAL_PER_S, StateName, TrimTarget, design, linearize, trim,
};
use mjk_sim::config::{load_airframe, sea_level};
use mjk_sim::flight::fixed_wing::{
    FixedWingPlant, PropulsorChoice, WING_HZ, WingFlight, WingMode, wing_state,
};

const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const HZ: u32 = 1000;

/// The X8's supply, and a battery to fly it on instead.
const SUPPLY: &str = "[supply]\nvoltage = { value = 15.8, unit = \"V\", source = \"low-hansen\", uncertainty = 0.6 }\n";
const BATTERY: &str = r#"[battery]
cells = { value = 4, unit = "1", source = "gryte" }
capacity = { value = 5000, unit = "mAh", source = "gryte" }
cell_resistance = { value = 5, unit = "mohm", source = "gryte" }
cutoff_voltage = { value = 3.6, unit = "V", source = "gryte" }
ocv = [
{ soc = { value = 0, unit = "1", source = "gryte" }, voltage = { value = 3.0, unit = "V", source = "gryte" } },
{ soc = { value = 1, unit = "1", source = "gryte" }, voltage = { value = 4.2, unit = "V", source = "gryte" } },
]
"#;

type Failure = Box<dyn std::error::Error>;
type Flown = World<WingFlight, Rkmk4>;
type Asks = fn(Sticks) -> WingPilotCommand;

fn plant(text: &str) -> Result<FixedWingPlant, Failure> {
    let airframe = load_airframe("test.toml", text)?.airframe;
    let air = Air {
        density_kg_m3: 1.2,
        ..sea_level()
    };
    let choice = PropulsorChoice::default();
    Ok(FixedWingPlant::from_airframe(&airframe, choice, air, HZ)?)
}

const fn level(airspeed_m_s: f64) -> TrimTarget {
    TrimTarget {
        airspeed_m_s,
        climb_rad: 0.0,
        turn_radius_m: None,
    }
}

/// The aircraft of `text` in level flight at `airspeed_m_s`, with gains for `designed_m_s`.
fn flown(text: &str, designed_m_s: f64, airspeed_m_s: f64) -> Result<(Flown, WingGains), Failure> {
    let aircraft = plant(text)?;
    let gains = design(&aircraft, designed_m_s)?;
    let start = trim(&aircraft, level(airspeed_m_s))?;
    let hold = AttitudeDemand {
        pitch_rad: start.attitude.pitch_rad,
        throttle: start.controls.throttle,
        ..AttitudeDemand::default()
    };
    let model = WingFlight::new(aircraft, gains, WingMode::Attitude(hold), HZ)
        .map_err(|error| format!("{error:?}"))?;
    let world = World::new(model, Rkmk4, start.state, HZ).map_err(|error| format!("{error:?}"))?;
    Ok((world, gains))
}

fn now(world: &Flown) -> Result<WingState, Failure> {
    Ok(wing_state(world.model().plant(), world.current()).ok_or("a state")?)
}

/// Flies for `time_s`; the state every 10 ms.
fn record(world: &mut Flown, time_s: f64) -> Result<Vec<WingState>, Failure> {
    let mut found = Vec::new();
    let end = world.clock().time_s() + time_s - 1e-9;
    for _ in 0..100_000 {
        if world.clock().time_s() >= end {
            break;
        }
        (0..10).for_each(|_| world.step());
        found.push(now(world)?);
    }
    Ok(found)
}

/// The largest of `values`, or not a number if one is not.
fn most(values: impl Iterator<Item = f64>) -> f64 {
    values.fold(f64::NEG_INFINITY, |largest, value| {
        if value > largest || value.is_nan() {
            value
        } else {
            largest
        }
    })
}

/// Rolls to 30° and pitches up 0.1 rad, one after the other: both settle in three seconds, neither
/// overshoots by more than a tenth, and the other angle moves by less than 3.5°. At the airspeed
/// of the gains and away from it.
#[test]
fn steps_of_attitude_settle() -> Result<(), Failure> {
    for (text, designed, airspeed) in [
        (X8, 18.0, 18.0),
        (X8, 18.0, 15.0),
        (X8, 18.0, 21.0),
        (AEROSONDE, 25.0, 25.0),
        (AEROSONDE, 25.0, 19.0),
        (AEROSONDE, 25.0, 31.0),
    ] {
        let (mut world, _) = flown(text, designed, airspeed)?;
        let WingMode::Attitude(hold) = *world.model().mode() else {
            return Err("an attitude".into());
        };
        let bank = 30.0_f64.to_radians();
        let rolled = AttitudeDemand {
            roll_rad: bank,
            ..hold
        };
        world.model_mut().set_mode(WingMode::Attitude(rolled));
        let turn = record(&mut world, 4.0)?;
        let over = most(turn.iter().map(|state| state.roll_rad)) - bank;
        let late = turn.iter().skip(300);
        let left = most(late.map(|state| (state.roll_rad - bank).abs()));
        let nose = most(turn.iter().map(|s| (s.pitch_rad - hold.pitch_rad).abs()));
        assert!(over < 0.1 * bank, "{airspeed}: overshot by {over}");
        assert!(left < 0.01 && nose < 0.061, "{airspeed}: {left}, {nose}");

        let lifted = AttitudeDemand {
            pitch_rad: hold.pitch_rad + 0.1,
            ..hold
        };
        world.model_mut().set_mode(WingMode::Attitude(hold));
        record(&mut world, 4.0)?;
        world.model_mut().set_mode(WingMode::Attitude(lifted));
        let climb = record(&mut world, 3.0)?;
        let top = most(climb.iter().map(|state| state.pitch_rad)) - lifted.pitch_rad;
        let end = climb.last().ok_or("a state")?;
        let gap = (end.pitch_rad - lifted.pitch_rad).abs();
        assert!(top < 0.01 && gap < 0.012, "{airspeed}: {top}, {gap}");
        assert!(end.roll_rad.abs() < 0.01, "{airspeed}: {end:?}");
    }
    Ok(())
}

/// The rudder keeps the Aerosonde's turn coordinated; the X8, without one, slips.
#[test]
fn a_rudder_coordinates_the_turn() -> Result<(), Failure> {
    let mut slips = Vec::new();
    for (text, airspeed) in [(AEROSONDE, 25.0), (X8, 18.0)] {
        let (mut world, gains) = flown(text, airspeed, airspeed)?;
        let WingMode::Attitude(hold) = *world.model().mode() else {
            return Err("an attitude".into());
        };
        let turning = AttitudeDemand {
            roll_rad: 0.5,
            ..hold
        };
        world.model_mut().set_mode(WingMode::Attitude(turning));
        record(&mut world, 8.0)?;
        let state = now(&world)?;
        slips.push((gains.yaw.is_some(), state.beta_rad.abs() < 0.003));
        let turn_rate = state.omega_b.norm();
        let wanted = gains.gravity_m_s2 * libm::tan(0.5) / state.airspeed_m_s;
        assert!((turn_rate / wanted - 1.0).abs() < 0.05, "{turn_rate}");
    }
    assert_eq!(slips, [(true, true), (false, false)]);
    Ok(())
}

/// Full back stick without power: the angle of attack settles at its limit, on the way passes it
/// by less than the 3° kept from the stall, and the aircraft stays upright.
#[test]
fn the_stall_is_kept_away_from() -> Result<(), Failure> {
    let (mut world, gains) = flown(X8, 18.0, 18.0)?;
    let back = Sticks {
        pitch: 1.0,
        throttle: -1.0,
        ..Sticks::default()
    };
    world
        .model_mut()
        .pilot(WingPilotCommand::Stabilized(back))?;
    let flight = record(&mut world, 20.0)?;
    let highest = most(flight.iter().map(|state| state.alpha_rad));
    let limit = gains.limits.max_alpha_rad;
    assert!(highest - limit < 3.0_f64.to_radians(), "{highest}");
    let settled = flight.last().ok_or("a state")?.alpha_rad;
    assert!((settled - limit).abs() < 0.005, "{settled}");
    assert!(most(flight.iter().map(|state| state.roll_rad.abs())) < 0.1);
    Ok(())
}

/// Stabilized, the aircraft levels itself when the sticks are released; fly-by-wire, it keeps the
/// attitude.
#[test]
fn released_sticks_level_or_keep() -> Result<(), Failure> {
    let right = Sticks {
        roll: 0.5,
        ..Sticks::default()
    };
    let modes: [(Asks, f64, bool); 2] = [
        (WingPilotCommand::Stabilized, 2.0, true),
        (WingPilotCommand::FlyByWire, 0.6, false),
    ];
    for (mode, time_s, levels) in modes {
        let (mut world, _) = flown(AEROSONDE, 25.0, 25.0)?;
        world.model_mut().pilot(mode(right))?;
        record(&mut world, time_s)?;
        world.model_mut().pilot(mode(Sticks::default()))?;
        record(&mut world, 2.0)?;
        let early = now(&world)?.roll_rad;
        record(&mut world, 4.0)?;
        let late = now(&world)?.roll_rad;
        if levels {
            assert!(late.abs() < 0.01, "{late}");
        } else {
            assert!(
                late > 0.35 && (late - early).abs() < 0.02,
                "{early}, {late}"
            );
        }
    }
    Ok(())
}

/// The gains add the damping they promise, and the feedforwards hold a steady rate by themselves.
#[test]
fn gains_come_from_the_linear_model() -> Result<(), Failure> {
    let aircraft = plant(AEROSONDE)?;
    let gains = design(&aircraft, 25.0)?;
    let start = trim(&aircraft, level(25.0))?;
    let whole = linearize(&aircraft, &start)?.whole;
    let place = |name: StateName| whole.states.iter().position(|state| *state == name);
    let find = |row: StateName, column: StateName| -> Option<f64> {
        whole.a.get(place(row)?, place(column)?)
    };
    let effect = |row: StateName, control: usize| whole.b.get(place(row)?, control);
    let near = |found: f64, wanted: f64| (found - wanted).abs() < 1e-9 * wanted.abs().max(1.0);

    let yaw = gains.yaw.ok_or("a rudder")?;
    let loops = [
        (gains.roll.rate, StateName::P, 1),
        (gains.pitch.rate, StateName::Q, 0),
        (yaw.rate, StateName::R, 2),
    ];
    for (rate, row, control) in loops {
        let by = effect(row, control).ok_or("an effect")?;
        assert!(near(rate.p * by, ADDED_DAMPING_PER_S), "{row:?}");
        assert!(near(rate.i, rate.p * INTEGRAL_PER_S), "{row:?}");
    }

    assert!(near(yaw.sideslip_p, 2.0));

    let damping = find(StateName::P, StateName::P).ok_or("roll damping")?;
    let ailerons = effect(StateName::P, 1).ok_or("ailerons")?;
    assert!(near(damping + ailerons * gains.roll.rate.ff, 0.0));

    // The vertical velocity that settles for a pitch rate of 1 leaves no moment.
    let (w, q) = (StateName::W, StateName::Q);
    let elevator = gains.pitch.rate.ff;
    let by_rate = find(w, q).ok_or("wq")? + effect(w, 0).ok_or("we")? * elevator;
    let settled = -by_rate / find(w, w).ok_or("ww")?;
    let turning = find(q, q).ok_or("qq")? + effect(q, 0).ok_or("qe")? * elevator;
    let moment = find(q, w).ok_or("qw")? * settled + turning;
    assert!(near(moment, 0.0), "{moment}");

    assert!(near(gains.trim_pitch_rad, start.attitude.pitch_rad));
    let deflections = start.controls.deflections;
    assert_eq!(
        (gains.trim.elevator_rad, gains.trim.aileron_rad),
        (deflections.elevator_rad, deflections.aileron_rad)
    );
    assert_eq!(
        (gains.trim.rudder_rad, gains.trim.throttle),
        (deflections.rudder_rad, start.controls.throttle)
    );
    Ok(())
}

#[test]
fn the_envelope_is_short_of_the_stall() -> Result<(), Failure> {
    let known = design(&plant(AEROSONDE)?, 25.0)?.limits;
    let aircraft = plant(AEROSONDE)?;
    let stall = aircraft.aero().coefficients().stall.ok_or("a stall")?;
    let margin = stall.angle_rad - known.max_alpha_rad;
    assert!((margin.to_degrees() - 3.0).abs() < 1e-9, "{margin}");
    let unknown = design(&plant(X8)?, 18.0)?.limits;
    assert!((unknown.max_alpha_rad.to_degrees() - 15.0).abs() < 1e-9);
    let degrees = [known.max_bank_rad, known.max_pitch_rad, known.min_pitch_rad];
    assert_eq!(
        degrees
            .map(|angle| libm::round(angle.to_degrees()))
            .to_vec(),
        [45.0, 25.0, -20.0]
    );
    Ok(())
}

/// The X8's elevons serve both axes: a roll past what they can give cuts the elevator as well.
#[test]
fn controls_past_the_surfaces_are_reported() -> Result<(), Failure> {
    let (mut world, _) = flown(X8, 18.0, 18.0)?;
    world.step();
    assert_eq!(world.model().feedback(), WingFeedback::default());
    let (_, mut gains) = flown(X8, 18.0, 18.0)?;
    gains.roll.rate.p *= 10.0;
    let hard = AttitudeDemand {
        roll_rad: 0.7,
        ..AttitudeDemand::default()
    };
    let aircraft = plant(X8)?;
    let model = WingFlight::new(aircraft.clone(), gains, WingMode::Attitude(hard), HZ)
        .map_err(|error| format!("{error:?}"))?;
    let start = trim(&aircraft, level(18.0))?;
    let mut rolling =
        World::new(model, Rkmk4, start.state, HZ).map_err(|error| format!("{error:?}"))?;
    rolling.step();
    let feedback = rolling.model().feedback();
    assert!(feedback.aileron_cut && !feedback.rudder_cut, "{feedback:?}");
    let limits = aircraft.surface_limits_rad();
    let held = rolling.model().plant().held().surfaces_rad;
    for (angle, (low, high)) in held.iter().zip(limits) {
        assert!((low..=high).contains(angle), "{held:?}");
    }
    Ok(())
}

/// A battery flown empty stops the motor, and the loops go on holding the attitude.
#[test]
fn an_empty_battery_leaves_a_glider() -> Result<(), Failure> {
    let text = X8.replace(SUPPLY, BATTERY);
    let (full, gains) = flown(X8, 18.0, 18.0)?;
    let mut start = *full.current();
    start.power.battery.charge_drawn_a_s = 9000.0;
    let model = WingFlight::new(plant(&text)?, gains, full.model().mode().clone(), HZ)
        .map_err(|error| format!("{error:?}"))?;
    let mut world = World::new(model, Rkmk4, start, HZ).map_err(|error| format!("{error:?}"))?;
    let glide = record(&mut world, 3.0)?;
    let event = world.model().cutoff().ok_or("a cutoff")?;
    assert!(event.cell_voltage_v < 3.6, "{event:?}");
    let bus = world.model().plant().bus(world.current()).ok_or("a bus")?;
    assert!(bus.voltage_v.abs() <= 0.0);
    let end = glide.last().ok_or("a state")?;
    assert!(
        end.airspeed_m_s < 17.0 && end.roll_rad.abs() < 0.02,
        "{end:?}"
    );
    Ok(())
}

#[test]
fn the_loops_run_at_their_rate_and_refuse_odd_input() -> Result<(), Failure> {
    let (mut world, gains) = flown(X8, 18.0, 18.0)?;
    assert_eq!(world.model().controls(), &gains.trim);
    assert_eq!(world.model().loops().gains(), &gains);
    world.step();
    let first = *world.model().controls();
    world
        .model_mut()
        .pilot(WingPilotCommand::Stabilized(Sticks {
            roll: 1.0,
            throttle: 1.0,
            ..Sticks::default()
        }))?;
    world.step();
    assert_eq!(world.model().controls(), &first);
    let before = state_hash(world.model());
    world.step();
    assert!(world.model().controls().aileron_rad > first.aileron_rad + 0.1);
    assert_ne!(state_hash(world.model()), before);
    assert_eq!(world.model().cutoff(), None);

    let odd = WingPilotCommand::FlyByWire(Sticks {
        yaw: 1.5,
        ..Sticks::default()
    });
    let kept = world.model().mode().clone();
    assert!(world.model_mut().pilot(odd).is_err());
    assert_eq!(world.model().mode(), &kept);

    let pilot = WingMode::Pilot(WingPilot::new(WingPilotCommand::Stabilized(
        Sticks::default(),
    )));
    assert!(WingFlight::new(plant(X8)?, gains, pilot, WING_HZ + 1).is_err());
    let slow = design(&plant(X8)?, 6.0);
    assert!(
        matches!(slow, Err(EngineError::Convergence { .. })),
        "{slow:?}"
    );
    Ok(())
}
