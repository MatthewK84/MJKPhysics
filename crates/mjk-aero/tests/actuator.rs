//! Servos and mixing (#45): the free step response, the rate-limited one and the stops against
//! closed forms, the deadband and backlash, and elevons and V-tails there and back.

use mjk_aero::actuator::{ActuatorError, MAX_SURFACES, Mixer, Servo, ServoData, ServoState};
use mjk_aero::fixed_wing::Deflections;
use mjk_dynamics::{Coordinates, Integrator, Rk4, System};
use mjk_math::state_hash;

const STEP_S: f64 = 1e-3;

const DATA: ServoData = ServoData {
    natural_frequency_rad_s: 40.0,
    damping: 0.7,
    deadband_rad: 0.0,
    backlash_rad: 0.0,
    min_rad: -0.5,
    max_rad: 0.5,
    max_rate_rad_s: None,
};

/// A servo under one command.
struct Commanded {
    servo: Servo,
    command_rad: f64,
}

impl System for Commanded {
    type Coordinates = ServoState;

    fn rate(&self, _time_s: f64, state: &ServoState) -> ServoState {
        self.servo.rate(*state, self.command_rad)
    }
}

/// `state` after `ticks` steps of 1 ms under `command_rad`.
fn run(servo: Servo, state: ServoState, command_rad: f64, ticks: u32) -> ServoState {
    let system = Commanded { servo, command_rad };
    (0..ticks).fold(state, |now, _| {
        servo.settle(Rk4.step(&system, 0.0, &now, STEP_S))
    })
}

/// What is left of a unit error `time_s` after it appears, and its rate, for an underdamped
/// second-order response starting at rate `rate`.
fn decay(rate: f64, time_s: f64) -> (f64, f64) {
    let (frequency, damping) = (DATA.natural_frequency_rad_s, DATA.damping);
    let sigma = frequency * damping;
    let omega = frequency * libm::sqrt(1.0 - damping * damping);
    let along = (rate + sigma) / omega;
    let (sin, cos) = libm::sincos(omega * time_s);
    let envelope = libm::exp(-sigma * time_s);
    let value = envelope * (cos + along * sin);
    let slope = envelope * ((along * omega - sigma) * cos - (omega + sigma * along) * sin);
    (value, slope)
}

#[test]
fn a_small_step_is_the_second_order_response() -> Result<(), ActuatorError> {
    let servo = Servo::new(DATA)?;
    let command = 0.2;
    for ticks in [1, 10, 40, 79, 200] {
        let state = run(servo, ServoState::default(), command, ticks);
        let (left, slope) = decay(0.0, f64::from(ticks) * STEP_S);
        assert!((state.angle_rad - command * (1.0 - left)).abs() < 1e-8);
        assert!((state.rate_rad_s + command * slope).abs() < 1e-6);
    }
    let settled = run(servo, ServoState::default(), command, 1000);
    assert!((settled.angle_rad - command).abs() < 1e-11);
    Ok(())
}

/// With a rate limit `L` the response is the free one until its rate reaches `L`; then a line of
/// slope `L` until the error falls to `2ζL/ω`; then the free response from there, at rate `L`.
#[test]
fn a_large_step_runs_at_the_rate_limit_and_leaves_it_in_time() -> Result<(), ActuatorError> {
    let limit = 2.0;
    let servo = Servo::new(ServoData {
        max_rate_rad_s: Some(limit),
        ..DATA
    })?;
    let command = 0.4;
    let reaches = (0..100_000)
        .map(|step| f64::from(step) * 1e-6)
        .find(|time| -command * decay(0.0, *time).1 >= limit);
    let start = reaches.unwrap_or(f64::NAN);
    let line = |time: f64| command * (1.0 - decay(0.0, start).0) + limit * (time - start);
    let last_error = 2.0 * DATA.damping * limit / DATA.natural_frequency_rad_s;
    let leaves = start + (command - last_error - line(start)) / limit;
    for ticks in [40_u32, 100, 150] {
        let time = f64::from(ticks) * STEP_S;
        assert!(start < time && time < leaves);
        let state = run(servo, ServoState::default(), command, ticks);
        assert!((state.angle_rad - line(time)).abs() < 2e-4, "{state:?}");
        assert!((state.rate_rad_s - limit).abs() < 1e-12);
    }
    for ticks in [185_u32, 200, 260] {
        let since = f64::from(ticks) * STEP_S - leaves;
        assert!(since > 0.0);
        let (left, _) = decay(-limit / last_error, since);
        let state = run(servo, ServoState::default(), command, ticks);
        let expected = command - last_error * left;
        assert!((state.angle_rad - expected).abs() < 3e-4, "{state:?}");
    }
    let back = run(servo, ServoState::resting(0.4), -0.4, 100);
    assert!((back.rate_rad_s + limit).abs() < 1e-12, "both ways");
    Ok(())
}

#[test]
fn a_rate_beyond_the_limit_counts_as_the_limit() -> Result<(), ActuatorError> {
    let servo = Servo::new(ServoData {
        max_rate_rad_s: Some(2.0),
        ..DATA
    })?;
    let fast = |rate_rad_s: f64| ServoState {
        rate_rad_s,
        ..ServoState::default()
    };
    assert_eq!(servo.rate(fast(3.0), 0.5), fast_rate(2.0, 0.0));
    assert_eq!(servo.rate(fast(-3.0), -0.5), fast_rate(-2.0, 0.0));
    // Braking is never held back: −2ζω·2 rad/s, with no error.
    let braking = servo.rate(fast(3.0), 0.0).rate_rad_s;
    assert!((braking + 2.0 * 0.7 * 40.0 * 2.0).abs() < 1e-12);
    assert_eq!(servo.settle(fast(3.0)), fast(2.0));
    assert_eq!(servo.settle(fast(-3.0)), fast(-2.0));
    Ok(())
}

/// A rate of change: turning at `speed`, accelerating at `acceleration`.
const fn fast_rate(speed: f64, acceleration: f64) -> ServoState {
    ServoState {
        angle_rad: speed,
        rate_rad_s: acceleration,
        surface_rad: 0.0,
    }
}

#[test]
fn it_stops_at_its_limits_and_comes_back_at_once() -> Result<(), ActuatorError> {
    let servo = Servo::new(ServoData {
        min_rad: -0.3,
        max_rad: 0.1,
        ..DATA
    })?;
    for (command, stop) in [(5.0, 0.1), (-5.0, -0.3)] {
        let mut state = ServoState::default();
        for _ in 0..300 {
            state = run(servo, state, command, 1);
            assert!((-0.3..=0.1).contains(&state.angle_rad));
        }
        assert!((state.angle_rad - stop).abs() < 1e-6, "{state:?}");
        let turned = run(servo, state, 0.0, 1);
        assert!((turned.angle_rad - stop) * stop < 0.0, "no windup");
    }
    let driven = ServoState {
        angle_rad: 0.2,
        rate_rad_s: 1.0,
        surface_rad: 0.0,
    };
    let held = servo.settle(driven);
    assert_eq!(held, ServoState::resting(0.1));
    let at_the_stop = ServoState {
        rate_rad_s: 1.0,
        ..ServoState::resting(0.1)
    };
    assert_eq!(servo.settle(at_the_stop), ServoState::resting(0.1));
    let at_the_other = ServoState {
        rate_rad_s: -1.0,
        ..ServoState::resting(-0.3)
    };
    assert_eq!(servo.settle(at_the_other), ServoState::resting(-0.3));
    let leaving = ServoState {
        rate_rad_s: -1.0,
        ..driven
    };
    assert!((servo.settle(leaving).rate_rad_s + 1.0).abs() < 1e-15);
    Ok(())
}

#[test]
fn the_deadband_leaves_a_small_error_alone() -> Result<(), ActuatorError> {
    let servo = Servo::new(ServoData {
        deadband_rad: 0.02,
        ..DATA
    })?;
    let still = run(servo, ServoState::default(), 0.019, 500);
    assert_eq!(still, ServoState::default());
    // Outside the band it is a free one that aims at the near edge; inside it only slows down.
    for sign in [1.0, -1.0] {
        let on_the_way = run(servo, ServoState::default(), sign * 0.2, 40);
        let expected = 0.18 * (1.0 - decay(0.0, 0.04).0);
        assert!((sign * on_the_way.angle_rad - expected).abs() < 1e-8);
        let state = run(servo, ServoState::default(), sign * 0.2, 1000);
        let error = 0.2 - sign * state.angle_rad;
        assert!((0.0..0.02).contains(&error), "{state:?}");
        assert!(state.rate_rad_s.abs() < 1e-9);
    }
    Ok(())
}

#[test]
fn backlash_moves_the_surface_only_once_the_play_is_taken_up() -> Result<(), ActuatorError> {
    let servo = Servo::new(ServoData {
        backlash_rad: 0.04,
        ..DATA
    })?;
    let up = run(servo, ServoState::default(), 0.2, 1000);
    let peak = (1..1000)
        .map(|ticks| run(servo, ServoState::default(), 0.2, ticks).angle_rad)
        .fold(0.0, f64::max);
    // The overshoot carried the surface along; it stayed there while the servo came back.
    assert!(peak > 0.2);
    assert!((servo.deflection(&up) - (peak - 0.02)).abs() < 1e-12);
    let within = run(servo, up, 0.19, 1000);
    assert!((servo.deflection(&within) - up.surface_rad).abs() < 1e-12);
    let down = run(servo, up, -0.2, 1000);
    let trough = down.angle_rad + 0.02;
    assert!(servo.deflection(&down) <= trough, "carried down: {down:?}");
    assert!((servo.deflection(&down) - trough).abs() < 0.02);
    let tight = Servo::new(DATA)?;
    let state = run(tight, ServoState::default(), 0.2, 30);
    assert!((tight.deflection(&state) - state.angle_rad).abs() < 1e-15);
    Ok(())
}

#[test]
fn a_servos_state_splits_into_positions_and_velocities() {
    let state = ServoState {
        angle_rad: 1.0,
        rate_rad_s: 2.0,
        surface_rad: 3.0,
    };
    assert_eq!(state.positions() + state.velocities(), state);
    assert!((state.velocities().rate_rad_s - 2.0).abs() < 1e-15);
    assert!(state.positions().rate_rad_s.abs() < 1e-15);
    let doubled = ServoState {
        angle_rad: 2.0,
        rate_rad_s: 4.0,
        surface_rad: 6.0,
    };
    assert_eq!(state * 2.0, doubled);
    assert_eq!(state + state, doubled);
    assert_eq!(state.project(), state);
    let hashes = [state, doubled, state.positions(), state.velocities()];
    let hashes = hashes.map(|each| state_hash(&each));
    for (index, hash) in hashes.iter().enumerate() {
        assert!(!hashes.iter().skip(index + 1).any(|other| other == hash));
    }
}

/// The message `data` are refused with.
fn refusal(data: ServoData) -> Option<String> {
    Servo::new(data).err().map(|error| error.to_string())
}

#[test]
fn impossible_servos_are_refused() {
    let zero = |name: &str| Some(format!("{name} must be finite and in range; found 0"));
    let mut data = DATA;
    data.natural_frequency_rad_s = 0.0;
    assert_eq!(refusal(data), zero("a servo's natural frequency"));
    data = DATA;
    data.damping = 0.0;
    assert_eq!(refusal(data), zero("a servo's damping"));
    data = DATA;
    data.max_rate_rad_s = Some(0.0);
    assert_eq!(refusal(data), zero("a servo's rate limit"));
    data = DATA;
    data.min_rad = 0.0;
    data.max_rad = 0.0;
    assert_eq!(refusal(data), zero("a highest deflection"));
    data = DATA;
    data.deadband_rad = -1.0;
    assert!(refusal(data).is_some_and(|text| text.starts_with("a deadband")));
    data = DATA;
    data.backlash_rad = -1.0;
    assert!(refusal(data).is_some_and(|text| text.starts_with("a backlash")));
    data = DATA;
    data.min_rad = f64::NEG_INFINITY;
    assert!(refusal(data).is_some_and(|text| text.starts_with("a lowest deflection")));
    assert_eq!(refusal(DATA), None);
}

// ---------------------------------------------------------------- mixing

const fn controls(elevator_rad: f64, aileron_rad: f64, rudder_rad: f64) -> Deflections {
    Deflections {
        elevator_rad,
        aileron_rad,
        rudder_rad,
    }
}

fn padded(angles: &[f64]) -> [f64; MAX_SURFACES] {
    let mut all = [0.0; MAX_SURFACES];
    for (slot, angle) in all.iter_mut().zip(angles) {
        *slot = *angle;
    }
    all
}

/// True if each of `left` is the one of `right` to 10⁻¹⁵; false for a value that is no number.
fn same(left: &[f64], right: &[f64]) -> bool {
    left.iter()
        .zip(right)
        .all(|(one, other)| (one - other).abs() < 1e-15)
}

fn as_array(found: &Deflections) -> [f64; 3] {
    [found.elevator_rad, found.aileron_rad, found.rudder_rad]
}

/// `rows` turn `wanted` into `angles` and back.
fn check_mix(rows: &[[f64; 3]], wanted: Deflections, angles: &[f64]) -> Result<(), ActuatorError> {
    let mixer = Mixer::new(rows)?;
    assert_eq!(mixer.count(), rows.len());
    let surfaces = mixer.surfaces(&wanted);
    assert!(same(&surfaces, &padded(angles)), "{surfaces:?}");
    let back = as_array(&mixer.controls(&surfaces));
    assert!(same(&back, &as_array(&wanted)), "{back:?}");
    Ok(())
}

#[test]
fn surfaces_mix_and_unmix() -> Result<(), ActuatorError> {
    let elevons = [[1.0, 1.0, 0.0], [1.0, -1.0, 0.0]];
    check_mix(&elevons, controls(0.1, 0.03, 0.0), &[0.13, 0.07])?;
    let v_tail = [
        [0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0],
        [1.0, 0.0, -1.0],
        [1.0, 0.0, 1.0],
    ];
    let wanted = controls(0.1, 0.05, -0.02);
    check_mix(&v_tail, wanted, &[0.05, -0.05, 0.12, 0.08])?;
    let plain = [[0.0, 0.5, 0.0], [2.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    check_mix(&plain, wanted, &[0.025, 0.2, -0.02])
}

#[test]
fn a_limited_surface_leaves_the_controls_nearest_to_it() -> Result<(), ActuatorError> {
    // One elevon at its stop: half the lost deflection is elevator, half aileron.
    let elevons = Mixer::new(&[[1.0, 1.0, 0.0], [1.0, -1.0, 0.0]])?;
    let found = as_array(&elevons.controls(&padded(&[0.3, 0.1])));
    assert!(same(&found, &[0.2, 0.1, 0.0]), "{found:?}");
    // Two ailerons that disagree: the mean of their halves.
    let rows = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0]];
    let ailerons = Mixer::new(&rows)?;
    let mean = as_array(&ailerons.controls(&padded(&[0.0, 0.3, -0.1])));
    assert!(same(&mean, &[0.0, 0.2, 0.0]), "{mean:?}");
    Ok(())
}

#[test]
fn impossible_mixes_are_refused() {
    let count = |count| Some(ActuatorError::Surfaces { count });
    assert_eq!(Mixer::new(&[]).err(), count(0));
    let many = [[1.0, 0.0, 0.0]; MAX_SURFACES + 1];
    assert_eq!(Mixer::new(&many).err(), count(9));
    let text = Mixer::new(&many).err().map(|error| error.to_string());
    let expected = "there must be 1 to 8 surfaces; found 9";
    assert_eq!(text.as_deref(), Some(expected));
    let twins = Mixer::new(&[[1.0, 1.0, 0.0], [2.0, 2.0, 0.0]]).err();
    assert_eq!(twins, Some(ActuatorError::Ambiguous));
    // Directions a thousandth apart are the first too alike.
    let alike = [[1.0, 1000.0, 0.0], [0.0, 1.0, 0.0]];
    assert_eq!(Mixer::new(&alike).err(), Some(ActuatorError::Ambiguous));
    assert!(Mixer::new(&[[1.0, 999.0, 0.0], [0.0, 1.0, 0.0]]).is_ok());
    let why = twins.map(|error| error.to_string()).unwrap_or_default();
    assert!(why.starts_with("two of elevator, aileron and rudder"));
    assert!(Mixer::new(&[[f64::NAN, 1.0, 0.0]]).is_err());
    assert!(Mixer::new(&[[1.0, 0.0, 0.0]; MAX_SURFACES]).is_ok());
    // Small shares are told apart as well as large ones.
    assert!(Mixer::new(&[[1e-3, 1e-3, 0.0], [1e-3, -1e-3, 0.0]]).is_ok());
}
