//! Steady flight of both fixed-wing aircraft (#47): trimmed states stay still for ten seconds and
//! fly the climb and the turn that were asked for, targets that cannot be flown are refused, and
//! the step of the central differences is the right one.

use mjk_core::EngineError;
use mjk_dynamics::{Rkmk4, World};
use mjk_env::Air;
use mjk_math::{DenseMatrix, Rotation, Vec3, state_hash};
use mjk_sim::analysis::{
    BodyRates, MAX_ITERATIONS, SPEED_SCALE_RAD_S, STEP, TOLERANCE, Trim, TrimTarget, body_rates,
    jacobian, trim,
};
use mjk_sim::config::{load_airframe, sea_level};
use mjk_sim::flight::fixed_wing::{
    FixedWingPlant, FixedWingState, HeldInputs, OpenLoopWing, PropulsorChoice, SpeedTier,
};

const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const HZ: u32 = 1000;

type Failure = Box<dyn std::error::Error>;

fn plant(text: &str) -> Result<FixedWingPlant, Failure> {
    let airframe = load_airframe("test.toml", text)?.airframe;
    let air = Air {
        density_kg_m3: 1.2,
        ..sea_level()
    };
    let choice = PropulsorChoice::default();
    Ok(FixedWingPlant::from_airframe(&airframe, choice, air, HZ)?)
}

const fn target(airspeed_m_s: f64, climb_rad: f64, turn_radius_m: Option<f64>) -> TrimTarget {
    TrimTarget {
        airspeed_m_s,
        climb_rad,
        turn_radius_m,
    }
}

/// Ten seconds from `trim` with its controls held: the largest rate that should be zero, checked
/// every 10 ms, and the state at the end.
fn fly(plant: &FixedWingPlant, trim: &Trim) -> Result<(f64, FixedWingState), Failure> {
    let model = OpenLoopWing::new(plant.clone(), trim.controls);
    let mut world =
        World::new(model, Rkmk4, trim.state, HZ).map_err(|error| format!("{error:?}"))?;
    let mut worst: f64 = 0.0;
    for _ in 0..1000 {
        (0..10).for_each(|_| world.step());
        let rates = body_rates(world.model().plant(), world.current()).ok_or("rates")?;
        worst = worst.max(rates.largest());
    }
    Ok((worst, *world.current()))
}

/// Where a steady climb and turn has taken the aircraft after ten seconds, from the origin
/// heading north with `trim`'s sideslip.
fn expected_place(trim: &Trim) -> Vec3<mjk_math::World> {
    let start = trim.state.body.velocity;
    let (rate, time) = (trim.turn_rate_rad_s, 10.0);
    if rate.abs() <= 0.0 {
        return start * time;
    }
    let (sin, cos) = (libm::sin(rate * time), libm::cos(rate * time));
    Vec3::new(
        (start.x * sin - start.y * (1.0 - cos)) / rate,
        (start.x * (1.0 - cos) + start.y * sin) / rate,
        start.z * time,
    )
}

/// The acceptance criterion of #47, with the flight the target describes.
#[test]
fn trimmed_flight_stays_still_for_ten_seconds() -> Result<(), Failure> {
    let flights = [
        (None, 0.0),
        (None, 0.06),
        (Some(120.0), 0.0),
        (Some(-90.0), -0.05),
    ];
    for (text, airspeed) in [(AEROSONDE, 28.0), (X8, 18.0)] {
        let plant = plant(text)?;
        for (radius, climb) in flights {
            let trimmed = trim(&plant, target(airspeed, climb, radius))?;
            let around = airspeed * libm::cos(climb) / radius.unwrap_or(f64::INFINITY);
            assert!((trimmed.turn_rate_rad_s - around).abs() < 1e-15);
            assert!(trimmed.iterations <= 8, "{}", trimmed.iterations);
            assert!(trimmed.rates.largest() < SPEED_SCALE_RAD_S * TOLERANCE);
            let (worst, end) = fly(&plant, &trimmed)?;
            assert!(worst < 1e-8, "{radius:?} {climb}: {worst:e}");
            let off = end.body.position - expected_place(&trimmed);
            assert!(off.norm() < 1e-6, "{radius:?} {climb}: {off:?}");
            let speed = end.body.velocity.norm();
            assert!((speed - airspeed).abs() < 1e-8, "{speed}");
            assert!((trimmed.rates.climb_m_s - airspeed * libm::sin(climb)).abs() < 1e-9);
            assert!((trimmed.rates.yaw_rad_s - trimmed.turn_rate_rad_s).abs() < 1e-12);
        }
    }
    Ok(())
}

#[test]
fn a_turn_has_its_radius_and_bank() -> Result<(), Failure> {
    let aerosonde = plant(AEROSONDE)?;
    let right = trim(&aerosonde, target(28.0, 0.0, Some(150.0)))?;
    assert!((right.turn_rate_rad_s - 28.0 / 150.0).abs() < 1e-15);
    // With a rudder there is no sideslip, so the bank is nearly that of a point turning level.
    assert!(right.beta_rad.abs() <= 0.0 && right.controls.deflections.rudder_rad.abs() > 1e-3);
    let level = libm::atan(28.0 * 28.0 / (150.0 * 9.806_65));
    let bank = right.attitude.roll_rad;
    assert!((bank - level).abs() < 0.01, "{bank} {level}");
    // The lift that turns it takes more angle of attack than straight flight.
    let straight = trim(&aerosonde, target(28.0, 0.0, None))?;
    assert!(right.alpha_rad > straight.alpha_rad + 0.01);
    // The X8 has no rudder: its sideslip is whatever balances it.
    let left = trim(&plant(X8)?, target(18.0, 0.0, Some(-150.0)))?;
    assert!(left.attitude.roll_rad < -0.1 && left.turn_rate_rad_s < 0.0);
    assert!(left.beta_rad.abs() > 1e-3);
    assert!(left.controls.deflections.rudder_rad.abs() <= 0.0);
    Ok(())
}

/// A turn this tight is found only from near its bank.
#[test]
fn a_tight_turn_is_found_from_its_bank() -> Result<(), Failure> {
    let tight = trim(&plant(AEROSONDE)?, target(23.0, 0.0, Some(-60.0)))?;
    assert!(tight.iterations <= 6, "{}", tight.iterations);
    assert!((-0.75..-0.73).contains(&tight.attitude.roll_rad));
    Ok(())
}

/// The X8's published trim, from which its model was identified: 17.9 m/s, α 7.9°, δe −2.35°,
/// δa −2.16°, β 1.2°.
#[test]
fn the_x8_trims_near_its_published_flight() -> Result<(), Failure> {
    let found = trim(&plant(X8)?, target(17.9, 0.0, None))?;
    let near =
        |value: f64, published: f64, within: f64| (value.to_degrees() - published).abs() < within;
    assert!(near(found.alpha_rad, 7.9, 0.3), "{}", found.alpha_rad);
    let deflections = found.controls.deflections;
    assert!(
        near(deflections.elevator_rad, -2.35, 0.4),
        "{deflections:?}"
    );
    assert!(near(deflections.aileron_rad, -2.16, 0.4), "{deflections:?}");
    assert!(near(found.beta_rad, 1.2, 0.5), "{}", found.beta_rad);
    Ok(())
}

#[test]
fn a_trim_does_not_depend_on_what_the_plant_holds() -> Result<(), Failure> {
    let mut plant = plant(X8)?;
    let wanted = target(20.0, 0.0, None);
    let first = trim(&plant, wanted)?;
    plant.hold(&HeldInputs {
        duty: 0.9,
        surfaces_rad: [0.1; 8],
    });
    let second = trim(&plant, wanted)?;
    assert_eq!(state_hash(&first.state), state_hash(&second.state));
    assert_eq!(first, second);
    assert_eq!(first.target, wanted);
    assert!((first.held.duty - first.controls.throttle).abs() < 1e-15);
    let speeds = first.state.power.speeds;
    assert!(
        speeds
            .iter()
            .all(|speed| (speed.speed_rad_s - first.propeller_rad_s).abs() < 1e-12)
    );
    assert_eq!(plant.propulsor().speed_tier(), SpeedTier::Dynamic);
    Ok(())
}

#[test]
fn flights_that_cannot_be_flown_are_refused() -> Result<(), Failure> {
    let plant = plant(AEROSONDE)?;
    let quantity = |wanted: TrimTarget| match trim(&plant, wanted) {
        Err(EngineError::Numerical { quantity, .. }) => quantity,
        _ => "",
    };
    for speed in [0.0, -20.0, f64::NAN, f64::INFINITY] {
        assert_eq!(quantity(target(speed, 0.0, None)), "the trim's airspeed");
    }
    for climb in [f64::NAN, 1.6, -1.6] {
        assert_eq!(
            quantity(target(28.0, climb, None)),
            "the trim's climb angle"
        );
    }
    for radius in [0.0, f64::NAN, f64::INFINITY] {
        let wanted = target(28.0, 0.0, Some(radius));
        assert_eq!(quantity(wanted), "the trim's turn radius");
    }
    assert_eq!(quantity(target(28.0, 1.5, None)), "");
    // Faster than full throttle can fly it, and slower than its wing can hold it.
    for speed in [45.0, 8.0] {
        let found = trim(&plant, target(speed, 0.0, None));
        let Err(EngineError::Convergence {
            solver,
            iterations,
            residual,
        }) = found
        else {
            return Err(format!("{speed} m/s: {found:?}").into());
        };
        assert_eq!((solver, iterations), ("fixed-wing trim", MAX_ITERATIONS));
        assert!(residual > 0.1, "{residual}");
    }
    Ok(())
}

#[test]
fn rates_see_every_motion() -> Result<(), Failure> {
    let plant = plant(X8)?;
    let trimmed = trim(&plant, target(18.0, 0.0, None))?;
    let mut held = plant.clone();
    held.hold(&trimmed.held);
    // The angles' rates against the angles a moment later.
    let mut state = trimmed.state;
    state.body.angular_velocity = Vec3::new(0.3, -0.2, 0.4);
    let rates = body_rates(&held, &state).ok_or("rates")?;
    let q_wb: Rotation<mjk_math::World, mjk_math::Body> = Rotation::from_euler(trimmed.attitude);
    let angles = |time: f64| {
        let turned = mjk_math::UnitQuat::exp([0.3 * time, -0.2 * time, 0.4 * time]);
        let q: Rotation<mjk_math::World, mjk_math::Body> =
            Rotation::from_unit_quat(q_wb.unit_quat() * turned);
        q.to_euler()
    };
    let (after, before) = (angles(1e-5), angles(-1e-5));
    let rate = |high: f64, low: f64| (high - low) / 2e-5;
    assert!((rates.roll_rad_s - rate(after.roll_rad, before.roll_rad)).abs() < 1e-9);
    assert!((rates.pitch_rad_s - rate(after.pitch_rad, before.pitch_rad)).abs() < 1e-9);
    assert!((rates.yaw_rad_s - rate(after.yaw_rad, before.yaw_rad)).abs() < 1e-9);
    // Servos on their way, an engine speeding up, a state that is none.
    let mut moving = trimmed.state;
    let [first, ..] = &mut moving.servos.0;
    first.rate_rad_s = -2.0;
    let servo = body_rates(&held, &moving).ok_or("rates")?.servo;
    assert!(servo > 2.0, "{servo}");
    let mut slow = trimmed.state;
    slow.power.speeds = slow.power.speeds.map(|mut speed| {
        speed.speed_rad_s -= 10.0;
        speed
    });
    assert!(body_rates(&held, &slow).ok_or("rates")?.propeller_rad_s2 > 100.0);
    slow.body = slow.body * 0.0;
    assert_eq!(body_rates(&held, &slow), None);
    Ok(())
}

#[test]
fn the_largest_rate_leaves_out_the_turn_and_the_climb() {
    let zero = BodyRates::default();
    let steady = BodyRates {
        yaw_rad_s: 3.0,
        climb_m_s: 5.0,
        ..zero
    };
    assert!(steady.largest().abs() <= 0.0);
    let cases = [
        BodyRates {
            roll_rad_s: -2.0,
            ..zero
        },
        BodyRates {
            pitch_rad_s: 2.0,
            ..zero
        },
        BodyRates {
            propeller_rad_s2: -2.0,
            ..zero
        },
        BodyRates { servo: 2.0, ..zero },
        BodyRates {
            velocity_m_s2: Vec3::new(1.0, 0.0, -2.0),
            ..zero
        },
        BodyRates {
            omega_rad_s2: Vec3::new(1.0, -2.0, 0.0),
            ..zero
        },
    ];
    for case in cases {
        assert!((case.largest() - 2.0).abs() < 1e-15, "{case:?}");
    }
    let broken = BodyRates {
        pitch_rad_s: f64::NAN,
        servo: 1.0,
        ..zero
    };
    assert!(broken.largest().is_infinite());
}

// ---------------------------------------------------------------- derivatives

#[test]
fn derivatives_of_a_known_function() -> Result<(), Failure> {
    let function = |at: &[f64]| {
        let [x, y] = at else { return None };
        Some(vec![x * x * y, 3.0 * x - y, libm::sin(*y)])
    };
    let found = jacobian(function, &[2.0, 0.5], &[1.0, 1.0], STEP)?;
    let wanted = [2.0, 4.0, 3.0, -1.0, 0.0, libm::cos(0.5)];
    let gaps: Vec<f64> = entries(&found)
        .iter()
        .zip(wanted)
        .map(|(a, b)| a - b)
        .collect();
    assert_eq!(gaps.len(), 6);
    assert!(gaps.iter().all(|gap| gap.abs() < 1e-10), "{gaps:?}");
    // The step grows with the scale: a cubic's error is the step squared.
    let cube = |at: &[f64]| at.first().map(|x| vec![x * x * x]);
    let slope = jacobian(cube, &[0.0], &[10.0], 0.01)?;
    assert!((entries(&slope).iter().sum::<f64>() - 0.01).abs() < 1e-15);
    for refused in [None, Some(vec![f64::NAN])] {
        assert!(jacobian(|_| refused.clone(), &[1.0], &[1.0], STEP).is_err());
    }
    Ok(())
}

fn entries(matrix: &DenseMatrix) -> Vec<f64> {
    matrix.rows().flatten().copied().collect()
}

/// The accelerations' derivatives by the velocity and body rates at a state, with a step.
fn slopes(plant: &FixedWingPlant, at: &[f64; 6], step: f64) -> Result<Vec<f64>, Failure> {
    let trimmed = trim(plant, target(22.0, 0.0, None))?;
    let mut held = plant.clone();
    held.hold(&trimmed.held);
    let q_wb = Rotation::from_euler(trimmed.attitude);
    let function = |x: &[f64]| {
        let (velocity_b, omega_b) = x.split_first_chunk::<3>()?;
        let mut state = trimmed.state;
        let velocity_b: Vec3<mjk_math::Body> = Vec3::from_array(*velocity_b);
        state.body.velocity = q_wb.rotate(velocity_b);
        state.body.angular_velocity = Vec3::from_array(*omega_b.first_chunk::<3>()?);
        let rates = body_rates(&held, &state)?;
        Some(
            [
                rates.velocity_m_s2.to_array(),
                rates.omega_rad_s2.to_array(),
            ]
            .concat(),
        )
    };
    Ok(entries(&jacobian(function, at, &[1.0; 6], step)?))
}

/// The largest error of `found` against `best`, relative where the entry is over 1.
fn worst(found: &[f64], best: &[f64]) -> f64 {
    let gaps = found.iter().zip(best);
    let relative = gaps.map(|(one, other)| (one - other).abs() / other.abs().max(1.0));
    // A NaN counts as the worst.
    relative.fold(0.0, |most, gap| if gap <= most { most } else { gap })
}

/// The errors of seven steps at `at`, against derivatives extrapolated from three larger ones.
fn study(plant: &FixedWingPlant, at: &[f64; 6]) -> Result<[f64; 7], Failure> {
    let coarse = slopes(plant, at, 8e-3)?;
    let middle = slopes(plant, at, 4e-3)?;
    let fine = slopes(plant, at, 2e-3)?;
    let thrice = coarse.iter().zip(&middle).zip(&fine);
    let best: Vec<f64> = thrice
        .map(|((c, m), f)| (16.0 * (4.0 * f - m) - (4.0 * m - c)) / 45.0)
        .collect();
    let mut errors = [0.0; 7];
    let steps = [1e-2, 1e-3, 1e-4, STEP, 1e-6, 1e-8, 1e-10];
    for (error, step) in errors.iter_mut().zip(steps) {
        *error = worst(&slopes(plant, at, step)?, &best);
    }
    Ok(errors)
}

/// The study behind the step (ADR 0008): the error falls as the step squared until rounding
/// makes it grow again.
#[test]
fn the_step_is_near_the_best() -> Result<(), Failure> {
    // Straight flight, and an angle of attack at which the wing is stalling.
    for (text, stall) in [(AEROSONDE, 0.47), (X8, 0.26)] {
        let plant = plant(text)?;
        for alpha in [0.08, stall] {
            let (ahead, down) = (22.0 * libm::cos(alpha), 22.0 * libm::sin(alpha));
            let errors = study(&plant, &[ahead, 0.5, down, 0.0, 0.0, 0.0])?;
            let row = errors.map(|error| format!("{error:.1e}"));
            println!("{alpha} rad: {}", row.join(" "));
            let [two, three, _, chosen, _, eight, ten] = errors;
            assert!((60.0..140.0).contains(&(two / three)), "second order");
            assert!(
                chosen < 1e-8 && eight > 5.0 * chosen && ten > eight,
                "{row:?}"
            );
        }
    }
    Ok(())
}
