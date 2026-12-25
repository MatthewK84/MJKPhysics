//! Linear models of both fixed-wing aircraft against their own nonlinear flight, and the naming
//! and numbers of their natural motions (#48).

use mjk_dynamics::{Rkmk4, World};
use mjk_env::Air;
use mjk_math::{Complex, DenseMatrix, Rotation, Vec3};
use mjk_sim::analysis::{
    LOCUS_HEADER, Linear, LinearModel, Mode, ModeName, StateName, Trim, TrimTarget, linearize,
    locus_points, modes, trim,
};
use mjk_sim::config::{load_airframe, sea_level};
use mjk_sim::flight::fixed_wing::{FixedWingPlant, FixedWingState, OpenLoopWing, PropulsorChoice};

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

fn target(airspeed_m_s: f64, turn_radius_m: Option<f64>) -> TrimTarget {
    TrimTarget {
        airspeed_m_s,
        climb_rad: 0.0,
        turn_radius_m,
    }
}

/// The states of the linear model in `y`.
fn row(y: &FixedWingState, count: usize) -> Result<Vec<f64>, Failure> {
    let state = y.body.to_state().ok_or("an attitude")?;
    let velocity_b = state.q_wb.inverse().rotate(state.velocity_m_s);
    let angles = state.q_wb.to_euler();
    let mut all = velocity_b.to_array().to_vec();
    all.extend(state.omega_rad_s.to_array());
    all.extend([angles.roll_rad, angles.pitch_rad]);
    all.extend(y.power.speeds.iter().map(|speed| speed.speed_rad_s));
    all.truncate(count);
    Ok(all)
}

/// `A x + B u`.
fn rates(model: &Linear, x: &[f64], u: &[f64]) -> Vec<f64> {
    let dot =
        |entries: &[f64], by: &[f64]| -> f64 { entries.iter().zip(by).map(|(a, b)| a * b).sum() };
    let rows = model.a.rows().zip(model.b.rows());
    rows.map(|(a, b)| dot(a, x) + dot(b, u)).collect()
}

/// The linear model's motion from `x` with the controls moved by `u`, after half a second, by
/// Heun's method in small steps.
fn predicted(model: &Linear, start: &[f64], u: &[f64]) -> Vec<f64> {
    let step = 1e-4;
    let mut x = start.to_vec();
    for _ in 0..5000 {
        let first = rates(model, &x, u);
        let ahead: Vec<f64> = x.iter().zip(&first).map(|(x, k)| x + step * k).collect();
        let second = rates(model, &ahead, u);
        for ((value, k1), k2) in x.iter_mut().zip(&first).zip(&second) {
            *value += 0.5 * step * (k1 + k2);
        }
    }
    x
}

/// How far the aircraft itself is from the linear model half a second after a disturbance of
/// `size`, the largest of its states, the propeller's in hundreds of rad/s.
fn error_of_linear(plant: &FixedWingPlant, at: &Trim, size: f64) -> Result<f64, Failure> {
    let model = linearize(plant, at)?.whole;
    let count = model.states.len();
    let q_wb = Rotation::from_euler(at.attitude);
    let mut start = at.state;
    let push: Vec3<mjk_math::Body> = Vec3::new(1.0, -0.5, 0.7) * size;
    start.body.velocity += q_wb.rotate(push);
    start.body.angular_velocity += Vec3::new(0.1, -0.08, 0.05) * size;
    let mut controls = at.controls;
    // Only the throttle: the X8's surfaces follow their servos, which the model leaves out.
    controls.throttle += 0.05 * size;
    let before = row(&at.state, count)?;
    let off = |y: &FixedWingState| -> Result<Vec<f64>, Failure> {
        let now = row(y, count)?;
        Ok(now
            .iter()
            .zip(&before)
            .map(|(x, trimmed)| x - trimmed)
            .collect())
    };
    let wanted = predicted(&model, &off(&start)?, &[0.0, 0.0, 0.0, 0.05 * size]);
    let open = OpenLoopWing::new(plant.clone(), controls);
    let mut world = World::new(open, Rkmk4, start, HZ).map_err(|error| format!("{error:?}"))?;
    (0..HZ / 2).for_each(|_| world.step());
    let found = off(world.current())?;
    let gaps = found.iter().zip(&wanted).enumerate();
    Ok(gaps.fold(0.0, |most: f64, (index, (one, other))| {
        let scale = if index == 8 { 0.01 } else { 1.0 };
        most.max(scale * (one - other).abs())
    }))
}

/// A linear model's error is the square of the disturbance: a tenth of it leaves a hundredth.
#[test]
fn the_linear_model_is_the_aircraft_for_small_disturbances() -> Result<(), Failure> {
    for (text, speed) in [(AEROSONDE, 25.0), (X8, 18.0)] {
        let plant = plant(text)?;
        for radius in [None, Some(100.0)] {
            let at = trim(&plant, target(speed, radius))?;
            let coarse = error_of_linear(&plant, &at, 0.1)?;
            let fine = error_of_linear(&plant, &at, 0.01)?;
            assert!(coarse < 0.02, "{coarse:e}");
            assert!(
                (60.0..140.0).contains(&(coarse / fine)),
                "{coarse:e} {fine:e}"
            );
        }
    }
    Ok(())
}

/// The surfaces' effects, on the aircraft whose surfaces have no servos.
#[test]
fn the_controls_effects_are_the_moments_of_the_surfaces() -> Result<(), Failure> {
    let plant = plant(AEROSONDE)?;
    let at = trim(&plant, target(25.0, None))?;
    let model = linearize(&plant, &at)?;
    // The pitching acceleration from the elevator: q̄ S c C_mδe / J_y.
    let force = 0.5 * 1.2 * 25.0 * 25.0 * 0.55;
    let pitch = force * 0.189_94 * -0.99 / 1.135;
    let found = model.longitudinal.b.get(2, 0).ok_or("an entry")?;
    assert!((found - pitch).abs() < 1e-6, "{found} {pitch}");
    let whole = |row, column| model.whole.b.get(row, column).ok_or("an entry");
    assert!((whole(4, 0)? - pitch).abs() < 1e-6);
    assert!(whole(3, 1)? > 0.0 && whole(5, 2)? < 0.0 && whole(0, 3)? > 0.0);
    let lateral = &model.lateral;
    assert!((lateral.b.get(1, 0).ok_or("an entry")? - whole(3, 1)?).abs() < 1e-12);
    assert!((lateral.b.get(2, 1).ok_or("an entry")? - whole(5, 2)?).abs() < 1e-12);
    Ok(())
}

#[test]
fn the_two_parts_are_nearly_independent_in_straight_flight() -> Result<(), Failure> {
    use StateName::{P, Pitch, Propeller, Q, R, Roll, U, V, W};
    let x8 = plant(X8)?;
    let straight = linearize(&x8, &trim(&x8, target(18.0, None))?)?;
    let turning = linearize(&x8, &trim(&x8, target(18.0, Some(60.0)))?)?;
    let little = 0.001..0.025;
    assert!(little.contains(&straight.coupling), "{}", straight.coupling);
    assert!(
        turning.coupling > 2.0 * straight.coupling,
        "{}",
        turning.coupling
    );
    assert_eq!(
        straight.longitudinal.states,
        vec![U, W, Q, Pitch, Propeller]
    );
    assert_eq!(straight.lateral.states, vec![V, P, R, Roll]);
    assert_eq!(
        straight.whole.states,
        vec![U, V, W, P, Q, R, Roll, Pitch, Propeller]
    );
    // Gravity along the body as it rolls and pitches.
    let along = |part: &Linear, row, column| part.a.get(row, column).ok_or("an entry");
    assert!((along(&straight.longitudinal, 0, 3)? + 9.72).abs() < 0.03);
    assert!((along(&straight.lateral, 0, 3)? - 9.72).abs() < 0.03);
    let aerosonde = plant(AEROSONDE)?;
    let steady = linearize(&aerosonde, &trim(&aerosonde, target(25.0, None))?)?;
    assert_eq!(steady.whole.states.len(), 8);
    assert_eq!(steady.longitudinal.states, vec![U, W, Q, Pitch]);
    Ok(())
}

// ---------------------------------------------------------------- natural motions

/// A block with the eigenvalues `re ± im·i`, or `re` twice if `im` is zero.
type Block = (f64, f64);

/// A part whose matrix has `blocks` of two rows and then `reals` on its diagonal.
fn part(blocks: &[Block], reals: &[f64], last: StateName) -> Result<Linear, Failure> {
    let size = 2 * blocks.len() + reals.len();
    let entry = |row: usize, column: usize| -> f64 {
        let block = blocks.get(row / 2);
        match (block, row.is_multiple_of(2)) {
            (Some((re, _)), _) if row == column => *re,
            (Some((_, im)), true) if column == row + 1 => *im,
            (Some((_, im)), false) if column + 1 == row => -im,
            (None, _) if row == column => reals.get(row - 2 * blocks.len()).copied().unwrap_or(0.0),
            _ => 0.0,
        }
    };
    let cells = (0..size * size).map(|index| entry(index / size, index % size));
    let entries: Vec<f64> = cells.collect();
    let mut states = vec![StateName::U; size - 1];
    states.push(last);
    Ok(Linear {
        states,
        a: DenseMatrix::from_rows(entries, size)?,
        b: DenseMatrix::from_rows(vec![0.0; size], 1)?,
    })
}

fn names(longitudinal: Linear, lateral: Linear) -> Result<[Vec<ModeName>; 2], Failure> {
    let model = LinearModel {
        whole: longitudinal.clone(),
        longitudinal,
        lateral,
        coupling: 0.0,
    };
    let found = modes(&model)?;
    let of = |list: &[Mode]| list.iter().map(|mode| mode.name).collect();
    Ok([of(&found.longitudinal), of(&found.lateral)])
}

#[test]
fn motions_are_named_by_their_order() -> Result<(), Failure> {
    use ModeName::{DutchRoll, Other, Phugoid, Propeller, Roll, ShortPeriod, Spiral};
    let classic = names(
        part(&[(-0.1, 0.5), (-4.0, 8.0)], &[], StateName::Pitch)?,
        part(&[(-1.0, 4.0)], &[0.1, -20.0], StateName::Roll)?,
    )?;
    assert_eq!(
        classic,
        [vec![ShortPeriod, Phugoid], vec![Roll, DutchRoll, Spiral]]
    );
    // With a propeller, and with the roll and the spiral joined into a second oscillation.
    let joined = names(
        part(&[(-0.1, 0.5), (-4.0, 8.0)], &[-50.0], StateName::Propeller)?,
        part(&[(-1.0, 4.0), (-1.0, 0.5)], &[], StateName::Roll)?,
    )?;
    assert_eq!(
        joined,
        [
            vec![Propeller, ShortPeriod, Phugoid],
            vec![DutchRoll, Other]
        ]
    );
    // A short period, or a phugoid, that no longer oscillates.
    let split = |pair: Block, reals: [f64; 2]| -> Result<Vec<ModeName>, Failure> {
        let lateral = part(&[], &[-1.0, -2.0, -3.0, -4.0], StateName::Roll)?;
        let [longitudinal, others] = names(part(&[pair], &reals, StateName::Pitch)?, lateral)?;
        assert_eq!(others, vec![Other; 4]);
        Ok(longitudinal)
    };
    assert_eq!(
        split((-0.1, 0.5), [-9.0, -3.0])?,
        vec![Other, Other, Phugoid]
    );
    assert_eq!(
        split((-4.0, 8.0), [-0.5, 0.2])?,
        vec![ShortPeriod, Other, Other]
    );
    Ok(())
}

#[test]
fn a_motions_numbers() {
    let mode = |re, im| Mode {
        name: ModeName::Other,
        eigenvalue: Complex { re, im },
    };
    let oscillating = mode(-3.0, 4.0);
    assert!((oscillating.frequency_rad_s() - 5.0).abs() < 1e-15);
    assert!((oscillating.damping() - 0.6).abs() < 1e-15);
    let period = oscillating.period_s();
    assert!(period.is_some_and(|period| (period - core::f64::consts::FRAC_PI_2).abs() < 1e-15));
    // e^{−3t} = ½ there.
    assert!((libm::exp(-3.0 * oscillating.half_time_s()) - 0.5).abs() < 1e-15);
    let growing = mode(0.2, 0.0);
    assert!((growing.damping() + 1.0).abs() < 1e-15 && growing.period_s().is_none());
    assert!((libm::exp(-0.2 * growing.half_time_s()) - 2.0).abs() < 1e-15);
    let neutral = mode(0.0, 0.0);
    assert!(neutral.damping().abs() <= 0.0 && neutral.half_time_s().is_infinite());
}

#[test]
fn a_report_as_a_table_and_as_a_root_locus() -> Result<(), Failure> {
    let plant = plant(X8)?;
    let wanted = target(18.0, None);
    let found = modes(&linearize(&plant, &trim(&plant, wanted)?)?)?;
    let roll = found.find(ModeName::Roll).ok_or("a roll")?;
    // The source's own roll, spiral and Dutch roll are −17.5, −0.42 and −0.84 ± 3.73i at 17.9 m/s.
    assert!((roll.eigenvalue.re + 17.5).abs() < 0.5, "{roll:?}");
    assert_eq!(found.find(ModeName::Other), None);
    let lines: Vec<String> = found.table().lines().map(str::to_owned).collect();
    assert_eq!(lines.len(), 8);
    assert!(lines[0].starts_with("| Mode | Eigenvalue (1/s) |"));
    let row = format!("| roll | −{:.3} |", -roll.eigenvalue.re);
    assert!(lines.iter().any(|line| line.starts_with(&row)), "{lines:?}");
    let slow = found.find(ModeName::Phugoid).ok_or("a phugoid")?;
    let pair = format!("−{:.3} ± {:.3}i", -slow.eigenvalue.re, slow.eigenvalue.im);
    let phugoid = lines.iter().find(|line| line.starts_with("| phugoid |"));
    assert!(phugoid.is_some_and(|line| line.contains(&pair) && line.ends_with("to half |")));
    let points = locus_points(&plant, wanted)?;
    assert_eq!(points.lines().count(), 6);
    assert_eq!(LOCUS_HEADER.matches(',').count(), 3);
    let exact = format!("18,roll,{:?},0.0", roll.eigenvalue.re);
    assert!(points.lines().any(|line| line == exact), "{points}");
    // An unstable spiral doubles, and the Aerosonde's line has no propeller.
    let aerosonde = self::plant(AEROSONDE)?;
    let other = modes(&linearize(
        &aerosonde,
        &trim(&aerosonde, target(25.0, None))?,
    )?)?;
    let table = other.table();
    assert!(table.contains("| spiral | 0.09") && table.contains(" to double |"));
    assert!(!table.contains("propeller"));
    Ok(())
}
