//! What swings: a weight on a rope, two rods one below the other, and Newton's cradle.

use core::f64::consts::TAU;

use mjk_contact::JointEnd;
use mjk_env::gravity::G0_M_S2;
use mjk_math::{Vec3, World};

use super::super::check::Check;
use super::scene::{Member, Scene, on_world};
use super::{ContactStudyError, STEP_S, STEPS_IN_1_S, surface};

/// The length of every rope and rod, m.
const LENGTH_M: f64 = 1.5;

/// How long the pendulums are watched, s.
const WATCHED_S: u32 = 20;

/// The angle of the first rod in the small swings of two, rad.
const SMALL_RAD: f64 = 1e-3;

/// The balls of the cradle.
pub const BALLS: usize = 5;

/// Their radius, m.
const RADIUS_M: f64 = 0.05;

/// The angle at which the first is let go, rad.
const RAISED_RAD: f64 = 0.2;

/// The gap between the balls of the cradle that has any, m.
const GAP_M: f64 = 2e-3;

/// The speed from which the last ball counts as struck, m/s.
const STRUCK_M_S: f64 = 5e-3;

/// Steps after the last ball begins to move until the speeds are read.
const SETTLED: u32 = 5;

/// What was seen of a swing.
struct Swing {
    period_s: f64,
    /// The greatest change of the first body's distance from where it hangs, m.
    stretch_m: f64,
    /// The greatest change of the energy, J.
    lost_j: f64,
}

/// `g₀/L` of [`LENGTH_M`], 1/s².
fn square_1_s2() -> f64 {
    G0_M_S2 / LENGTH_M
}

/// The share of a step in a slow swing, `ω₀·h`: how far velocities are ahead of positions.
fn ahead() -> f64 {
    square_1_s2().sqrt() * STEP_S
}

/// Where the first body hangs, m.
fn hangs_m(scene: &Scene) -> Vec3<World> {
    let place = scene.bodies.first().map(|own| own.state.position_m);
    place.unwrap_or_else(Vec3::zero)
}

/// Lets `scene` swing, and takes the period from the first body's ways through the middle.
fn watch(mut scene: Scene) -> Swing {
    let started_j = scene.energy_j();
    let mut before = hangs_m(&scene);
    let reach_m = before.norm();
    let mut crossings: Vec<f64> = Vec::new();
    let (mut stretch_m, mut lost_j) = (0.0_f64, 0.0_f64);
    for step in 1..=WATCHED_S * STEPS_IN_1_S {
        scene.step();
        lost_j = lost_j.max((scene.energy_j() - started_j).abs());
        let place = hangs_m(&scene);
        stretch_m = stretch_m.max((place.norm() - reach_m).abs());
        if before.x.is_sign_negative() != place.x.is_sign_negative() {
            crossings.push(f64::from(step) - place.x / (place.x - before.x));
        }
        before = place;
    }
    let halves = crossings.iter().skip(1).fold(0.0, |sum, _| sum + 1.0);
    let ends = crossings.first().zip(crossings.last());
    let steps = ends.map_or(f64::NAN, |(early, late)| late - early);
    Swing {
        period_s: 2.0 * STEP_S * steps / halves,
        stretch_m,
        lost_j,
    }
}

/// The exact period of a weight on a rope let go at `angle_rad`: the complete elliptic integral,
/// by the arithmetic–geometric mean.
fn period_s(angle_rad: f64) -> f64 {
    let (mut one, mut other) = (1.0_f64, libm::cos(0.5 * angle_rad));
    for _ in 0..8 {
        (one, other) = (0.5 * (one + other), (one * other).sqrt());
    }
    TAU / (square_1_s2().sqrt() * one)
}

/// A weight on a rope, let go at `angle_rad`: its period, the rope and the energy.
fn weight(angle_rad: f64) -> Result<[Check; 3], ContactStudyError> {
    let mut scene = Scene::new();
    let hang = Vec3::new(libm::sin(angle_rad), 0.0, libm::cos(angle_rad)) * LENGTH_M;
    let body = scene.add_weight(hang)?;
    scene.tie(body, Vec3::zero(), LENGTH_M)?;
    let swing = watch(scene);
    let name = |what: &str| format!("{what} of a weight on a rope, let go at {angle_rad} rad");
    let height_j = G0_M_S2 * LENGTH_M * (1.0 - libm::cos(angle_rad));
    let late = ahead() * ahead() / 24.0;
    let why_s = format!(
        "Eq. (VAL-14). A step of the second order is off by (ω₀·h)²/24 = {late:.1e} in a slow swing; \
         ten times that, rounded up to a power of ten."
    );
    let why_m = "Eq. (JNT-1). Rounding, ε·L over 20000 steps, 4e-12 m.";
    Ok([
        Check::new(&name("Period"), period_s(angle_rad), swing.period_s, "s")
            .relative()
            .with_tolerance(1e-5, why_s),
        Check::new(&name("Stretch"), 0.0, swing.stretch_m, "m")
            .with_tolerance(1e-11, why_m.to_owned()),
        Check::drift(&name("Energy"), swing.lost_j / height_j).with_tolerance(4e-3, why_energy()),
    ])
}

/// Why an energy may change.
fn why_energy() -> String {
    format!(
        "Conservation. The velocities are up to a step ahead of the positions, so the energy of the \
         swing comes and goes by up to ω₀·h = {:.1e}.",
        ahead()
    )
}

/// The pendulum, swinging a little and a lot.
///
/// # Errors
///
/// Only if a scene could not be made.
pub fn pendulums() -> Result<Vec<Check>, ContactStudyError> {
    let checks = [weight(0.05)?, weight(1.5)?];
    Ok(checks.into_iter().flatten().collect())
}

/// Two rods one below the other, each at its angle from the vertical, rad.
fn rods([upper_rad, lower_rad]: [f64; 2]) -> Result<Scene, ContactStudyError> {
    let mut scene = Scene::new();
    let top = (on_world(Vec3::zero()), Vec3::<World>::zero());
    let upper = scene.add_rod(top, LENGTH_M, upper_rad)?;
    let between = JointEnd {
        body: Some(upper),
        at_m: Vec3::new(0.0, 0.0, 0.5 * LENGTH_M),
    };
    let elbow_m = Vec3::new(libm::sin(upper_rad), 0.0, libm::cos(upper_rad)) * LENGTH_M;
    scene.add_rod((between, elbow_m), LENGTH_M, lower_rad)?;
    Ok(scene)
}

/// The double pendulum: the periods of its two small swings, and its energy when it tumbles.
///
/// # Errors
///
/// Only if a scene could not be made.
pub fn double_pendulum() -> Result<Vec<Check>, ContactStudyError> {
    let mut checks = Vec::new();
    for (way, side) in [("together", -1.0), ("against each other", 1.0)] {
        let root = 3.0 + side * 6.0 / 7.0_f64.sqrt();
        let angles = [SMALL_RAD, SMALL_RAD * 3.0 * root / (3.0 - 2.0 * root)];
        let wanted_s = TAU / (root * square_1_s2()).sqrt();
        let swing = watch(rods(angles)?);
        let why = format!(
            "Eq. (VAL-15). The step is off by (ω·h)²/24, at most {:.1e}, and the angles of a few \
             thousandths by about as much.",
            6.0 * ahead() * ahead() / 24.0
        );
        let name = format!("Period of two rods that swing {way}");
        let check = Check::new(&name, wanted_s, swing.period_s, "s").relative();
        checks.push(check.with_tolerance(1e-5, why));
    }
    let swing = watch(rods([1.5, 1.5])?);
    // What the two rods' weights give on the way from there to hanging down.
    let height_j = 2.0 * G0_M_S2 * LENGTH_M * (1.0 - libm::cos(1.5));
    let name = "Energy of two rods let go at 1.5 rad, which tumble";
    let why = "Conservation. As for the weights, with rods that turn at up to 13 rad/s: 1.3e-2."
        .to_owned();
    let check = Check::drift(name, swing.lost_j / height_j);
    checks.push(check.with_tolerance(2e-2, why));
    Ok(checks)
}

/// The cradle with `gap_m` between its balls, once the blow has gone through: the speeds along the
/// row, over that at which the first came.
fn struck(gap_m: f64) -> Result<[f64; BALLS], ContactStudyError> {
    let hard = surface(0.0, 1.0);
    let mut scene = Scene::new();
    let along = [0.0, 1.0, 2.0, 3.0, 4.0].map(|ball| ball * (2.0 * RADIUS_M + gap_m));
    for along_m in along {
        let angle_rad = if along_m > 0.0 { 0.0 } else { -RAISED_RAD };
        let hang = Vec3::new(libm::sin(angle_rad), 0.0, libm::cos(angle_rad)) * LENGTH_M;
        let from_m = Vec3::new(along_m, 0.0, 0.0);
        let body = scene.add_ball(RADIUS_M, hard, from_m + hang)?;
        scene.tie(body, from_m, LENGTH_M)?;
    }
    let came_m_s = 2.0 * (G0_M_S2 * LENGTH_M).sqrt() * libm::sin(0.5 * RAISED_RAD);
    let mut moving = 0;
    for _ in 0..STEPS_IN_1_S {
        scene.step();
        let is_moving = |own: &Member| own.speed_m_s().total_cmp(&STRUCK_M_S).is_gt();
        moving += u32::from(scene.bodies.last().is_some_and(is_moving));
        if moving == SETTLED {
            break;
        }
    }
    let mut speeds = [f64::NAN; BALLS];
    for (speed, own) in speeds.iter_mut().zip(&scene.bodies) {
        *speed = own.state.velocity_m_s.x / came_m_s;
    }
    Ok(speeds)
}

/// Newton's cradle: with gaps between its balls, what the blow does; and with none, what of it is
/// kept, and the speeds of the balls over that at which the first came.
///
/// # Errors
///
/// Only if a scene could not be made.
pub fn cradle() -> Result<(Vec<Check>, [f64; BALLS]), ContactStudyError> {
    let sum = |speeds: &[f64; BALLS]| speeds.iter().sum::<f64>();
    let squares = |speeds: &[f64; BALLS]| speeds.iter().map(|speed| speed * speed).sum::<f64>();
    let apart = struck(GAP_M)?;
    let touching = struck(0.0)?;
    let [first, .., last] = apart;
    let turned = 1e-3 * f64::from(SETTLED) * square_1_s2().sqrt();
    let why = format!(
        "Eq. (VAL-16). Until the speeds are read the balls swing on by up to {turned:.2} rad, which \
         takes less than 1e-3 of the speed."
    );
    let gained = (squares(&touching) - 1.0).max(0.0);
    let row = |name: &str, [wanted, found]: [f64; 2], unit: &'static str| {
        Check::new(&format!("Newton's cradle, {name}"), wanted, found, unit)
            .with_tolerance(1e-3, why.clone())
    };
    let checks = vec![
        row(
            "balls 2 mm apart: first ball after the blow",
            [0.0, first],
            "of v",
        ),
        row("balls 2 mm apart: last ball", [1.0, last], "of v"),
        row(
            "balls touching: sum of the speeds",
            [1.0, sum(&touching)],
            "of v",
        ),
        row("balls touching: energy gained", [0.0, gained], "of its own"),
    ];
    Ok((checks, touching))
}
