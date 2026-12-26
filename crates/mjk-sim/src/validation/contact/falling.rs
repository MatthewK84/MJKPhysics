//! What falls, slides, stands and topples: a bouncing ball, a block on an incline, a tower and an
//! overhanging block.

use core::f64::consts::TAU;

use mjk_env::gravity::G0_M_S2;
use mjk_math::Vec3;

use super::super::check::Check;
use super::scene::Scene;
use super::{ContactStudyError, STEP_S, STEPS_IN_1_S, surface, turning_point};

/// The ball's radius, m.
const RADIUS_M: f64 = 0.1;

/// Half the side of a block, m.
const HALF_M: f64 = 0.1;

/// The blocks of the tower.
const BLOCKS: u32 = 10;

/// The slope that blocks slide down, rad.
const SLOPE_RAD: f64 = 0.4;

/// The coefficient of friction they slide with.
const FRICTION: f64 = 0.2;

/// The speed from which a block counts as sliding, m/s.
const SLIDING_M_S: f64 = 5e-4;

/// How high a ball that bounces back at `restitution` rises, let go 1 m above the ground, m.
fn bounce_m(restitution: f64) -> Result<f64, ContactStudyError> {
    let mut scene = Scene::on_ground(surface(0.5, 0.0), 0.0);
    let above = Vec3::new(0.0, 0.0, -1.0 - RADIUS_M);
    scene.add_ball(RADIUS_M, surface(0.5, restitution), above)?;
    let mut top_m = 0.0_f64;
    let mut has_bounced = false;
    // It lands after 0.45 s, and is at the top again after 0.9 s at the latest.
    for _ in 0..STEPS_IN_1_S {
        scene.step();
        for ball in &scene.bodies {
            has_bounced |= ball.state.velocity_m_s.z.is_sign_negative();
            let height_m = -ball.state.position_m.z - RADIUS_M;
            top_m = if has_bounced {
                top_m.max(height_m)
            } else {
                top_m
            };
        }
    }
    Ok(top_m)
}

/// The bouncing ball: it rises to `e²·h`.
///
/// # Errors
///
/// Only if the scene could not be made.
pub fn bounces() -> Result<Vec<Check>, ContactStudyError> {
    let landing_m_s = (2.0 * G0_M_S2).sqrt();
    let bound = 2.0 * G0_M_S2 * STEP_S / landing_m_s;
    let why = format!(
        "Eq. (VAL-10). The ball lands within a step, so its speed is right to one step of falling, \
         g₀·h = {:.1e} m/s of {landing_m_s:.2}, and its height to twice that share, {bound:.1e}.",
        G0_M_S2 * STEP_S
    );
    let check = |restitution: f64| {
        let name = format!("Bounce of a ball let go at 1 m, e = {restitution}");
        let top_m = bounce_m(restitution)?;
        let check = Check::new(&name, restitution * restitution, top_m, "m").relative();
        Ok(check.with_tolerance(5e-3, why.clone()))
    };
    [0.3, 0.5, 0.8, 1.0].into_iter().map(check).collect()
}

/// A block on a slope of `slope_rad` with the coefficient `friction`, 1 s after it was let go: how
/// far it is, m, and how fast, m/s.
fn slide(friction: f64, slope_rad: f64) -> Result<[f64; 2], ContactStudyError> {
    let rough = surface(friction, 0.0);
    let mut scene = Scene::on_ground(rough, slope_rad);
    scene.add_cube(HALF_M, rough, Vec3::new(0.0, 0.0, -HALF_M))?;
    for _ in 0..STEPS_IN_1_S {
        scene.step();
    }
    let state = scene.bodies.first().map(|own| own.state);
    Ok(state.map_or([f64::NAN; 2], |own| [own.position_m.x, own.velocity_m_s.x]))
}

/// The block on an incline: it slides from the angle of friction on, as fast as Coulomb says.
///
/// # Errors
///
/// Only if a scene could not be made.
pub fn incline() -> Result<Vec<Check>, ContactStudyError> {
    let why_angle = format!(
        "Eq. (VAL-11). A block counts as sliding from {:.1} mm/s after 1 s on, which takes \
         {:.1e} rad beyond the angle of friction; the solver's last change, 10⁻⁷ m/s a step, adds at \
         most 1e-5 rad.",
        SLIDING_M_S * 1e3,
        SLIDING_M_S / G0_M_S2
    );
    let mut checks = Vec::new();
    for friction in [0.3, 0.6, 1.0] {
        let slides = |slope_rad: f64| {
            Ok(slide(friction, slope_rad)?[1]
                .total_cmp(&SLIDING_M_S)
                .is_gt())
        };
        let found: Result<f64, ContactStudyError> = turning_point([0.0, 1.0], slides);
        let name = format!("Slope from which a block slides, μ = {friction}");
        let check = Check::new(&name, libm::atan(friction), found?, "rad");
        checks.push(check.with_tolerance(1e-4, why_angle.clone()));
    }
    let [_, slid_m_s] = slide(FRICTION, SLOPE_RAD)?;
    let along = libm::sin(SLOPE_RAD) - FRICTION * libm::cos(SLOPE_RAD);
    let name = format!("Speed after sliding 1 s down {SLOPE_RAD} rad, μ = {FRICTION}");
    let why =
        "Eq. (VAL-12). The solver stops at changes below 10⁻⁷ m/s: over 1000 steps, 1e-4 m/s.";
    let check = Check::new(&name, G0_M_S2 * along, slid_m_s, "m/s");
    checks.push(check.with_tolerance(1e-4, why.to_owned()));
    Ok(checks)
}

/// The tower: ten blocks on top of each other stand.
///
/// # Errors
///
/// Only if the scene could not be made.
pub fn tower() -> Result<Vec<Check>, ContactStudyError> {
    let rough = surface(0.5, 0.0);
    let mut scene = Scene::on_ground(rough, 0.0);
    let height_m = |block: u32| HALF_M * (2.0 * f64::from(block) + 1.0);
    for block in 0..BLOCKS {
        scene.add_cube(HALF_M, rough, Vec3::new(0.0, 0.0, -height_m(block)))?;
    }
    for _ in 0..STEPS_IN_1_S {
        scene.step();
    }
    let ground_n = scene.ground_n();
    let mut fastest_m_s = 0.0_f64;
    for _ in 0..STEPS_IN_1_S {
        scene.step();
        fastest_m_s = fastest_m_s.max(scene.fastest_m_s());
    }
    let top_m = scene.bodies.last().map(|own| -own.state.position_m.z);
    let weight_n = f64::from(BLOCKS) * G0_M_S2;
    let why_n = "Eq. (VAL-13). The push is off by what the blocks still speed up or slow down: less than \
                 0.1 mm/s in 0.1 s, times 10 kg, 1e-2 N.";
    let why_m_s = "Statics. Slower than 2 mm/s, a block counts as still.";
    let why_m = "Statics. In the first second the solver runs out of passes, and the blocks settle into \
                 each other. Nothing bounds how far; the limit is 1 % of a block.";
    let top_m = top_m.unwrap_or(f64::NAN);
    Ok(vec![
        Check::new("Ground under ten blocks after 1 s", weight_n, ground_n, "N")
            .with_tolerance(1e-2, why_n.to_owned()),
        Check::new(
            "Greatest speed of a block after that",
            0.0,
            fastest_m_s,
            "m/s",
        )
        .with_tolerance(2e-3, why_m_s.to_owned()),
        Check::new("Height of the top one", height_m(BLOCKS - 1), top_m, "m")
            .with_tolerance(2e-3, why_m.to_owned()),
    ])
}

/// True if a block falls that sticks out by `overhang_m` over the edge of the one below.
fn topples(overhang_m: f64) -> Result<bool, ContactStudyError> {
    let rough = surface(0.5, 0.0);
    let mut scene = Scene::on_ground(rough, 0.0);
    scene.add_cube(HALF_M, rough, Vec3::new(0.0, 0.0, -HALF_M))?;
    scene.add_cube(HALF_M, rough, Vec3::new(overhang_m, 0.0, -3.0 * HALF_M))?;
    for _ in 0..3 * STEPS_IN_1_S {
        scene.step();
    }
    let top_m = scene.bodies.last().map(|own| -own.state.position_m.z);
    Ok(top_m.is_none_or(|height_m| height_m.total_cmp(&(2.9 * HALF_M)).is_lt()))
}

/// The overhanging block: it falls once its center is past the edge.
///
/// # Errors
///
/// Only if a scene could not be made.
pub fn overhang() -> Result<Check, ContactStudyError> {
    let found = turning_point([0.0, 2.0 * HALF_M], topples)?;
    // How far a contact gives way under one block: its frequency is an eighth of the steps'.
    let angular = 0.125 * TAU / STEP_S;
    let sunk_m = G0_M_S2 / (angular * angular);
    let why = format!(
        "Statics. A contact gives way under a block by g₀/ω_c² = {sunk_m:.1e} m, Eq. (CON-4). Loaded \
         at the edge, both blocks lean outward by a few times that over their side of 0.2 m, which \
         0.3 m up is less than 1e-4 m."
    );
    let check = Check::new("Overhang from which a block topples", HALF_M, found, "m");
    Ok(check.with_tolerance(1e-4, why))
}
