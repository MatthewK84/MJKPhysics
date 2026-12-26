//! Bodies with several shapes, and when moving ones meet.

use mjk_contact::{Fixture, Shape, distance, impact};
use mjk_dynamics::RigidBodyState;
use mjk_math::{Body, EulerAngles, Rotation, Vec3, World};

type Failure = Box<dyn std::error::Error>;

fn centered(shape: Shape) -> Fixture {
    Fixture {
        shape,
        position_m: Vec3::zero(),
        q_bp: Rotation::identity(),
    }
}

fn still(x: f64, y: f64, z: f64) -> RigidBodyState {
    RigidBodyState::at_rest(Vec3::new(x, y, z), Rotation::identity())
}

fn angles(yaw_rad: f64, pitch_rad: f64, roll_rad: f64) -> EulerAngles {
    EulerAngles {
        yaw_rad,
        pitch_rad,
        roll_rad,
    }
}

/// A shape moves and turns with its body.
#[test]
fn a_fixture_follows_its_body() -> Result<(), Failure> {
    let quarter = std::f64::consts::FRAC_PI_2;
    let arm = Fixture {
        shape: Shape::cuboid([0.3, 0.1, 0.1])?,
        position_m: Vec3::<Body>::new(1.0, 0.0, 0.5),
        q_bp: Rotation::from_euler(angles(0.0, quarter, 0.0)),
    };
    let mut state = still(10.0, 20.0, -5.0);
    state.q_wb = Rotation::from_euler(angles(quarter, 0.0, 0.0));
    let placed = arm.placed(&state);
    assert!((placed.position_m - Vec3::new(10.0, 21.0, -4.5)).norm() < 1e-12);
    let bounds = placed.bounds();
    let (low, high) = (bounds.low_m, bounds.high_m);
    assert!((low - Vec3::new(9.9, 20.9, -4.8)).norm() < 1e-12, "{low:?}");
    assert!(
        (high - Vec3::new(10.1, 21.1, -4.2)).norm() < 1e-12,
        "{high:?}"
    );
    // The corner farthest from the center of mass.
    let wanted = (1.1_f64 * 1.1 + 0.1 * 0.1 + 0.8 * 0.8).sqrt();
    assert!(
        (arm.reach_m() - wanted).abs() < 1e-12,
        "{} m",
        arm.reach_m()
    );
    Ok(())
}

/// A fixture reaches from its body's origin to its farthest point.
#[test]
fn a_fixture_reaches_to_its_farthest_point() -> Result<(), Failure> {
    let arm = Fixture {
        shape: Shape::sphere(0.1)?,
        position_m: Vec3::<Body>::new(1.0, 0.0, 0.5),
        q_bp: Rotation::from_euler(angles(0.0, std::f64::consts::FRAC_PI_2, 0.0)),
    };
    let rod = Fixture {
        shape: Shape::capsule(0.3, 0.1)?,
        ..arm
    };
    let end = (1.3_f64 * 1.3 + 0.5 * 0.5).sqrt() + 0.1;
    assert!((rod.reach_m() - end).abs() < 1e-12, "{} m", rod.reach_m());
    // Its other end is the farther one from behind.
    let behind = Fixture {
        position_m: Vec3::new(-1.0, 0.0, 0.5),
        ..rod
    };
    assert!((behind.reach_m() - end).abs() < 1e-12);
    // A shape that lies to one side of its own origin.
    let corners = [
        [3.0, 0.0, 0.0],
        [2.0, 1.0, 0.0],
        [2.0, 0.0, 1.0],
        [2.0, 0.0, 0.0],
    ];
    let wedge = centered(Shape::hull(&corners.map(Vec3::from_array))?);
    let aside = Fixture {
        position_m: Vec3::new(1.0, 0.0, 0.0),
        ..wedge
    };
    assert!((aside.reach_m() - 4.0).abs() < 1e-12);
    let ground = centered(Shape::HalfSpace);
    assert!(ground.reach_m().is_infinite());
    assert!(
        ground
            .placed(&still(10.0, 20.0, -5.0))
            .bounds()
            .size_m()
            .x
            .is_infinite()
    );
    Ok(())
}

/// The second criterion of #55: a Crazyflie at 20 m/s, spinning, meets a wall 0.1 m thick at 1 kHz
/// wherever the steps fall, in exactly one of them, at the time it should. So it does a wall
/// of 1 mm that one step of 20 mm would jump.
#[test]
fn a_crazyflie_does_not_pass_through_a_wall() -> Result<(), Failure> {
    let drone = centered(Shape::cuboid([0.05, 0.05, 0.015])?);
    for thickness_m in [0.1, 0.001] {
        let wall = centered(Shape::cuboid([0.5 * thickness_m, 2.0, 2.0])?);
        let standing = still(0.5 * thickness_m, 0.0, 0.0);
        for phase in 0..50_u32 {
            let mut state = still(-0.4 - f64::from(phase) * 4e-4, 0.3, 0.1);
            state.velocity_m_s = Vec3::new(20.0, 0.0, 0.0);
            state.omega_rad_s = Vec3::new(30.0, 0.0, 0.0);
            let wanted_s = (-state.position_m.x - 0.05) / 20.0;
            let mut hits = Vec::new();
            for step in 0..60_u32 {
                let met = impact((&drone, &state), (&wall, &standing), 1e-3);
                hits.extend(met.map(|hit| f64::from(step) * 1e-3 + hit.time_s));
                state.position_m += state.velocity_m_s * 1e-3;
                state.q_wb = state.q_wb.plus(state.omega_rad_s * 1e-3);
            }
            let first = hits.first().ok_or("an impact")?;
            assert!(
                (first - wanted_s).abs() < 1e-6,
                "{first} s for {wanted_s} s"
            );
        }
    }
    Ok(())
}

/// A turning blade reaches a wall beside it by its turn alone.
#[test]
fn a_turning_blade_meets_a_wall_at_the_angle_it_should() -> Result<(), Failure> {
    let blade = centered(Shape::cuboid([1.0, 0.01, 0.01])?);
    let wall = centered(Shape::HalfSpace);
    // The wall's surface faces west at 0.8 m east.
    let mut standing = still(0.0, 0.8, 0.0);
    standing.q_wb = Rotation::from_euler(angles(0.0, 0.0, -std::f64::consts::FRAC_PI_2));
    let mut state = still(0.0, 0.0, 0.0);
    state.omega_rad_s = Vec3::new(0.0, 0.0, 10.0);
    // The leading corner: 1 m ahead and 1 cm to the east.
    let corner = (1.0_f64 + 1e-4).sqrt();
    let wanted_rad = libm::asin(0.8 / corner) - libm::atan(0.01);
    let hit = impact((&blade, &state), (&wall, &standing), 0.2).ok_or("an impact")?;
    assert!((hit.time_s * 10.0 - wanted_rad).abs() < 1e-4, "{hit:?}");
    assert!(
        (0.0..1.1e-5).contains(&hit.separation.distance_m),
        "{hit:?}"
    );
    assert!(impact((&blade, &state), (&wall, &standing), 0.09).is_none());
    // The same seen from the wall, and with the wall turning instead.
    let turned = impact((&wall, &standing), (&blade, &state), 0.2).ok_or("an impact")?;
    assert!((turned.time_s - hit.time_s).abs() < 1e-9, "{turned:?}");
    Ok(())
}

/// The tip of a long rod moves at its reach times its rate, faster than their sum.
#[test]
fn a_long_rods_tip_stops_at_the_wall() -> Result<(), Failure> {
    let rod = centered(Shape::capsule(4.9, 0.1)?);
    let ground = centered(Shape::HalfSpace);
    let mut state = still(0.0, 0.0, -1.0);
    state.q_wb = Rotation::from_euler(angles(0.0, std::f64::consts::FRAC_PI_2, 0.0));
    state.omega_rad_s = Vec3::new(0.0, 4.0, 0.0);
    let hit = impact((&rod, &state), (&ground, &still(0.0, 0.0, 0.0)), 0.3).ok_or("an impact")?;
    // The round end's middle is 0.1 m above the ground when it touches.
    let wanted_s = libm::asin(0.9 / 4.9) / 4.0;
    assert!((hit.time_s - wanted_s).abs() < 1e-6, "{hit:?}");
    assert!(hit.separation.distance_m > 0.0, "{hit:?}");
    Ok(())
}

#[test]
fn bodies_that_miss_or_part_do_not_meet() -> Result<(), Failure> {
    let ball = centered(Shape::sphere(0.1)?);
    let moving = |x: f64, y: f64, north_m_s: f64| RigidBodyState {
        velocity_m_s: Vec3::<World>::new(north_m_s, 0.0, 0.0),
        ..still(x, y, 0.0)
    };
    let meet = |a: &RigidBodyState, b: &RigidBodyState| impact((&ball, a), (&ball, b), 1.0);
    // Head on: 1.8 m closed at 5 m/s, whichever of them moves.
    let hit = meet(&moving(0.0, 0.0, 3.0), &moving(2.0, 0.0, -2.0)).ok_or("an impact")?;
    assert!((hit.time_s - 0.36).abs() < 1e-5, "{hit:?}");
    assert!(hit.separation.distance_m > 0.0, "{hit:?}");
    assert_eq!(meet(&moving(0.0, 0.0, 0.0), &moving(2.0, 0.0, -1.7)), None);
    assert_eq!(meet(&moving(0.0, 0.0, 5.0), &moving(2.0, 0.21, 0.0)), None);
    assert_eq!(meet(&moving(0.0, 0.0, -1.0), &moving(2.0, 0.0, 1.0)), None);
    assert_eq!(meet(&moving(0.0, 0.0, 0.0), &moving(2.0, 0.0, 0.0)), None);
    // Already in each other, they meet now, wherever they are bound.
    let overlapping = meet(&moving(0.0, 0.0, -1.0), &moving(0.15, 0.0, 1.0)).ok_or("an impact")?;
    assert_eq!(overlapping.time_s.to_bits(), 0.0_f64.to_bits());
    let gap = distance(
        &ball.placed(&still(0.0, 0.0, 0.0)),
        &ball.placed(&still(0.15, 0.0, 0.0)),
    );
    assert_eq!(overlapping.separation, gap);
    Ok(())
}
