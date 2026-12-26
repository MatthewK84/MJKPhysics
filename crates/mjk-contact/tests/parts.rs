//! What a scene tells of a crash, and bodies that lose a part
//! ([#60](https://github.com/MatthewK84/MJKPhysics/issues/60)): the energy that contacts take, which
//! shapes touch, and shapes that stop being solid.

use mjk_contact::{
    BodyId, ContactWorld, Fixture, Joint, JointEnd, Material, Shape, ShapeError, Touch,
};
use mjk_dynamics::RigidBodyState;
use mjk_dynamics::mass::MassProperties;
use mjk_math::{Body, Mat3, Part, Rotation, Vec3, World};

type Failure = Box<dyn std::error::Error>;

const DT_S: f64 = 1e-3;

fn props(mass_kg: f64, inertia_kg_m2: f64) -> Result<MassProperties, Failure> {
    let inertia = Mat3::from_diagonal([inertia_kg_m2; 3]);
    let made = MassProperties::new(mass_kg, Vec3::zero(), inertia);
    made.map_err(|problem| format!("{problem:?}").into())
}

fn ball(radius_m: f64, x: f64) -> Result<(Fixture, Material), ShapeError> {
    let fixture = Fixture {
        shape: Shape::sphere(radius_m)?,
        position_m: Vec3::new(x, 0.0, 0.0),
        q_bp: Rotation::identity(),
    };
    let material = Material {
        friction: 0.4,
        restitution: 0.3,
        spring: None,
    };
    Ok((fixture, material))
}

fn moving(position_m: [f64; 3], velocity_m_s: [f64; 3]) -> RigidBodyState {
    RigidBodyState {
        velocity_m_s: Vec3::from_array(velocity_m_s),
        ..RigidBodyState::at_rest(Vec3::from_array(position_m), Rotation::identity())
    }
}

/// A step of bodies on which nothing acts but the scene.
fn step(world: &mut ContactWorld, bodies: &mut [(BodyId, RigidBodyState)]) {
    for (body, state) in bodies.iter() {
        let free = RigidBodyState {
            position_m: state.position_m + state.velocity_m_s * DT_S,
            q_wb: state.q_wb.plus(state.omega_rad_s * DT_S),
            ..*state
        };
        world.place(*body, state, &free);
    }
    world.solve(DT_S);
    for (body, state) in bodies {
        *state = world.state(*body).unwrap_or(*state);
    }
}

/// The energy of a body of `mass_kg` that is alike about all its axes, J.
fn moving_j(state: &RigidBodyState, (mass_kg, inertia_kg_m2): (f64, f64)) -> f64 {
    let turning = inertia_kg_m2 * state.omega_rad_s.norm_squared();
    0.5 * (mass_kg * state.velocity_m_s.norm_squared() + turning)
}

/// The energy that two spinning balls lose where they meet, and that the wall takes from one of them, is
/// what the scene says, Eq. (CON-12).
#[test]
fn the_touches_account_for_the_energy() -> Result<(), Failure> {
    let (light, heavy) = ((1.0, 0.004), (3.0, 0.02));
    let mut world = ContactWorld::new();
    let one = world.add_body(&props(light.0, light.1)?, &[ball(0.1, 0.0)?])?;
    let other = world.add_body(&props(heavy.0, heavy.1)?, &[ball(0.1, 0.0)?])?;
    let (wall, material) = ball(1.0, 0.0)?;
    let place = (
        Vec3::new(1.5, 0.0, 0.0),
        Rotation::<World, Part>::identity(),
    );
    world.add_fixed(wall.shape, place, material);
    let mut spinning = moving([-0.4, 0.05, 0.0], [4.0, 0.0, 0.3]);
    spinning.omega_rad_s = Vec3::new(20.0, -5.0, 40.0);
    let mut bodies = [(one, spinning), (other, moving([0.0; 3], [0.0; 3]))];
    let total_j = |both: &[(BodyId, RigidBodyState); 2]| {
        let [(_, first), (_, second)] = both;
        moving_j(first, light) + moving_j(second, heavy)
    };
    let (mut with_wall, mut between) = (0, 0);
    for tick in 0..2000 {
        let before_j = total_j(&bodies);
        step(&mut world, &mut bodies);
        let taken_j: f64 = world.touches().map(|touch| touch.taken_j).sum();
        let lost_j = before_j - total_j(&bodies);
        assert!(
            (lost_j - taken_j).abs() < 1e-12,
            "{tick}: {lost_j} {taken_j}"
        );
        with_wall += world.touches().filter(|own| own.first.is_none()).count();
        between += world.touches().filter(|own| own.first.is_some()).count();
    }
    assert!(with_wall > 0 && between > 0, "{with_wall} {between}");
    Ok(())
}

/// The one touch of the scene.
fn only(world: &ContactWorld) -> Result<Touch, Failure> {
    assert_eq!(world.touches().count(), 1);
    Ok(world.touches().next().ok_or("a touch")?)
}

/// A touch tells the numbers of the two shapes, those of the first body in it first.
#[test]
fn a_touch_names_its_shapes() -> Result<(), Failure> {
    let mut world = ContactWorld::new();
    let props = props(1.0, 0.01)?;
    let level = Rotation::<World, Part>::identity();
    let aside = ball(0.1, 0.0)?;
    world.add_fixed(aside.0.shape, (Vec3::new(9.0, 0.0, 0.0), level), aside.1);
    let one = world.add_body(&props, &[ball(0.1, 0.0)?, ball(0.1, 1.0)?, ball(0.1, 2.0)?])?;
    let other = world.add_body(&props, &[ball(0.1, 5.0)?, ball(0.1, 0.0)?])?;
    let (post, material) = ball(0.1, 0.0)?;
    world.add_fixed(post.shape, (Vec3::new(1.0, 0.0, 0.19), level), material);
    // The first body's middle shape lies on the post.
    let far = moving([0.0, 50.0, 0.0], [0.0; 3]);
    step(
        &mut world,
        &mut [(one, moving([0.0; 3], [0.0, 0.0, 1.0])), (other, far)],
    );
    let touch = only(&world)?;
    assert_eq!((touch.first, touch.second), (None, Some(one)));
    assert_eq!(touch.shapes, [1, 1]);
    // Now its last one touches the second of the other body, away from the post.
    let at = moving([0.0, 0.0, -20.0], [0.0; 3]);
    let beside = moving([2.19, 0.0, -20.0], [-1.0, 0.0, 0.0]);
    step(&mut world, &mut [(one, at), (other, beside)]);
    let later = only(&world)?;
    let named = [(later.first, 2), (later.second, 1)];
    assert_eq!(named, [(Some(one), 2), (Some(other), 1)]);
    assert_eq!(later.shapes, [2, 1]);
    Ok(())
}

/// Nothing touches a shape that is not solid, and only that one: not the world and not a body.
#[test]
fn a_shape_can_stop_being_solid() -> Result<(), Failure> {
    let mut world = ContactWorld::new();
    let props = props(1.0, 0.01)?;
    let one = world.add_body(&props, &[ball(0.1, 0.0)?, ball(0.1, 1.0)?])?;
    let other = world.add_body(&props, &[ball(0.1, 0.0)?])?;
    let level = Rotation::<World, Part>::identity();
    let (post, material) = ball(0.1, 0.0)?;
    world.add_fixed(post.shape, (Vec3::new(1.0, 0.0, 0.19), level), material);
    let touching = |scene: &mut ContactWorld, x: f64| {
        let still = moving([0.0; 3], [0.0; 3]);
        let beside = moving([x, 0.0, -0.19], [0.0, 0.0, 1.0]);
        step(scene, &mut [(one, still), (other, beside)]);
        scene.touches().count()
    };
    assert_eq!(touching(&mut world, 1.0), 2);
    world.set_solid(one, 1, false);
    assert_eq!(touching(&mut world, 1.0), 0);
    assert_eq!(touching(&mut world, 0.0), 1);
    // There is no third shape, and the other body's is not it.
    world.set_solid(one, 2, false);
    assert_eq!(touching(&mut world, 0.0), 1);
    world.set_solid(one, 1, true);
    assert_eq!(touching(&mut world, 1.0), 2);
    world.let_through(one, other);
    assert_eq!(touching(&mut world, 1.0), 1);
    Ok(())
}

/// A body that has lost a part is as light as it says, and its shapes and its rope stay where they are
/// though its center of mass moves.
#[test]
fn a_body_can_lose_a_part() -> Result<(), Failure> {
    let mut world = ContactWorld::new();
    let smooth = |x: f64| {
        ball(0.1, x).map(|(fixture, material)| {
            let slippery = Material {
                friction: 0.0,
                ..material
            };
            (fixture, slippery)
        })
    };
    let one = world.add_body(&props(3.0, 0.03)?, &[smooth(0.0)?, smooth(1.0)?])?;
    let other = world.add_body(&props(1.0, 0.01)?, &[smooth(0.0)?])?;
    let anchor = |at_m: Vec3<Body>, body| JointEnd { body, at_m };
    let up = Vec3::new(0.0, 0.0, -1.0);
    let ends = [
        anchor(up, None),
        anchor(Vec3::new(0.5, 0.0, 0.0), Some(one)),
    ];
    let rope = world.add_joint(ends, Joint::Rope { length_m: 1.0 })?;
    // The center of mass moves by half a meter, to where the rope is tied.
    let by_m = Vec3::new(0.5, 0.0, 0.0);
    world.reweigh(one, &props(1.0, 0.01)?, by_m);
    let level = RigidBodyState::at_rest(Vec3::zero(), Rotation::identity());
    // The other comes down on the second shape, half a meter from the new center.
    let mut bodies = [
        (one, level),
        (other, moving([0.5, 0.0, -0.3005], [0.0, 0.0, 2.0])),
    ];
    for _ in 0..100 {
        step(&mut world, &mut bodies);
        if world.touches().count() > 0 {
            break;
        }
    }
    let touch = only(&world)?;
    assert_eq!(touch.shapes, [1, 0]);
    let [(_, struck), (_, striker)] = bodies;
    // The rope lets it go down no farther than it hangs: it is tied at the center, and taut.
    let [pull, _] = world.joint_impulses(rope).ok_or("the rope")?;
    assert!(pull.z < 0.0, "{pull:?}");
    assert!(struck.velocity_m_s.norm() < 1e-4, "{struck:?}");
    // It turns about the rope's end, by the blow at half a meter on its new inertia.
    let turning = 0.5 * touch.impulse_n_s.z.abs() / 0.01;
    assert!(
        (struck.omega_rad_s.y.abs() - turning).abs() < 1e-9,
        "{struck:?} {turning}"
    );
    let lost = 2.0 - striker.velocity_m_s.z;
    assert!(
        (lost - touch.impulse_n_s.z.abs()).abs() < 1e-9,
        "{striker:?}"
    );
    Ok(())
}

/// A body that is lighter than it was flies off the faster: the blow it gets is its new mass by its
/// new speed.
#[test]
fn a_lighter_body_flies_off_faster() -> Result<(), Failure> {
    let mut world = ContactWorld::new();
    let resting = world.add_body(&props(3.0, 0.03)?, &[ball(0.1, 0.0)?])?;
    let flying = world.add_body(&props(1.0, 0.01)?, &[ball(0.1, 0.0)?])?;
    world.reweigh(resting, &props(2.0, 0.02)?, Vec3::zero());
    let mut bodies = [
        (resting, moving([0.0; 3], [0.0; 3])),
        (flying, moving([-0.2005, 0.0, 0.0], [3.0, 0.0, 0.0])),
    ];
    for _ in 0..10 {
        step(&mut world, &mut bodies);
    }
    // Restitution 0.3 between 1 kg at 3 m/s and 2 kg at rest.
    let [(_, struck), (_, striker)] = bodies;
    assert!((struck.velocity_m_s.x - 1.3).abs() < 1e-9, "{struck:?}");
    assert!((striker.velocity_m_s.x - 0.4).abs() < 1e-9, "{striker:?}");
    Ok(())
}
