//! Bodies at rest stay at rest, sliding ones stop where Coulomb says, and falling ones bounce as
//! high as their material allows ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)).

use mjk_contact::{
    BodyId, ContactWorld, Fixture, HeightField, Material, Ray, Shape, SolveReport, Spring,
};
use mjk_dynamics::RigidBodyState;
use mjk_dynamics::mass::MassProperties;
use mjk_math::{Body, EulerAngles, Mat3, Part, Rotation, StateHash, StateHasher, Vec3, World};

type Failure = Box<dyn std::error::Error>;

const DT_S: f64 = 1e-3;
const GRAVITY_M_S2: f64 = 9.806_65;

fn angles(yaw_rad: f64, pitch_rad: f64, roll_rad: f64) -> EulerAngles {
    EulerAngles {
        yaw_rad,
        pitch_rad,
        roll_rad,
    }
}

const fn material(friction: f64, restitution: f64) -> Material {
    Material {
        friction,
        restitution,
        spring: None,
    }
}

fn centered(shape: Shape) -> Fixture {
    Fixture {
        shape,
        position_m: Vec3::zero(),
        q_bp: Rotation::identity(),
    }
}

/// The mass properties of a solid box with half its sides `half_m`.
fn block(mass_kg: f64, half_m: [f64; 3]) -> Result<MassProperties, Failure> {
    let [x, y, z] = half_m.map(|half| half * half);
    let third = mass_kg / 3.0;
    let inertia = Mat3::from_diagonal([third * (y + z), third * (x + z), third * (x + y)]);
    let props = MassProperties::new(mass_kg, Vec3::zero(), inertia);
    props.map_err(|problem| format!("{problem:?}").into())
}

/// Bodies that fall freely between contacts, exactly: gravity is all that acts.
struct Drop {
    world: ContactWorld,
    bodies: Vec<(BodyId, RigidBodyState)>,
    gravity_m_s2: Vec3<World>,
}

impl Drop {
    fn new(world: ContactWorld) -> Self {
        Self {
            world,
            bodies: Vec::new(),
            gravity_m_s2: Vec3::new(0.0, 0.0, GRAVITY_M_S2),
        }
    }

    /// A box at `state`.
    fn add_box(
        &mut self,
        (mass_kg, half_m): (f64, [f64; 3]),
        surface: Material,
        state: RigidBodyState,
    ) -> Result<(), Failure> {
        let shapes = [(centered(Shape::cuboid(half_m)?), surface)];
        let body = self.world.add_body(&block(mass_kg, half_m)?, &shapes)?;
        self.bodies.push((body, state));
        Ok(())
    }

    fn step(&mut self) -> SolveReport {
        for (body, state) in &self.bodies {
            let velocity_m_s = state.velocity_m_s + self.gravity_m_s2 * DT_S;
            let free = RigidBodyState {
                position_m: state.position_m + (state.velocity_m_s + velocity_m_s) * (0.5 * DT_S),
                velocity_m_s,
                q_wb: state.q_wb.plus(state.omega_rad_s * DT_S),
                ..*state
            };
            self.world.place(*body, state, &free);
        }
        let report = self.world.solve(DT_S);
        for (body, state) in &mut self.bodies {
            *state = self.world.state(*body).unwrap_or(*state);
        }
        report
    }

    fn state(&self, number: usize) -> Result<RigidBodyState, Failure> {
        Ok(self.bodies.get(number).ok_or("a body")?.1)
    }
}

fn resting(position_m: [f64; 3], q_wb: Rotation<World, Body>) -> RigidBodyState {
    RigidBodyState::at_rest(Vec3::from_array(position_m), q_wb)
}

fn on_flat_ground(surface: Material) -> Drop {
    let mut world = ContactWorld::new();
    let level = (Vec3::zero(), Rotation::<World, Part>::identity());
    world.add_fixed(Shape::HalfSpace, level, surface);
    Drop::new(world)
}

/// The first criterion of #57, for a tower: ten boxes settle by less than 2 mm, and then stand
/// without a stir.
#[test]
fn a_tower_of_ten_boxes_stands_still() -> Result<(), Failure> {
    let rough = material(0.5, 0.0);
    let mut scene = on_flat_ground(rough);
    let places = (0..10_u32).map(|level| -0.1 - 0.2 * f64::from(level));
    let places: Vec<Vec3<World>> = places.map(|z| Vec3::new(0.0, 0.0, z)).collect();
    for place in &places {
        let state = RigidBodyState::at_rest(*place, Rotation::identity());
        scene.add_box((1.0, [0.1; 3]), rough, state)?;
    }
    for tick in 1..=3000_u32 {
        let report = scene.step();
        assert_eq!(report.dropped, 0);
        let is_settled = tick > 1400;
        // Until it is settled no box is faster than one step of falling.
        let most_m_s = if is_settled { 0.0 } else { GRAVITY_M_S2 * DT_S };
        for (_, state) in &scene.bodies {
            assert!(state.velocity_m_s.norm() < most_m_s + 1e-12, "{tick}");
        }
        assert_eq!(report.asleep, if is_settled { 10 } else { report.asleep });
        // Between sleepers there is nothing to do: one pass in each of the three rounds.
        let is_idle = report.iterations == 3 && report.residual_m_s <= 0.0;
        assert!(!is_settled || is_idle, "{report:?}");
    }
    for ((_, state), place) in scene.bodies.iter().zip(&places) {
        let moved = state.position_m - *place;
        assert!(moved.norm() < 2e-3, "{moved:?}");
        assert!(moved.x.abs() + moved.y.abs() < 1e-4, "{moved:?}");
    }
    Ok(())
}

/// A quad of 2 kg on four round feet, its center 0.21 m above them.
fn add_quad(scene: &mut Drop, surface: Material, state: RigidBodyState) -> Result<(), Failure> {
    let inertia = Mat3::from_diagonal([0.02, 0.022, 0.035]);
    let props = MassProperties::new(2.0, Vec3::zero(), inertia);
    let props = props.map_err(|problem| format!("{problem:?}"))?;
    let mut feet = Vec::new();
    for (x, y) in [(0.15, 0.12), (0.15, -0.12), (-0.15, -0.12), (-0.15, 0.12)] {
        let foot = Fixture {
            position_m: Vec3::new(x, y, 0.2),
            ..centered(Shape::sphere(0.01)?)
        };
        feet.push((foot, surface));
    }
    let body = scene.world.add_body(&props, &feet)?;
    scene.bodies.push((body, state));
    Ok(())
}

/// The first criterion, for a landed quad: let go 7 cm up with a tilt, it stands on all four feet.
#[test]
fn a_quad_lands_and_rests() -> Result<(), Failure> {
    let rough = material(0.5, 0.2);
    let mut scene = on_flat_ground(rough);
    let tilted = Rotation::from_euler(angles(0.3, 0.1, 0.05));
    add_quad(&mut scene, rough, resting([0.0, 0.0, -0.28], tilted))?;
    for _ in 0..500 {
        scene.step();
    }
    // Before it sleeps, the solver alone holds it, from the last step's impulses.
    let settled = scene.state(0)?;
    assert!(settled.velocity_m_s.norm() < 1e-6, "{settled:?}");
    assert!(settled.omega_rad_s.norm() < 1e-6, "{settled:?}");
    let report = scene.step();
    assert_eq!((report.points, report.asleep), (4, 0));
    assert!(
        report.iterations < 10 && report.residual_m_s < 1e-7,
        "{report:?}"
    );
    for _ in 0..1000 {
        scene.step();
    }
    let state = scene.state(0)?;
    assert!((state.position_m - settled.position_m).norm() < 1e-7);
    assert!((state.position_m.z + 0.21).abs() < 5e-5, "{state:?}");
    let down = state.q_wb.rotate(Vec3::new(0.0, 0.0, 1.0));
    assert!((down.z - 1.0).abs() < 1e-9, "{down:?}");
    assert_eq!(state.velocity_m_s, Vec3::zero());
    // The ground carries its weight.
    let touches: Vec<_> = scene.world.touches().collect();
    assert_eq!(touches.len(), 4);
    let sum = touches
        .iter()
        .fold(Vec3::zero(), |sum, touch| sum + touch.impulse_n_s);
    let weight = Vec3::new(0.0, 0.0, -2.0 * GRAVITY_M_S2 * DT_S);
    assert!((sum - weight).norm() < 1e-6, "{sum:?}");
    for touch in &touches {
        assert_eq!(touch.first, None);
        assert_eq!(touch.second, scene.bodies.first().map(|(body, _)| *body));
        assert!((touch.normal - Vec3::new(0.0, 0.0, -1.0)).norm() < 1e-12);
        assert!(touch.position_m.z.abs() < 1e-4);
    }
    Ok(())
}

/// A box on a slope, whichever way it falls: gravity leans in place of the ground.
fn on_a_slope(tilt: f64, toward: f64, friction: f64) -> Result<Drop, Failure> {
    let rough = material(friction, 0.0);
    let mut scene = on_flat_ground(rough);
    let along = libm::sin(tilt);
    let lean = Vec3::new(
        along * libm::cos(toward),
        along * libm::sin(toward),
        libm::cos(tilt),
    );
    scene.gravity_m_s2 = lean * GRAVITY_M_S2;
    let state = resting([0.0, 0.0, -0.1], Rotation::identity());
    scene.add_box((2.0, [0.2, 0.2, 0.1]), rough, state)?;
    Ok(scene)
}

/// A box stays on a slope less steep than the angle of friction, and slides down a steeper one as
/// fast as Coulomb's law gives, in whichever direction.
#[test]
fn a_box_on_a_slope_slides_as_coulomb_says() -> Result<(), Failure> {
    let tilt = 0.4_f64;
    for toward in [0.0, 0.7, 2.5] {
        let mut holds = on_a_slope(tilt, toward, libm::tan(tilt) + 0.01)?;
        let mut slides = on_a_slope(tilt, toward, 0.2)?;
        for _ in 0..1000 {
            holds.step();
            slides.step();
        }
        let held = holds.state(0)?;
        assert!(
            held.position_m.x.abs() + held.position_m.y.abs() < 1e-5,
            "{held:?}"
        );
        let wanted_m_s = GRAVITY_M_S2 * (libm::sin(tilt) - 0.2 * libm::cos(tilt));
        let slid = slides.state(0)?;
        let way = Vec3::new(libm::cos(toward), libm::sin(toward), 0.0);
        assert!(
            (slid.velocity_m_s - way * wanted_m_s).norm() < 1e-4,
            "{slid:?}"
        );
        let error_m =
            (slid.position_m - Vec3::new(0.0, 0.0, -0.1) - way * (0.5 * wanted_m_s)).norm();
        assert!(error_m < 1.1e-3, "{slid:?}");
    }
    Ok(())
}

/// A ball of 1 kg and 0.1 m.
fn add_ball(scene: &mut Drop, surface: Material, state: RigidBodyState) -> Result<(), Failure> {
    let inertia = Mat3::from_diagonal([0.4 * 0.01; 3]);
    let props = MassProperties::new(1.0, Vec3::zero(), inertia);
    let props = props.map_err(|problem| format!("{problem:?}"))?;
    let shapes = [(centered(Shape::sphere(0.1)?), surface)];
    let body = scene.world.add_body(&props, &shapes)?;
    scene.bodies.push((body, state));
    Ok(())
}

/// How high a ball rises after its first bounce, having fallen from `height_m`.
fn bounce_m(restitution: f64, height_m: f64) -> Result<f64, Failure> {
    let mut scene = on_flat_ground(material(0.5, 0.0));
    let above = resting([0.0, 0.0, -0.1 - height_m], Rotation::identity());
    add_ball(&mut scene, material(0.5, restitution), above)?;
    let mut top_m = 0.0_f64;
    let mut has_bounced = false;
    for _ in 0..1200 {
        scene.step();
        let state = scene.state(0)?;
        has_bounced |= state.velocity_m_s.z < 0.0;
        if has_bounced {
            top_m = top_m.max(-state.position_m.z - 0.1);
        }
    }
    Ok(top_m)
}

/// A ball dropped from 1 m bounces to e² of its height, and one that hardly falls not at all.
#[test]
fn a_ball_bounces_to_its_height_times_the_restitution_squared() -> Result<(), Failure> {
    for restitution in [0.3, 0.5, 0.8, 1.0] {
        let top_m = bounce_m(restitution, 1.0)?;
        let wanted_m = restitution * restitution;
        assert!(
            (top_m / wanted_m - 1.0).abs() < 0.005,
            "{restitution}: {top_m}"
        );
    }
    assert!(bounce_m(0.0, 1.0)? < 1e-5);
    // From 1 mm it lands at 0.14 m/s, too slow to bounce; from 3 mm at 0.24 m/s.
    assert!(bounce_m(1.0, 1e-3)? < 1e-5);
    assert!(bounce_m(1.0, 3e-3)? > 2.5e-3);
    Ok(())
}

/// A ball that slides without turning ends up rolling at 5/7 of its speed.
#[test]
fn a_sliding_ball_ends_up_rolling() -> Result<(), Failure> {
    let rough = material(0.3, 0.0);
    let mut scene = on_flat_ground(rough);
    let mut state = resting([0.0, 0.0, -0.1], Rotation::identity());
    state.velocity_m_s = Vec3::new(2.0, 0.0, 0.0);
    add_ball(&mut scene, rough, state)?;
    for _ in 0..1000 {
        scene.step();
    }
    let rolling = scene.state(0)?;
    let wanted_m_s = 2.0 * 5.0 / 7.0;
    assert!(
        (rolling.velocity_m_s.x - wanted_m_s).abs() < 1e-4,
        "{rolling:?}"
    );
    let turning = rolling.q_wb.rotate(rolling.omega_rad_s);
    assert!((turning.y * 0.1 + wanted_m_s).abs() < 1e-4, "{turning:?}");
    Ok(())
}

/// Two balls that meet in free fall trade their speeds along the line between them, and keep their
/// momentum.
#[test]
fn balls_that_collide_keep_their_momentum() -> Result<(), Failure> {
    let slick = material(0.0, 1.0);
    let mut scene = Drop::new(ContactWorld::new());
    scene.gravity_m_s2 = Vec3::zero();
    let mut coming = resting([-1.0, 0.0, 0.0], Rotation::identity());
    coming.velocity_m_s = Vec3::new(3.0, 0.0, 0.0);
    add_ball(&mut scene, slick, coming)?;
    // Aimed so that the line between the centers lies at 30° to the way when they touch.
    let aside_m = 0.2 * 0.5;
    add_ball(
        &mut scene,
        slick,
        resting([0.0, aside_m, 0.0], Rotation::identity()),
    )?;
    for _ in 0..600 {
        scene.step();
    }
    let (one, other) = (scene.state(0)?.velocity_m_s, scene.state(1)?.velocity_m_s);
    let sum = one + other;
    assert!((sum - Vec3::new(3.0, 0.0, 0.0)).norm() < 1e-9, "{sum:?}");
    // The struck ball leaves along the line, and the other across it: 3 m/s times cos and sin 30°.
    assert!(
        (other.norm() - 3.0 * 0.75_f64.sqrt()).abs() < 0.02,
        "{other:?}"
    );
    assert!((one.norm() - 1.5).abs() < 0.04, "{one:?}");
    assert!(one.dot(other).abs() < 1e-6, "{one:?} {other:?}");
    Ok(())
}

/// What the other bodies and the world did to `body` in the last step, N·s.
fn pushed_n_s(world: &ContactWorld, body: BodyId) -> Vec3<World> {
    world.touches().fold(Vec3::zero(), |sum, touch| {
        let is = |own: Option<BodyId>| f64::from(u8::from(own == Some(body)));
        sum + touch.impulse_n_s * (is(touch.second) - is(touch.first))
    })
}

/// In each step a body gains the momentum of its weight and of the impulses on it, no more and no less:
/// one ball lies on the ground, and the other drops on it aslant, wherever in a step they meet.
#[test]
fn every_impulse_moves_both_its_bodies() -> Result<(), Failure> {
    let rough = material(0.4, 0.3);
    for phase in 0..40_u32 {
        let mut scene = on_flat_ground(rough);
        add_ball(
            &mut scene,
            rough,
            resting([0.0, 0.0, -0.1], Rotation::identity()),
        )?;
        let mut coming = resting(
            [-0.25 - 2e-4 * f64::from(phase), 0.02, -0.4],
            Rotation::identity(),
        );
        coming.velocity_m_s = Vec3::new(3.0, 0.0, 2.0);
        add_ball(&mut scene, rough, coming)?;
        for tick in 0..200 {
            let before = scene.bodies.clone();
            scene.step();
            for ((body, state), (_, last)) in scene.bodies.iter().zip(&before) {
                // Each weighs 1 kg.
                let wanted = scene.gravity_m_s2 * DT_S + pushed_n_s(&scene.world, *body);
                let gained = state.velocity_m_s - last.velocity_m_s;
                assert!(
                    (gained - wanted).norm() < 1e-9,
                    "{phase} {tick}: {gained:?} {wanted:?}"
                );
            }
        }
    }
    Ok(())
}

/// A body that nothing touches keeps the integrator's step to the last bit; and one that hangs still
/// in the air does not fall asleep there.
#[test]
fn a_free_body_is_left_alone() -> Result<(), Failure> {
    let rough = material(0.5, 0.0);
    let mut scene = on_flat_ground(rough);
    scene.gravity_m_s2 = Vec3::zero();
    let state = resting(
        [0.3, 0.2, -5.0],
        Rotation::from_euler(angles(0.3, 0.2, 0.1)),
    );
    scene.add_box((1.0, [0.1; 3]), rough, state)?;
    for _ in 0..800 {
        let report = scene.step();
        assert_eq!(report, SolveReport::default());
    }
    assert_eq!(scene.state(0)?, state);
    let free = RigidBodyState {
        velocity_m_s: Vec3::new(0.1, 0.2, 0.3),
        omega_rad_s: Vec3::new(0.3, 0.2, 0.1),
        ..state
    };
    let (body, _) = scene.bodies.first().copied().ok_or("a body")?;
    scene.world.place(body, &state, &free);
    scene.world.solve(DT_S);
    assert_eq!(scene.world.state(body), Some(free));
    Ok(())
}

/// A ball that will meet the ground in the next step, and not in this one, keeps its speed until then.
#[test]
fn a_body_is_stopped_only_when_it_arrives() -> Result<(), Failure> {
    let mut scene = on_flat_ground(material(0.5, 0.0));
    scene.gravity_m_s2 = Vec3::zero();
    // It comes down by 10 mm a step, from 10.5 mm up.
    let mut falling = resting([0.0, 0.0, -0.1105], Rotation::identity());
    falling.velocity_m_s = Vec3::new(1.0, 0.0, 10.0);
    add_ball(&mut scene, material(0.5, 0.0), falling)?;
    let report = scene.step();
    assert_eq!(report.points, 1);
    assert_eq!(scene.state(0)?.velocity_m_s, falling.velocity_m_s);
    scene.step();
    let landed = scene.state(0)?;
    assert!(landed.velocity_m_s.z.abs() < 1e-9, "{landed:?}");
    assert!((landed.position_m.z + 0.1).abs() < 1e-9, "{landed:?}");
    Ok(())
}

/// A box that sleeps wakes when it is pushed otherwise, and when something falls on it.
#[test]
fn a_sleeping_box_wakes_when_something_changes() -> Result<(), Failure> {
    let rough = material(0.6, 0.0);
    let bed = |scene: &mut Drop| -> Result<(), Failure> {
        let state = resting([0.0, 0.0, -0.1], Rotation::identity());
        scene.add_box((1.0, [0.1; 3]), rough, state)
    };
    let mut scene = on_flat_ground(rough);
    bed(&mut scene)?;
    let (sleeper, _) = *scene.bodies.first().ok_or("a box")?;
    assert!(!scene.world.is_asleep(sleeper));
    let mut slept = 0;
    for tick in 1..=600_u32 {
        slept = if scene.step().asleep == 1 {
            slept
        } else {
            tick
        };
    }
    assert!((499..510).contains(&slept), "{slept}");
    // A little more weight does not wake it; a push does, and it slides.
    scene.gravity_m_s2 = Vec3::new(0.0, 0.0, GRAVITY_M_S2 + 0.04);
    assert_eq!(scene.step().asleep, 1);
    assert!(scene.world.is_asleep(sleeper));
    scene.gravity_m_s2 = Vec3::new(7.0, 0.0, GRAVITY_M_S2);
    assert_eq!(scene.step().asleep, 0);
    for _ in 0..99 {
        scene.step();
    }
    let wanted_m_s = 0.1 * (7.0 - 0.6 * GRAVITY_M_S2);
    let speed_m_s = scene.state(0)?.velocity_m_s.x;
    assert!((speed_m_s - wanted_m_s).abs() < 2e-3, "{speed_m_s}");

    let mut struck = on_flat_ground(rough);
    bed(&mut struck)?;
    let above = resting([0.15, 0.0, -2.5], Rotation::identity());
    struck.add_box((1.0, [0.1; 3]), rough, above)?;
    let asleep = |boxes: &mut Drop, ticks: u32| (0..ticks).map(|_| boxes.step().asleep).last();
    assert_eq!(asleep(&mut struck, 600), Some(1));
    // It lands on the edge after 0.68 s and tips off; both come to rest.
    assert_eq!(asleep(&mut struck, 100), Some(0));
    assert_eq!(asleep(&mut struck, 3000), Some(2));
    Ok(())
}

/// A small box at 20 m/s, 20 mm a step, stops at a wall of 1 mm.
#[test]
fn a_fast_box_stops_at_a_thin_wall() -> Result<(), Failure> {
    let rough = material(0.5, 0.0);
    let mut world = ContactWorld::new();
    let place = (Vec3::new(1.0, 0.0, 0.0), Rotation::identity());
    world.add_fixed(Shape::cuboid([5e-4, 1.0, 1.0])?, place, rough);
    let mut scene = Drop::new(world);
    scene.gravity_m_s2 = Vec3::zero();
    let mut state = resting([0.0, 0.0, 0.0], Rotation::identity());
    state.velocity_m_s = Vec3::new(20.0, 0.0, 0.0);
    scene.add_box((0.03, [0.05, 0.05, 0.015]), rough, state)?;
    let mut hardest = 0.0_f64;
    for _ in 0..100 {
        scene.step();
        for touch in scene.world.touches() {
            hardest = hardest.max(touch.approach_m_s);
        }
    }
    // The hardest hit leaves the solver's remainder: some 1 mm/s.
    let stopped = scene.state(0)?;
    let error_m = stopped.position_m.x - (1.0 - 5e-4 - 0.05);
    assert!(error_m.abs() < 2e-5, "{stopped:?}");
    assert!(stopped.velocity_m_s.norm() < 2e-3, "{stopped:?}");
    assert!((hardest - 20.0).abs() < 1e-9, "{hardest}");
    Ok(())
}

/// Bodies that start in each other are pushed apart gently, and keep no speed from it.
#[test]
fn an_overlap_is_undone_without_a_kick() -> Result<(), Failure> {
    let rough = material(0.5, 0.0);
    let mut scene = on_flat_ground(rough);
    // 10 cm deep: more than the fastest push of 3 m/s undoes in one step.
    scene.add_box(
        (1.0, [0.1; 3]),
        rough,
        resting([0.0, 0.0, 0.0], Rotation::identity()),
    )?;
    let mut last_m = 0.0;
    for _ in 0..400 {
        scene.step();
        let state = scene.state(0)?;
        assert!(state.velocity_m_s.norm() < 1e-6, "{state:?}");
        let rise_m = last_m - state.position_m.z;
        assert!((-1e-6..3.001e-3).contains(&rise_m), "{rise_m}");
        last_m = state.position_m.z;
    }
    assert!((last_m + 0.1).abs() < 5e-5, "{last_m}");
    Ok(())
}

/// Uneven ground, an obstacle on it, and a box on each.
#[test]
fn boxes_rest_on_uneven_ground_and_on_obstacles() -> Result<(), Failure> {
    let rough = material(0.9, 0.0);
    // A plane that rises 1 in 5 to the north.
    let heights: Vec<f64> = (0..11_u32).flat_map(|n| [0.1 * f64::from(n); 11]).collect();
    let corner = Vec3::new(-2.5, -2.5, 0.0);
    let mut world = ContactWorld::new();
    world.add_ground(HeightField::new(corner, 0.5, [11, 11], &heights)?, rough);
    let place = (Vec3::new(0.0, 1.5, -2.0), Rotation::identity());
    world.add_fixed(Shape::cuboid([0.5, 0.5, 1.0])?, place, rough);
    let mut scene = Drop::new(world);
    let half = [0.3, 0.2, 0.1];
    scene.add_box(
        (1.0, half),
        rough,
        resting([0.0, 0.0, -0.75], Rotation::identity()),
    )?;
    scene.add_box(
        (1.0, half),
        rough,
        resting([0.0, 1.5, -3.15], Rotation::identity()),
    )?;
    for _ in 0..2000 {
        scene.step();
        // They fall a few centimeters. Faster, they were kicked, and would fly for long.
        assert!(scene.state(0)?.velocity_m_s.norm() < 2.0);
        assert!(scene.state(1)?.velocity_m_s.norm() < 2.0);
    }
    let (leaning, level) = (scene.state(0)?, scene.state(1)?);
    let up = leaning.q_wb.rotate(Vec3::new(0.0, 0.0, -1.0));
    let normal = Vec3::new(-0.2, 0.0, -1.0) / 1.04_f64.sqrt();
    assert!((up - normal).norm() < 1e-3, "{up:?}");
    assert_eq!(leaning.velocity_m_s, Vec3::zero());
    assert!(
        (level.position_m - Vec3::new(0.0, 1.5, -3.1)).norm() < 1e-4,
        "{level:?}"
    );
    Ok(())
}

#[test]
fn a_scene_has_its_limits() -> Result<(), Failure> {
    let rough = material(0.5, 0.0);
    let mut scene = on_flat_ground(rough);
    for number in 0..16_u32 {
        let place = resting([f64::from(number), 0.0, -0.1], Rotation::identity());
        scene.add_box((1.0, [0.1; 3]), rough, place)?;
    }
    let far = resting([99.0, 0.0, -0.1], Rotation::identity());
    let refused = scene.add_box((1.0, [0.1; 3]), rough, far);
    let reason = refused.err().map(|error| error.to_string());
    assert_eq!(
        reason.as_deref(),
        Some("a scene holds no more than 16 bodies")
    );
    assert_eq!(scene.step().points, 64);

    // A slab over ground of many small triangles touches at more points than there is room for, and the
    // report says so.
    let fine = HeightField::new(Vec3::new(-1.0, -1.0, 0.0), 0.1, [21, 21], &[0.0; 441])?;
    let mut world = ContactWorld::default();
    world.add_ground(fine, rough);
    let mut crowded = Drop::new(world);
    let slab = resting([0.0, 0.0, -0.1], Rotation::identity());
    crowded.add_box((1.0, [0.9, 0.9, 0.1]), rough, slab)?;
    let report = crowded.step();
    assert_eq!(report.points, 256);
    assert!(report.dropped > 0, "{report:?}");
    Ok(())
}

/// A ball of 1 kg on a spring of 1 kN/m sinks in as far as Hooke's law says, swings at the period
/// of a mass on a spring, and does not leave the ground's friction behind.
#[test]
fn a_ball_on_a_spring_sinks_and_swings() -> Result<(), Failure> {
    let springy = |damping_n_s_m: f64| Material {
        spring: Some(Spring {
            stiffness_n_m: 1000.0,
            damping_n_s_m,
        }),
        ..material(0.5, 0.9)
    };
    let mut damped = on_flat_ground(material(0.5, 0.0));
    let above = resting([0.0, 0.0, -0.1], Rotation::identity());
    add_ball(&mut damped, springy(20.0), above)?;
    for _ in 0..2000 {
        damped.step();
    }
    let sag_m = damped.state(0)?.position_m.z + 0.1;
    assert!((sag_m - 1e-3 * GRAVITY_M_S2).abs() < 1e-6, "{sag_m}");

    // Let go where the spring first touches, a ball sinks to twice that and comes back. One step
    // of 1 ms takes little from so slow a swing.
    let mut swinging = on_flat_ground(material(0.5, 0.0));
    add_ball(&mut swinging, springy(0.0), above)?;
    let mut lowest = (0_u32, 0.0_f64);
    for tick in 1..=200 {
        swinging.step();
        let depth_m = swinging.state(0)?.position_m.z + 0.1;
        lowest = if depth_m > lowest.1 {
            (tick, depth_m)
        } else {
            lowest
        };
    }
    let half_period_s = core::f64::consts::PI / 1000.0_f64.sqrt();
    assert!(
        (f64::from(lowest.0) * DT_S - half_period_s).abs() < 3e-3,
        "{lowest:?}"
    );
    assert!(
        (lowest.1 / (2e-3 * GRAVITY_M_S2) - 1.0).abs() < 0.03,
        "{lowest:?}"
    );
    Ok(())
}

/// A leg that is damped less throws a body back higher; its restitution does not count.
#[test]
fn a_spring_gives_back_what_its_damper_leaves() -> Result<(), Failure> {
    let rise_m = |damping_n_s_m: f64| -> Result<f64, Failure> {
        let mut scene = on_flat_ground(material(0.5, 0.0));
        let spring = Spring {
            stiffness_n_m: 10_000.0,
            damping_n_s_m,
        };
        let leg = Material {
            spring: Some(spring),
            ..material(0.5, 1.0)
        };
        add_ball(
            &mut scene,
            leg,
            resting([0.0, 0.0, -0.2], Rotation::identity()),
        )?;
        let mut top_m = 0.0_f64;
        for tick in 0..400 {
            scene.step();
            let height_m = -scene.state(0)?.position_m.z - 0.1;
            top_m = if tick > 160 {
                top_m.max(height_m)
            } else {
                top_m
            };
        }
        Ok(top_m)
    };
    // Damping ratios of 0.1 and 0.5. The exact motion rises to 51.4 mm and 3.4 mm; the step of 1 ms
    // adds 0.05 to both ratios.
    let (loose_m, tight_m) = (rise_m(20.0)?, rise_m(100.0)?);
    assert!((0.036..0.0514).contains(&loose_m), "{loose_m}");
    assert!((0.002..0.0034).contains(&tight_m), "{tight_m}");
    Ok(())
}

#[test]
fn springs_add_up_the_way_they_give() {
    let spring = |stiffness_n_m: f64, damping_n_s_m: f64| Material {
        spring: Some(Spring {
            stiffness_n_m,
            damping_n_s_m,
        }),
        ..Material::default()
    };
    let hard = Material::default();
    let (one, other) = (spring(300.0, 20.0), spring(600.0, 5.0));
    assert_eq!(one.with(other), spring(200.0, 4.0));
    assert_eq!(one.with(hard), one);
    assert_eq!(hard.with(one), one);
    assert_eq!(hard.with(hard), hard);
}

#[test]
fn materials_mix_by_their_mean_friction_and_greater_bounce() {
    let mixed = material(0.9, 0.1).with(material(0.4, 0.3));
    assert!((mixed.friction - 0.6).abs() < 1e-15);
    assert!((mixed.restitution - 0.3).abs() < 1e-15);
}

/// The fingerprint of `scene`'s memory after `ticks` more steps.
fn fingerprint(scene: &mut Drop, ticks: u32) -> u64 {
    for _ in 0..ticks {
        scene.step();
    }
    let mut hasher = StateHasher::new();
    scene.world.hash_state(&mut hasher);
    hasher.finish()
}

/// What a scene remembers from step to step has a fingerprint: the impulses, and how long its
/// bodies have been still.
#[test]
fn a_scene_has_the_fingerprint_of_its_memory() -> Result<(), Failure> {
    let rough = material(0.6, 0.0);
    let resting_box = |mass_kg: f64| -> Result<Drop, Failure> {
        let mut scene = on_flat_ground(rough);
        let state = resting([0.0, 0.0, -0.1], Rotation::identity());
        scene.add_box((mass_kg, [0.1; 3]), rough, state)?;
        Ok(scene)
    };
    let (mut one, mut same, mut heavy) = (resting_box(1.0)?, resting_box(1.0)?, resting_box(2.0)?);
    let before = fingerprint(&mut one, 0);
    assert_eq!(before, fingerprint(&mut heavy, 0));
    let after = fingerprint(&mut one, 1);
    assert_ne!(before, after);
    assert_eq!(after, fingerprint(&mut same, 1));
    // The heavy box has been still for as long, on greater impulses.
    assert_ne!(after, fingerprint(&mut heavy, 1));
    Ok(())
}

/// How far down the first thing under `place_m` is, within `length_m`.
fn down_m(world: &ContactWorld, place_m: [f64; 3], length_m: f64) -> Option<f64> {
    let hit = world.ray_cast(&Ray {
        origin_m: Vec3::from_array(place_m),
        direction: Vec3::new(0.0, 0.0, 1.0),
        length_m,
    })?;
    assert!((hit.normal.z + 1.0).abs() < 1e-12, "{hit:?}");
    Some(hit.distance_m)
}

#[test]
fn a_ray_meets_the_nearest_thing_that_does_not_move() -> Result<(), Failure> {
    // Boxes on boxes, the lowest first and last, whichever way the tree has them.
    for heights in [[1.0, 2.0, 3.0], [3.0, 2.0, 1.0], [2.0, 3.0, 1.0]] {
        let mut world = ContactWorld::new();
        for height in heights {
            let shape = Shape::cuboid([1.0, 1.0, 0.5])?;
            let place = (Vec3::new(0.0, 0.0, 0.5 - height), Rotation::identity());
            world.add_fixed(shape, place, material(0.5, 0.0));
        }
        let flat = (Vec3::zero(), Rotation::identity());
        world.add_fixed(Shape::HalfSpace, flat, material(0.5, 0.0));
        // A body in the way does not stop it.
        let shapes = [(centered(Shape::sphere(0.1)?), material(0.5, 0.0))];
        let ball = world.add_body(&block(1.0, [0.1; 3])?, &shapes)?;
        let there = RigidBodyState::at_rest(Vec3::new(0.0, 0.0, -4.0), Rotation::identity());
        world.place(ball, &there, &there);
        let near = |found: Option<f64>, expected: f64| {
            assert!(
                found.is_some_and(|own| (own - expected).abs() < 1e-12),
                "{found:?}"
            );
        };
        near(down_m(&world, [0.0, 0.0, -5.0], 10.0), 2.0);
        near(down_m(&world, [3.0, 0.0, -5.0], 10.0), 5.0);
        assert_eq!(down_m(&world, [0.0, 0.0, -5.0], 1.9), None);
        assert_eq!(down_m(&world, [3.0, 0.0, -5.0], 4.9), None);
    }
    assert_eq!(down_m(&ContactWorld::new(), [0.0, 0.0, -5.0], 10.0), None);
    Ok(())
}
