//! Ropes, ball joints and hinges ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)):
//! pendulums swing as they should without stretching, a rope that snaps taut keeps the momentum, and
//! a hinge stops where it must.

use core::f64::consts::{PI, TAU};

use mjk_contact::{
    BodyId, ContactWorld, Fixture, Joint, JointEnd, JointId, MAX_JOINTS, Material, SceneError,
    Shape, SolveReport,
};
use mjk_dynamics::RigidBodyState;
use mjk_dynamics::mass::MassProperties;
use mjk_math::{Body, Mat3, Part, Rotation, StateHash, StateHasher, Vec3, World};

type Failure = Box<dyn std::error::Error>;

const DT_S: f64 = 1e-3;
const G: f64 = 9.806_65;

/// A small body, and a longer one that is not alike about its three axes.
const SMALL: [f64; 3] = [1e-3; 3];
const LONG: [f64; 3] = [0.05, 0.06, 0.02];

struct Member {
    body: BodyId,
    state: RigidBodyState,
    props: MassProperties,
}

/// Bodies that joints hold, in gravity along z.
struct Scene {
    world: ContactWorld,
    bodies: Vec<Member>,
    gravity: Vec3<World>,
}

fn props(mass_kg: f64, inertia: [f64; 3]) -> Result<MassProperties, Failure> {
    let made = MassProperties::new(mass_kg, Vec3::zero(), Mat3::from_diagonal(inertia));
    made.map_err(|problem| format!("{problem:?}").into())
}

impl Scene {
    fn new(gravity_m_s2: f64) -> Self {
        Self {
            world: ContactWorld::new(),
            bodies: Vec::new(),
            gravity: Vec3::new(0.0, 0.0, gravity_m_s2),
        }
    }

    fn add(
        &mut self,
        (mass_kg, inertia): (f64, [f64; 3]),
        shapes: &[(Fixture, Material)],
        state: RigidBodyState,
    ) -> Result<BodyId, Failure> {
        let props = props(mass_kg, inertia)?;
        let body = self.world.add_body(&props, shapes)?;
        self.bodies.push(Member { body, state, props });
        Ok(body)
    }

    fn step(&mut self) -> SolveReport {
        for own in &self.bodies {
            let state = own.state;
            let velocity_m_s = state.velocity_m_s + self.gravity * DT_S;
            let spin = own.props.inertia_kg_m2() * state.omega_rad_s;
            let turning = own.props.inertia_inverse() * spin.cross(state.omega_rad_s);
            let free = RigidBodyState {
                position_m: state.position_m + (state.velocity_m_s + velocity_m_s) * (0.5 * DT_S),
                velocity_m_s,
                q_wb: state.q_wb.plus(state.omega_rad_s * DT_S),
                omega_rad_s: state.omega_rad_s + turning * DT_S,
            };
            self.world.place(own.body, &state, &free);
        }
        let report = self.world.solve(DT_S);
        for own in &mut self.bodies {
            own.state = self.world.state(own.body).unwrap_or(own.state);
        }
        report
    }

    fn state(&self, number: usize) -> Result<RigidBodyState, Failure> {
        Ok(self.bodies.get(number).ok_or("a body")?.state)
    }

    /// The momentum, and the angular momentum about the origin.
    fn momenta(&self) -> [Vec3<World>; 2] {
        let mut sums = [Vec3::zero(); 2];
        let [push, spin] = &mut sums;
        for own in &self.bodies {
            let state = own.state;
            let momentum = state.velocity_m_s * own.props.mass_kg();
            let spinning = own.props.inertia_kg_m2() * state.omega_rad_s;
            *push += momentum;
            *spin += state.position_m.cross(momentum) + state.q_wb.rotate(spinning);
        }
        sums
    }

    fn moving_j(&self) -> f64 {
        let energies = self.bodies.iter().map(|own| {
            let spinning = own.props.inertia_kg_m2() * own.state.omega_rad_s;
            0.5 * (own.props.mass_kg() * own.state.velocity_m_s.norm_squared()
                + own.state.omega_rad_s.dot(spinning))
        });
        energies.sum()
    }
}

const fn on_world(at_m: [f64; 3]) -> JointEnd {
    JointEnd {
        body: None,
        at_m: Vec3::from_array(at_m),
    }
}

const fn on(body: BodyId, at_m: [f64; 3]) -> JointEnd {
    JointEnd {
        body: Some(body),
        at_m: Vec3::from_array(at_m),
    }
}

fn still(position_m: [f64; 3]) -> RigidBodyState {
    RigidBodyState::at_rest(Vec3::from_array(position_m), Rotation::identity())
}

/// A hinge about y, that turns from straight down.
const fn hinge(limits_rad: Option<[f64; 2]>) -> Joint {
    Joint::Hinge {
        axis: Vec3::new(0.0, 1.0, 0.0),
        q_rest: Rotation::identity(),
        limits_rad,
    }
}

/// A body of 1 kg that hangs 1 m below the origin on `joint`, turned by `angle_rad` about y.
fn pendulum(joint: Joint, angle_rad: f64) -> Result<Scene, Failure> {
    let mut scene = Scene::new(G);
    let is_rope = matches!(joint, Joint::Rope { .. });
    let q_wb = Rotation::<World, Body>::identity().plus(Vec3::new(0.0, angle_rad, 0.0));
    let place = q_wb.rotate(Vec3::new(0.0, 0.0, 1.0));
    let inertia = if is_rope { SMALL } else { LONG };
    let body = scene.add((1.0, inertia), &[], RigidBodyState::at_rest(place, q_wb))?;
    // The rope holds the middle of its body, which does not turn.
    let end = if is_rope { [0.0; 3] } else { [0.0, 0.0, -1.0] };
    scene
        .world
        .add_joint([on_world([0.0; 3]), on(body, end)], joint)?;
    Ok(scene)
}

/// What a swinging pendulum was seen to do.
struct Swing {
    period_s: f64,
    /// The greatest distance of its joint from where it belongs, m.
    drift_m: f64,
    /// The height it rose to in its first second and in its last, m.
    tops_m: [f64; 2],
}

fn watch(scene: &mut Scene, joint: Joint, seconds: u32) -> Result<Swing, Failure> {
    let ticks = seconds * 1000;
    let mut crossings = Vec::new();
    let mut before = scene.state(0)?.position_m.x;
    let (mut drift_m, mut tops_m) = (0.0_f64, [f64::NEG_INFINITY; 2]);
    for tick in 1..=ticks {
        scene.step();
        let state = scene.state(0)?;
        let place = state.position_m;
        let off_m = match joint {
            Joint::Rope { length_m } => place.norm() - length_m,
            Joint::Ball | Joint::Hinge { .. } => {
                (place - state.q_wb.rotate(Vec3::new(0.0, 0.0, 1.0))).norm()
            }
        };
        drift_m = drift_m.max(off_m.abs());
        if before * place.x < 0.0 {
            crossings.push(f64::from(tick) - place.x / (place.x - before));
        }
        before = place.x;
        let [first, last] = &mut tops_m;
        let top = if tick <= ticks / 2 { first } else { last };
        *top = top.max(-place.z);
    }
    let (first, last) = crossings.first().zip(crossings.last()).ok_or("a swing")?;
    let halves = f64::from(u32::try_from(crossings.len())?) - 1.0;
    Ok(Swing {
        period_s: 2.0 * DT_S * (last - first) / halves,
        drift_m,
        tops_m,
    })
}

/// The exact period of a pendulum that swings slowly in `slow_s` and is let go at `angle_rad`: the
/// complete elliptic integral, by the arithmetic-geometric mean.
fn exact_period_s(slow_s: f64, angle_rad: f64) -> f64 {
    let (mut one, mut other) = (1.0_f64, libm::cos(0.5 * angle_rad));
    for _ in 0..8 {
        (one, other) = (0.5 * (one + other), (one * other).sqrt());
    }
    slow_s / one
}

/// The first criterion of #59: over 20 s a pendulum on each joint keeps its exact period to 2 parts
/// in a million and its height to 0.1 %, and the joint its place to a picometer.
#[test]
fn pendulums_keep_time_height_and_length() -> Result<(), Failure> {
    let ball_s = TAU * (1.06 / G).sqrt();
    for (joint, slow_s) in [
        (Joint::Rope { length_m: 1.0 }, TAU * (1.0 / G).sqrt()),
        (Joint::Ball, ball_s),
        (hinge(None), ball_s),
    ] {
        for angle_rad in [0.05, 0.5, 1.5] {
            let mut scene = pendulum(joint, angle_rad)?;
            let Swing {
                period_s,
                drift_m,
                tops_m: [first_m, last_m],
            } = watch(&mut scene, joint, 20)?;
            let off = period_s / exact_period_s(slow_s, angle_rad) - 1.0;
            assert!(off.abs() < 2e-6, "{joint:?} {angle_rad}: {off}");
            assert!(drift_m < 1e-12, "{joint:?} {angle_rad}: {drift_m}");
            let height_m = 1.0 - libm::cos(angle_rad);
            for top_m in [first_m, last_m] {
                let missing = (top_m + libm::cos(angle_rad)) / height_m;
                assert!(missing.abs() < 1e-3, "{joint:?} {angle_rad}: {missing}");
            }
        }
    }
    Ok(())
}

/// Two equal weights on two equal ropes have two ways to swing, with ω² = (2 ∓ √2)·g/L.
#[test]
fn two_weights_on_two_ropes_swing_both_ways() -> Result<(), Failure> {
    let rope = Joint::Rope { length_m: 1.0 };
    for side in [-1.0, 1.0] {
        let square = (2.0 + side * 2.0_f64.sqrt()) * G;
        // In that way of swinging the second angle is −side·√2 times the first.
        let angles = [0.01, -side * 0.01 * 2.0_f64.sqrt()];
        let mut scene = Scene::new(G);
        let mut from = on_world([0.0; 3]);
        let mut place = Vec3::zero();
        for angle in angles {
            place += Vec3::new(libm::sin(angle), 0.0, libm::cos(angle));
            let state = RigidBodyState::at_rest(place, Rotation::identity());
            let body = scene.add((1.0, SMALL), &[], state)?;
            scene.world.add_joint([from, on(body, [0.0; 3])], rope)?;
            from = on(body, [0.0; 3]);
        }
        let Swing { period_s, .. } = watch(&mut scene, rope, 20)?;
        let off = period_s / (TAU / square.sqrt()) - 1.0;
        assert!(off.abs() < 2e-4, "{side}: {off}");
    }
    Ok(())
}

/// A chain of eight links with a weight 20 times theirs at its end hangs, swings and holds together.
#[test]
fn a_chain_holds_a_heavy_weight() -> Result<(), Failure> {
    let mut scene = Scene::new(G);
    let mut from = on_world([0.0; 3]);
    for link in 0..8_u32 {
        let mass_kg = if link == 7 { 2.0 } else { 0.1 };
        let along = 0.1 + 0.2 * f64::from(link);
        let size = (mass_kg, [mass_kg * 0.004; 3]);
        let body = scene.add(size, &[], still([along, 0.0, 0.0]))?;
        scene
            .world
            .add_joint([from, on(body, [-0.1, 0.0, 0.0])], Joint::Ball)?;
        from = on(body, [0.1, 0.0, 0.0]);
    }
    for tick in 0..5000 {
        scene.step();
        let mut corner = Vec3::zero();
        for own in &scene.bodies {
            let half = own.state.q_wb.rotate(Vec3::new(0.1, 0.0, 0.0));
            let off = own.state.position_m - half - corner;
            assert!(off.norm() < 2e-4, "{tick}: {off:?}");
            corner = own.state.position_m + half;
        }
    }
    Ok(())
}

/// Two bodies in space with a rope of 1 m between points off their centers, which the second flies
/// away on.
fn tether() -> Result<(Scene, JointId), Failure> {
    let mut scene = Scene::new(0.0);
    // Alike about all axes, so that they turn exactly between the impulses.
    let one = scene.add((1.0, [0.05; 3]), &[], still([0.0; 3]))?;
    let flying = RigidBodyState {
        velocity_m_s: Vec3::new(2.0, 0.7, -0.4),
        omega_rad_s: Vec3::new(0.3, -0.2, 0.5),
        ..still([0.6, 0.1, 0.0])
    };
    let other = scene.add((3.0, [0.15; 3]), &[], flying)?;
    let ends = [on(one, [0.05, 0.02, -0.03]), on(other, [-0.04, 0.01, 0.06])];
    let rope = scene.world.add_joint(ends, Joint::Rope { length_m: 1.0 })?;
    Ok((scene, rope))
}

/// The second criterion of #59: a rope does nothing while it is slack. When it snaps taut, and
/// swings after that, momentum and angular momentum stay as they were.
#[test]
fn a_rope_that_snaps_taut_keeps_the_momenta() -> Result<(), Failure> {
    let (mut scene, rope) = tether()?;
    let [push, spin] = scene.momenta();
    let energy_j = scene.moving_j();
    let mut taut = None;
    for tick in 0..4000_u32 {
        scene.step();
        let [pull, turn] = scene.world.joint_impulses(rope).ok_or("the rope")?;
        assert!(turn.norm() <= 0.0);
        if pull.norm() > 0.0 {
            taut = taut.or(Some(tick));
        }
        // Until then the bodies fly as if there were none.
        if taut.is_none() {
            assert!(scene.state(0)?.velocity_m_s.norm() <= 0.0);
        }
        let [push_now, spin_now] = scene.momenta();
        assert!((push_now - push).norm() < 1e-12, "{tick}: {push_now:?}");
        assert!((spin_now - spin).norm() < 1e-12, "{tick}: {spin_now:?}");
        assert!(scene.moving_j() < 1.001 * energy_j, "{tick}");
    }
    assert!(
        taut.is_some_and(|tick| (150..300).contains(&tick)),
        "{taut:?}"
    );
    assert!(scene.moving_j() < 0.9 * energy_j);
    Ok(())
}

/// A straight snatch is a collision that does not bounce: both go on at their common speed, and the
/// energy of their parting is lost.
#[test]
fn a_straight_snatch_leaves_the_common_speed() -> Result<(), Failure> {
    let mut scene = Scene::new(0.0);
    let one = scene.add((1.0, SMALL), &[], still([0.0; 3]))?;
    let flying = RigidBodyState {
        velocity_m_s: Vec3::new(2.0, 0.0, 0.0),
        ..still([0.5, 0.0, 0.0])
    };
    let other = scene.add((3.0, SMALL), &[], flying)?;
    let rope = Joint::Rope { length_m: 1.0 };
    let ends = [on(one, [0.0; 3]), on(other, [0.0; 3])];
    let rope = scene.world.add_joint(ends, rope)?;
    let mut most_n_s = 0.0_f64;
    for _ in 0..500 {
        scene.step();
        let [pull, _] = scene.world.joint_impulses(rope).ok_or("the rope")?;
        most_n_s = most_n_s.max(-pull.x);
    }
    for body in 0..2 {
        let off = scene.state(body)?.velocity_m_s - Vec3::new(1.5, 0.0, 0.0);
        assert!(off.norm() < 1e-9, "{off:?}");
    }
    // 3 kg slowed by 0.5 m/s, within one step.
    assert!((most_n_s - 1.5).abs() < 1e-9, "{most_n_s}");
    let gap = scene.state(1)?.position_m - scene.state(0)?.position_m;
    assert!((gap.norm() - 1.0).abs() < 1e-9, "{gap:?}");
    Ok(())
}

/// A weight that hangs still pulls with its weight on each kind of joint.
#[test]
fn a_joint_carries_the_weight() -> Result<(), Failure> {
    for joint in [Joint::Rope { length_m: 1.0 }, Joint::Ball, hinge(None)] {
        let mut scene = pendulum(joint, 0.0)?;
        for _ in 0..100 {
            scene.step();
        }
        // It is the scene's only joint.
        let name = first_joint(&mut scene)?;
        let [pull, turn] = scene.world.joint_impulses(name).ok_or("a joint")?;
        assert!((pull - Vec3::new(0.0, 0.0, -G * DT_S)).norm() < 1e-9);
        assert!(turn.norm() < 1e-12);
        let place = scene.state(0)?.position_m;
        assert!(
            (place - Vec3::new(0.0, 0.0, 1.0)).norm() < 1e-9,
            "{place:?}"
        );
    }
    Ok(())
}

/// The name of the first joint added: names count up, and the next one tells it.
fn first_joint(scene: &mut Scene) -> Result<JointId, Failure> {
    let body = scene.bodies.first().ok_or("a body")?.body;
    let mut twin = ContactWorld::new();
    let own = twin.add_body(&props(1.0, SMALL)?, &[])?;
    assert_eq!(own, body);
    Ok(twin.add_joint([on_world([0.0; 3]), on(own, [0.0; 3])], Joint::Ball)?)
}

fn hinge_angle(state: &RigidBodyState) -> f64 {
    let down = state.q_wb.rotate(Vec3::new(0.0, 0.0, 1.0));
    libm::atan2(down.x, down.z)
}

/// A hinge turns between its limits and stops there without bouncing, on either side.
#[test]
fn a_hinge_stops_at_its_limits() -> Result<(), Failure> {
    let limits = [-0.3, 0.8];
    let mut scene = pendulum(hinge(Some(limits)), 0.7)?;
    let mut least = f64::INFINITY;
    let mut stopped_rad_s = None;
    for _ in 0..3000 {
        scene.step();
        let state = scene.state(0)?;
        least = least.min(hinge_angle(&state));
        if hinge_angle(&state) < -0.3 + 1e-9 {
            stopped_rad_s = stopped_rad_s.or(Some(state.omega_rad_s.norm()));
        }
    }
    // The step in which it meets the limit takes all of its speed.
    assert!(
        stopped_rad_s.is_some_and(|speed| speed < 1e-6),
        "{stopped_rad_s:?}"
    );
    // It swings down against the lower limit, stops, and swings back.
    assert!((least + 0.3).abs() < 1e-9, "{least}");
    // Pushed sideways it leans on the upper one.
    scene.gravity = Vec3::new(20.0, 0.0, G);
    for _ in 0..3000 {
        scene.step();
    }
    let state = scene.state(0)?;
    assert!((hinge_angle(&state) - 0.8).abs() < 1e-9);
    assert!(state.omega_rad_s.norm() < 1e-6);
    // The stop turns it back with the moment of that push about the pivot.
    let name = first_joint(&mut scene)?;
    let [_, turn] = scene.world.joint_impulses(name).ok_or("a joint")?;
    let moment = state.position_m.cross(scene.gravity).y;
    assert!((turn.y + moment * DT_S).abs() < 1e-6, "{turn:?} {moment}");
    Ok(())
}

/// A hinge lets a body turn about its axis alone, whatever pushes it.
#[test]
fn a_hinge_keeps_its_axis() -> Result<(), Failure> {
    let mut scene = pendulum(hinge(None), 1.0)?;
    scene.gravity = Vec3::new(1.0, 6.0, G);
    for _ in 0..3000 {
        scene.step();
        let axis = scene.state(0)?.q_wb.rotate(Vec3::new(0.0, 1.0, 0.0));
        assert!((axis - Vec3::new(0.0, 1.0, 0.0)).norm() < 1e-9, "{axis:?}");
        assert!(scene.state(0)?.position_m.y.abs() < 1e-9);
    }
    Ok(())
}

/// A hinge between two bodies that are not built alike: at the angle zero the second body stands as
/// `q_rest` says.
#[test]
fn a_hinge_measures_from_its_rest() -> Result<(), Failure> {
    let q_rest = Rotation::<Body, Body>::identity().plus(Vec3::new(0.0, 0.0, 0.5 * PI));
    let mut scene = Scene::new(0.0);
    let one = scene.add((1.0, LONG), &[], still([0.0; 3]))?;
    let q_wb = Rotation::<World, Body>::identity() * q_rest;
    let place = Vec3::new(0.2, 0.0, 0.0);
    let turning = RigidBodyState {
        omega_rad_s: Vec3::new(0.0, 0.0, 2.0),
        ..RigidBodyState::at_rest(place, q_wb)
    };
    let other = scene.add((1.0, LONG), &[], turning)?;
    let joint = Joint::Hinge {
        axis: Vec3::new(0.0, 0.0, 1.0),
        q_rest,
        limits_rad: Some([-0.1, 0.1]),
    };
    let ends = [on(one, [0.2, 0.0, 0.0]), on(other, [0.0; 3])];
    scene.world.add_joint(ends, joint)?;
    for _ in 0..1000 {
        scene.step();
    }
    let turned = scene.state(0)?.q_wb.inverse() * scene.state(1)?.q_wb * q_rest.inverse();
    let angle = turned.log().z;
    // The solver leaves up to 1e-7 rad/s at the stop.
    assert!((angle - 0.1).abs() < 2e-7, "{angle}");
    assert!((turned.log().norm() - angle).abs() < 1e-9);
    Ok(())
}

/// Two bodies hinged at their centers, which tumble as one and turn against each other at 3 rad/s.
fn tumbling() -> Result<Scene, Failure> {
    let mut scene = Scene::new(0.0);
    // Alike about all axes, so that they turn exactly between the impulses.
    let one = scene.add((1.0, [0.02; 3]), &[], still([0.0; 3]))?;
    let turning = RigidBodyState {
        omega_rad_s: Vec3::new(4.0, 3.0, -2.0),
        ..still([0.0; 3])
    };
    let other = scene.add((2.0, [0.05; 3]), &[], turning)?;
    let ends = [on(one, [0.0; 3]), on(other, [0.0; 3])];
    scene.world.add_joint(ends, hinge(None))?;
    Ok(scene)
}

/// A hinge in space passes on what one body loses to the other. Its turning impulse is all that the
/// second one gains, the two tumble as one, and nothing changes how fast they turn about it.
#[test]
fn a_hinge_in_space_keeps_the_momenta() -> Result<(), Failure> {
    let mut scene = tumbling()?;
    let name = first_joint(&mut scene)?;
    let [_, spin] = scene.momenta();
    for tick in 0..2000 {
        let before = scene.state(1)?;
        scene.step();
        let [one, other] = [scene.state(0)?, scene.state(1)?];
        let [_, spin_now] = scene.momenta();
        assert!((spin_now - spin).norm() < 1e-12, "{tick}: {spin_now:?}");
        let [rate_one, rate_other] = [one, other].map(|own| own.q_wb.rotate(own.omega_rad_s));
        let [_, turn] = scene.world.joint_impulses(name).ok_or("a joint")?;
        let gained = (rate_other - before.q_wb.rotate(before.omega_rad_s)) * 0.05;
        assert!(
            (gained - turn).norm() < 1e-12,
            "{tick}: {gained:?} {turn:?}"
        );
        let axis = one.q_wb.rotate(Vec3::new(0.0, 1.0, 0.0));
        let apart = rate_other - rate_one;
        let about = apart.dot(axis);
        assert!((apart - axis * about).norm() < 1e-6, "{tick}: {apart:?}");
        assert!((about - 3.0).abs() < 1e-3, "{tick}: {about}");
    }
    Ok(())
}

/// A light body that reaches its stop at 10 µrad/s is not taken for one that stands there.
#[test]
fn a_stop_is_solved_to_the_end() -> Result<(), Failure> {
    let mut scene = Scene::new(0.0);
    let turning = RigidBodyState {
        omega_rad_s: Vec3::new(0.0, 1e-5, 0.0),
        ..still([0.0; 3])
    };
    let body = scene.add((1.0, SMALL), &[], turning)?;
    let ends = [on_world([0.0; 3]), on(body, [0.0; 3])];
    scene.world.add_joint(ends, hinge(Some([0.0, 0.0])))?;
    assert_eq!(scene.step().iterations, 4);
    assert!(scene.state(0)?.omega_rad_s.norm() < 1e-15);
    Ok(())
}

/// Two balls that overlap, joined by `joint` at their centers' middle, and how fast they end up.
fn overlapping(joint: Joint) -> Result<f64, Failure> {
    let shape = Fixture {
        shape: Shape::sphere(0.1)?,
        position_m: Vec3::zero(),
        q_bp: Rotation::<Body, Part>::identity(),
    };
    let shapes = [(shape, Material::default())];
    let mut scene = Scene::new(0.0);
    let one = scene.add((1.0, SMALL), &shapes, still([0.0; 3]))?;
    let other = scene.add((1.0, SMALL), &shapes, still([0.1, 0.0, 0.0]))?;
    let ends = [on(one, [0.05, 0.0, 0.0]), on(other, [-0.05, 0.0, 0.0])];
    scene.world.add_joint(ends, joint)?;
    for _ in 0..200 {
        let points = scene.step().points;
        // Of joined bodies the contacts are not even looked for.
        assert!(points == 0 || matches!(joint, Joint::Rope { .. }));
    }
    Ok((scene.state(1)?.position_m - scene.state(0)?.position_m).norm())
}

/// A ball joint or hinge joins bodies that overlap there; a rope keeps them solid.
#[test]
fn joined_bodies_pass_through_each_other() -> Result<(), Failure> {
    for joint in [Joint::Ball, hinge(None)] {
        assert!((overlapping(joint)? - 0.1).abs() < 1e-12);
    }
    assert!(overlapping(Joint::Rope { length_m: 1.0 })? > 0.15);
    Ok(())
}

/// A ball that touches one of two joined bodies is still pushed away by it.
#[test]
fn what_is_not_joined_stays_solid() -> Result<(), Failure> {
    let shape = Fixture {
        shape: Shape::sphere(0.1)?,
        position_m: Vec3::zero(),
        q_bp: Rotation::<Body, Part>::identity(),
    };
    let shapes = [(shape, Material::default())];
    let mut scene = Scene::new(0.0);
    let one = scene.add((1.0, SMALL), &shapes, still([0.0; 3]))?;
    let other = scene.add((1.0, SMALL), &shapes, still([0.1, 0.0, 0.0]))?;
    scene.add((1.0, SMALL), &shapes, still([0.29, 0.0, 0.0]))?;
    let ends = [on(one, [0.05, 0.0, 0.0]), on(other, [-0.05, 0.0, 0.0])];
    scene.world.add_joint(ends, Joint::Ball)?;
    assert_eq!(scene.step().points, 1);
    Ok(())
}

/// A box that sleeps on the ground wakes when the weight it is tied to falls and pulls.
#[test]
fn a_rope_wakes_what_sleeps() -> Result<(), Failure> {
    let rough = Material {
        friction: 0.1,
        ..Material::default()
    };
    let level = (Vec3::zero(), Rotation::<World, Part>::identity());
    let mut scene = Scene::new(G);
    scene.world.add_fixed(Shape::HalfSpace, level, rough);
    let shape = Fixture {
        shape: Shape::cuboid([0.1; 3])?,
        position_m: Vec3::zero(),
        q_bp: Rotation::<Body, Part>::identity(),
    };
    let sleeper = scene.add((1.0, SMALL), &[(shape, rough)], still([0.0, 0.0, -0.1]))?;
    for _ in 0..1000 {
        scene.step();
    }
    assert_eq!(scene.step().asleep, 1);
    let thrown = RigidBodyState {
        velocity_m_s: Vec3::new(5.0, 0.0, -5.0),
        ..still([0.5, 0.0, -0.1])
    };
    let weight = scene.add((2.0, SMALL), &[], thrown)?;
    let ends = [on(sleeper, [0.0; 3]), on(weight, [0.0; 3])];
    scene.world.add_joint(ends, Joint::Rope { length_m: 1.0 })?;
    for _ in 0..200 {
        scene.step();
    }
    assert!(scene.state(0)?.position_m.x > 0.05);
    Ok(())
}

/// What drifts by a sleeper at a millimeter a second, on a rope that hangs slack between them, does not
/// fall asleep with it.
#[test]
fn a_slack_rope_lets_the_other_sleep_alone() -> Result<(), Failure> {
    let level = (Vec3::zero(), Rotation::<World, Part>::identity());
    let mut world = ContactWorld::new();
    world.add_fixed(Shape::HalfSpace, level, Material::default());
    let shape = Fixture {
        shape: Shape::cuboid([0.1; 3])?,
        position_m: Vec3::zero(),
        q_bp: Rotation::<Body, Part>::identity(),
    };
    let sleeper = world.add_body(&props(1.0, SMALL)?, &[(shape, Material::default())])?;
    let drifter = world.add_body(&props(1.0, SMALL)?, &[])?;
    // Tied to its lower side, where the rope is slack: it would not reach the upper one.
    let ends = [on(sleeper, [0.0; 3]), on(drifter, [0.0, 0.0, 0.3])];
    world.add_joint(ends, Joint::Rope { length_m: 1.0 })?;
    let mut states = [still([0.6, 0.0, -0.1]), still([0.6, 0.0, -0.9])];
    states[1].velocity_m_s = Vec3::new(1e-3, 0.0, 0.0);
    let mut asleep = 0;
    for _ in 0..2000 {
        let [lying, drifting] = states;
        let falling = RigidBodyState {
            velocity_m_s: lying.velocity_m_s + Vec3::new(0.0, 0.0, G * DT_S),
            ..lying
        };
        let moved = RigidBodyState {
            position_m: drifting.position_m + drifting.velocity_m_s * DT_S,
            ..drifting
        };
        world.place(sleeper, &lying, &falling);
        world.place(drifter, &drifting, &moved);
        asleep = world.solve(DT_S).asleep;
        states = [sleeper, drifter].map(|body| world.state(body).unwrap_or(lying));
    }
    assert_eq!(asleep, 1);
    assert!((states[1].position_m.x - 0.602).abs() < 1e-12);
    Ok(())
}

/// Joints that make no sense are refused.
#[test]
fn what_a_scene_refuses() -> Result<(), Failure> {
    let mut world = ContactWorld::new();
    let one = world.add_body(&props(1.0, SMALL)?, &[])?;
    let mut larger = ContactWorld::new();
    let last = (0..2).map(|_| {
        larger
            .add_body(&props(1.0, SMALL)?, &[])
            .map_err(Failure::from)
    });
    let stranger = last.last().ok_or("a body")??;
    let anchor = on_world([0.0; 3]);
    let ends = [anchor, on(one, [0.0; 3])];
    let hinged = |length: f64, limits: [f64; 2]| Joint::Hinge {
        axis: Vec3::new(0.0, length, 0.0),
        q_rest: Rotation::identity(),
        limits_rad: Some(limits),
    };
    for (pair, joint, why) in [
        ([anchor, anchor], Joint::Ball, SceneError::SameBody),
        ([ends[1], ends[1]], Joint::Ball, SceneError::SameBody),
        (
            [anchor, on(stranger, [0.0; 3])],
            Joint::Ball,
            SceneError::NoSuchBody,
        ),
        (ends, Joint::Rope { length_m: 0.0 }, SceneError::RopeLength),
        (
            ends,
            Joint::Rope { length_m: f64::NAN },
            SceneError::RopeLength,
        ),
        (ends, hinged(1.1, [-1.0, 1.0]), SceneError::HingeAxis),
        (ends, hinged(f64::NAN, [-1.0, 1.0]), SceneError::HingeAxis),
        (ends, hinged(1.0, [1.0, -1.0]), SceneError::HingeLimits),
        (ends, hinged(1.0, [-PI, 1.0]), SceneError::HingeLimits),
        (ends, hinged(1.0, [-1.0, PI]), SceneError::HingeLimits),
    ] {
        assert_eq!(world.add_joint(pair, joint), Err(why));
        assert!(!why.to_string().is_empty());
    }
    assert!(world.add_joint(ends, hinged(1.0, [0.5, 0.5])).is_ok());
    for _ in 1..MAX_JOINTS {
        world.add_joint(ends, Joint::Ball)?;
    }
    let full = world.add_joint(ends, Joint::Ball);
    assert_eq!(full, Err(SceneError::JointsFull));
    let messages = [SceneError::Full, SceneError::JointsFull].map(|own| own.to_string());
    assert!(messages.iter().all(|own| own.contains("no more than")));
    Ok(())
}

/// The scene's fingerprint has its joints' impulses in it: that is all that differs between two
/// pendulums that have swung for as long, both too fast to be taken for still.
#[test]
fn joints_have_their_fingerprint() -> Result<(), Failure> {
    let swung = |angle_rad: f64| {
        let mut scene = pendulum(hinge(None), angle_rad)?;
        for _ in 0..200 {
            scene.step();
        }
        let mut hasher = StateHasher::new();
        scene.world.hash_state(&mut hasher);
        Ok::<_, Failure>(hasher.finish())
    };
    assert_ne!(swung(0.7)?, swung(0.6)?);
    assert_eq!(swung(0.7)?, swung(0.7)?);
    Ok(())
}

/// How hard the solver has to work: the passes of 100 steps, for a hinge pushed askew, for a chain of
/// a weight and a lighter one on ropes, and on ball joints. It starts from the last step's
/// impulses, and stops once a pass changes less than 1e-7 m/s.
#[test]
fn joints_are_found_in_a_few_passes() -> Result<(), Failure> {
    let mut askew = pendulum(hinge(Some([-0.3, 0.8])), 0.7)?;
    askew.gravity = Vec3::new(20.0, 3.0, G);
    let mut scenes = vec![askew];
    for joint in [Joint::Rope { length_m: 0.3 }, Joint::Ball] {
        let mut scene = Scene::new(G);
        let mut from = on_world([0.0; 3]);
        for (mass_kg, along) in [(0.5, 0.3), (0.2, 0.6)] {
            let size = (mass_kg, [mass_kg * 0.01; 3]);
            let body = scene.add(size, &[], still([along, 0.0, 0.0]))?;
            let end = if joint == Joint::Ball {
                [-0.3, 0.0, 0.0]
            } else {
                [0.0; 3]
            };
            scene.world.add_joint([from, on(body, end)], joint)?;
            from = on(body, [0.0; 3]);
        }
        scenes.push(scene);
    }
    let passes = scenes.iter_mut().map(|scene| {
        let steps = (0..100).map(|_| scene.step());
        steps.fold(0, |sum, report| {
            assert!(report.residual_m_s < 1e-7, "{report:?}");
            sum + report.iterations
        })
    });
    let passes: Vec<u32> = passes.collect();
    assert_eq!(passes, [533, 1201, 1182]);
    Ok(())
}
