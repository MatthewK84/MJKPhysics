//! The rotors' induced flow as vehicle states (#109): the hover of tier 3, loads and rates that
//! turn with the direction of flight, the mirror image for the other spin, a stopped rotor, stable
//! steps in fast flight, fingerprints that change only when the states are there, and refusals.

use mjk_aero::rotor::{InducedFlow, RotorTier, Spin};
use mjk_control::multirotor::{Mode, Setpoint};
use mjk_dynamics::{Coordinates, Integrator, LieSystem, RigidBodyState, Rk4, Rkmk4, System, World};
use mjk_math::{Body, Rotation, StateHash, StateHasher, Vec3};
use mjk_sim::config::{
    Airframe, InflowKind, RotorChoice, RotorModelError, inflow_profile, load_airframe, sea_level,
};
use mjk_sim::flight::plant::{MIN_INFLOW_HZ, PlantError, PlantState, PlantTangent, VehiclePlant};
use mjk_sim::flight::vehicle::Flight;
use mjk_sim::rotor_inflow::{DiskAxes, RotorInflow, VehicleInflow};
use mjk_sim::vehicle::{Multirotor, RotorShare, VehicleError, VehicleRotor};

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const HOVER_RAD_S: f64 = 433.0;

/// Tier 3 with its induced flow lagging.
const LAGGED: RotorChoice = RotorChoice {
    tier: Some(RotorTier::BemtOblique),
    inflow: Some(InflowKind::Dynamic),
};

type Failure = Box<dyn std::error::Error>;

fn example() -> Result<Airframe, Failure> {
    Ok(load_airframe("example-quadrotor.toml", EXAMPLE)?.airframe)
}

/// The example's first rotor with its hub at the body's origin and its thrust up, spinning
/// `spin`: alone, so what it carries is its own.
fn rotor(spin: Spin) -> Result<VehicleRotor, Failure> {
    let vehicle = Multirotor::from_airframe(&example()?, LAGGED)?;
    let first = vehicle.rotors().first().ok_or("a rotor")?;
    Ok(VehicleRotor {
        hub_b: Vec3::zero(),
        axis_b: Vec3::new(0.0, 0.0, -1.0),
        spin,
        ..*first
    })
}

/// `rotor` turning at `speed_rad_s` in the flow `inflow`, its hub moving at `velocity_m_s`.
fn share(
    rotor: &VehicleRotor,
    speed_rad_s: f64,
    velocity_m_s: [f64; 3],
    inflow: &RotorInflow,
) -> Result<RotorShare, Failure> {
    let vehicle = Multirotor::new(vec![*rotor], None)?;
    let state = RigidBodyState {
        velocity_m_s: Vec3::from_array(velocity_m_s),
        ..RigidBodyState::at_rest(Vec3::new(0.0, 0.0, -50.0), Rotation::identity())
    };
    let loads = vehicle.loads_in(&state, &[speed_rad_s], &[*inflow], &sea_level(), None)?;
    Ok(loads.rotors[0])
}

fn flow(uniform_m_s: f64, gradient_b: [f64; 3]) -> RotorInflow {
    RotorInflow {
        uniform_m_s,
        gradient_b: Vec3::from_array(gradient_b),
    }
}

/// `v` turned a quarter turn about the body's vertical axis.
fn quarter(v: Vec3<Body>) -> Vec3<Body> {
    Vec3::new(-v.y, v.x, v.z)
}

/// `v` mirrored left to right.
fn mirrored(v: Vec3<Body>) -> Vec3<Body> {
    Vec3::new(v.x, -v.y, v.z)
}

/// Asserts that two vectors are within `within` of each other.
fn near(found: Vec3<Body>, expected: Vec3<Body>, within: f64) {
    assert!((found - expected).norm() < within, "{found:?} {expected:?}");
}

/// The flow left after `ticks` milliseconds at `velocity_m_s`, from `start`, by the midpoint rule.
fn settle(
    rotor: &VehicleRotor,
    velocity_m_s: [f64; 3],
    start: RotorInflow,
    ticks: u32,
) -> Result<RotorInflow, Failure> {
    let mut now = start;
    for _ in 0..ticks {
        let rate = share(rotor, HOVER_RAD_S, velocity_m_s, &now)?.inflow_rate;
        let middle = now + rate * 0.5e-3;
        now = now + share(rotor, HOVER_RAD_S, velocity_m_s, &middle)?.inflow_rate * 1e-3;
    }
    Ok(now)
}

#[test]
fn harmonics_and_body_axes_undo_each_other() {
    let axes = DiskAxes {
        x: Vec3::new(0.6, 0.8, 0.0),
        y: Vec3::new(0.8, -0.6, 0.0),
    };
    let flow = flow(5.0, [1.0, 3.0, 0.0]);
    for (spin, sine) in [(Spin::CounterClockwise, 1.0), (Spin::Clockwise, -1.0)] {
        let harmonics = flow.harmonics(&axes, spin);
        let expected = InducedFlow {
            uniform_m_s: 5.0,
            sine_m_s: sine,
            cosine_m_s: -3.0,
        };
        assert!((harmonics.sine_m_s - expected.sine_m_s).abs() < 1e-15);
        assert!((harmonics.cosine_m_s - expected.cosine_m_s).abs() < 1e-15);
        let back = RotorInflow::from_harmonics(&harmonics, &axes, spin);
        assert!((back.uniform_m_s - 5.0).abs() < 1e-15);
        near(back.gradient_b, flow.gradient_b, 1e-14);
    }
}

/// Turning the flight and the flow together turns the loads and the rate with them.
#[test]
fn loads_turn_with_the_direction_of_flight() -> Result<(), Failure> {
    for spin in [Spin::CounterClockwise, Spin::Clockwise] {
        let one = rotor(spin)?;
        let start = flow(4.0, [-1.0, 0.5, 0.0]);
        let turned = RotorInflow {
            gradient_b: quarter(start.gradient_b),
            ..start
        };
        let north = share(&one, HOVER_RAD_S, [8.0, 0.0, -1.0], &start)?;
        let east = share(&one, HOVER_RAD_S, [0.0, 8.0, -1.0], &turned)?;
        near(east.force_b, quarter(north.force_b), 1e-12);
        near(east.moment_b, quarter(north.moment_b), 1e-12);
        assert!((east.inflow_rate.uniform_m_s - north.inflow_rate.uniform_m_s).abs() < 1e-9);
        let rate = quarter(north.inflow_rate.gradient_b);
        near(east.inflow_rate.gradient_b, rate, 1e-9);
    }
    Ok(())
}

/// With no motion across the disk the loads do not depend on the axes chosen for it: they are
/// the limit of a creeping motion in any direction. The blades are solved at 24 azimuths from the
/// motion's direction, so the match is close for directions 15° apart and to a few parts in a
/// million of the thrust between them.
#[test]
fn loads_do_not_jump_as_the_motion_across_the_disk_stops() -> Result<(), Failure> {
    let start = flow(4.0, [-1.0, 0.5, 0.0]);
    let directions = [
        ([1e-7, 0.0], 1e-8, 1e-4),
        ([0.0, 1e-7], 1e-8, 1e-4),
        ([-1e-7, 0.0], 1e-8, 1e-4),
        ([7e-8, -7e-8], 1e-8, 1e-4),
        ([6e-8, -8e-8], 2e-5, 2e-2),
    ];
    for spin in [Spin::CounterClockwise, Spin::Clockwise] {
        let one = rotor(spin)?;
        let still = share(&one, HOVER_RAD_S, [0.0, 0.0, -1.0], &start)?;
        assert!(still.inflow_rate.gradient_b.norm() > 100.0, "{still:?}");
        for ([x, y], force_n, rate_m_s2) in directions {
            let creeping = share(&one, HOVER_RAD_S, [x, y, -1.0], &start)?;
            near(creeping.force_b, still.force_b, force_n);
            near(creeping.moment_b, still.moment_b, 1e-8);
            let rate = creeping.inflow_rate;
            assert!((rate.uniform_m_s - still.inflow_rate.uniform_m_s).abs() < 1e-5);
            near(rate.gradient_b, still.inflow_rate.gradient_b, rate_m_s2);
        }
    }
    Ok(())
}

/// The same for rotors facing forward, to the side and tilted, each moving along its own axis.
#[test]
fn rotors_facing_any_way_have_axes_at_rest() -> Result<(), Failure> {
    let (x, y) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
    for (axis_b, in_disk) in [(x, y), (y, x), (Vec3::new(0.28, 0.0, -0.96), y)] {
        let turned = VehicleRotor {
            axis_b,
            ..rotor(Spin::CounterClockwise)?
        };
        let start = RotorInflow {
            uniform_m_s: 4.0,
            gradient_b: in_disk + axis_b.cross(in_disk) * 0.5,
        };
        let along = axis_b.to_array();
        let across = (axis_b + in_disk * 1e-7).to_array();
        let still = share(&turned, HOVER_RAD_S, along, &start)?;
        let creeping = share(&turned, HOVER_RAD_S, across, &start)?;
        near(creeping.force_b, still.force_b, 1e-6);
        let rate = still.inflow_rate.gradient_b;
        near(creeping.inflow_rate.gradient_b, rate, 1e-2);
        assert!(rate.dot(axis_b).abs() < 1e-9, "in the disk: {rate:?}");
        assert!(rate.norm() > 50.0, "{rate:?}");
    }
    Ok(())
}

/// In forward flight the flow settles stronger toward the back of the disk, and the other spin's
/// is its mirror image.
#[test]
fn the_flow_settles_toward_the_back_and_mirrors_with_the_spin() -> Result<(), Failure> {
    let start = flow(4.0, [0.0; 3]);
    let settled = |spin| settle(&rotor(spin)?, [8.0, 0.0, 0.0], start, 60);
    let ccw = settled(Spin::CounterClockwise)?;
    let cw = settled(Spin::Clockwise)?;
    assert!(ccw.gradient_b.x < -0.5, "{ccw:?}");
    assert!(ccw.gradient_b.y.abs() > 0.05, "{ccw:?}");
    assert!((ccw.uniform_m_s - cw.uniform_m_s).abs() < 1e-9);
    near(cw.gradient_b, mirrored(ccw.gradient_b), 1e-9);
    let one = rotor(Spin::CounterClockwise)?;
    let rate = share(&one, HOVER_RAD_S, [8.0, 0.0, 0.0], &ccw)?.inflow_rate;
    assert!(rate.uniform_m_s.abs() < 0.1, "settled: {rate:?}");
    Ok(())
}

/// A rotor turning at a fixed speed on a hub in fixed motion: only its flow changes.
struct Fixed {
    rotor: VehicleRotor,
    velocity: [f64; 3],
}

impl System for Fixed {
    type Coordinates = VehicleInflow<1>;

    fn rate(&self, _t: f64, y: &VehicleInflow<1>) -> VehicleInflow<1> {
        let [now] = y.rotors();
        share(&self.rotor, HOVER_RAD_S, self.velocity, &now).map_or(*y * f64::NAN, |share| {
            VehicleInflow(Some([share.inflow_rate]))
        })
    }
}

/// In fast flight, where the flow answers fastest, steps of a millisecond still settle.
#[test]
fn a_millisecond_steps_the_fastest_flow() -> Result<(), Failure> {
    let one = rotor(Spin::CounterClockwise)?;
    for velocity in [[25.0, 0.0, 0.0], [15.0, 0.0, -10.0], [0.0, 0.0, -12.0]] {
        let fixed = Fixed {
            rotor: one,
            velocity,
        };
        let step_s = 1.0 / f64::from(MIN_INFLOW_HZ);
        let mut now = VehicleInflow(Some([flow(4.0, [1.0, 1.0, 0.0])]));
        for _ in 0..100 {
            now = Rk4.step(&fixed, 0.0, &now, step_s);
        }
        let end = now.rotors()[0];
        let rate = share(&one, HOVER_RAD_S, velocity, &end)?.inflow_rate;
        let left = rate.uniform_m_s.abs() + rate.gradient_b.norm();
        assert!(left < 1e-3, "{velocity:?}: {left}");
    }
    Ok(())
}

/// A stopped rotor's flow dies away and pushes on nothing.
#[test]
fn a_stopped_rotors_flow_dies_away() -> Result<(), Failure> {
    let one = rotor(Spin::Clockwise)?;
    for velocity in [[0.0; 3], [5.0, 2.0, 1.0]] {
        let mut now = flow(4.0, [1.0, -1.0, 0.0]);
        let first = share(&one, 0.0, velocity, &now)?;
        assert!(first.inflow_rate.uniform_m_s < -100.0, "{first:?}");
        assert!(first.inflow_rate.gradient_b.dot(now.gradient_b) < 0.0);
        assert_eq!(first.force_b, Vec3::zero());
        assert_eq!(first.torque_n_m.to_bits(), 0.0_f64.to_bits());
        for _ in 0..500 {
            now = now + share(&one, 0.0, velocity, &now)?.inflow_rate * 5e-4;
        }
        assert!(now.uniform_m_s.abs() < 0.3, "{now:?}");
        assert!(now.gradient_b.norm() < 0.1, "{now:?}");
    }
    Ok(())
}

/// Air coming up through the disk raises the flag, and only for a rotor with the state.
#[test]
fn a_held_wake_is_flagged() -> Result<(), Failure> {
    let one = rotor(Spin::Clockwise)?;
    let sinking = [0.0, 0.0, 6.0];
    let still = flow(4.0, [0.0; 3]);
    assert!(share(&one, HOVER_RAD_S, sinking, &still)?.inflow_held);
    assert!(!share(&one, HOVER_RAD_S, [0.0; 3], &still)?.inflow_held);
    let quick = VehicleRotor {
        inflow: None,
        ..one
    };
    let share = share(&quick, HOVER_RAD_S, sinking, &still)?;
    assert!(!share.inflow_held);
    assert_eq!(share.inflow_rate, RotorInflow::default());
    Ok(())
}

/// The example flown by its controller with `choice`, hovering 10 m up, and its start.
fn hovering(choice: RotorChoice) -> Result<(Flight<4>, PlantState<4>), Failure> {
    let at = Vec3::new(0.0, 0.0, -10.0);
    let hold = Mode::Hold(Setpoint::Position {
        position_m: at,
        yaw_rad: 0.0,
    });
    let mut flight = Flight::from_airframe(&example()?, choice, sea_level(), 1000, hold)?;
    let start = flight.hover_at(at)?;
    Ok((flight, start))
}

/// The trimmed hover starts with the flow of its own thrust: the loads are tier 3's within the
/// 1 % this issue allows, and nothing starts to move.
#[test]
fn the_hover_starts_settled_with_tier_threes_loads() -> Result<(), Failure> {
    let (flight, start) = hovering(LAGGED)?;
    let state = start.body.to_state().ok_or("a finite state")?;
    let plant = flight.plant();
    let lagged = plant.aerodynamics(&state, &start)?;
    let speeds = start.power.speeds.map(|speed| speed.speed_rad_s);
    let quick = plant.vehicle().loads(&state, &speeds, &sea_level())?;
    assert!((lagged.loads.force_w.z / quick.loads.force_w.z - 1.0).abs() < 0.01);
    for (slow, fast) in lagged.rotors.iter().zip(&quick.rotors).take(4) {
        assert!((slow.torque_n_m / fast.torque_n_m - 1.0).abs() < 0.01);
        assert!(fast.torque_n_m > 0.0);
        assert!(slow.inflow_rate.uniform_m_s.abs() < 30.0, "{slow:?}");
        assert_eq!(fast.inflow_rate, RotorInflow::default());
    }
    let flows = start.inflow.0.ok_or("the states")?;
    for one in flows {
        assert!((4.0..5.5).contains(&one.uniform_m_s), "{one:?}");
        assert_eq!(one.gradient_b, Vec3::zero());
    }
    let rate = plant.rate(0.0, &start);
    let first = lagged.rotors[0].inflow_rate;
    assert_eq!(rate.inflow.rotors()[0], first);
    let tangent = LieSystem::tangent_rate(plant, 0.0, &start, &PlantTangent::default());
    assert_eq!(tangent.inflow, rate.inflow);
    Ok(())
}

/// The hover's flow follows the rotor speed it starts at.
#[test]
fn a_hovers_flow_rises_with_the_rotor_speed() -> Result<(), Failure> {
    let (flight, start) = hovering(LAGGED)?;
    let speed = start.power.speeds[0].speed_rad_s;
    let flows = flight
        .plant()
        .hover_inflow(&[speed, 0.5 * speed, 0.0, speed]);
    let [one, half, stopped, _] = flows.rotors();
    assert_eq!(flows.rotors()[0], start.inflow.rotors()[0]);
    assert!((half.uniform_m_s / one.uniform_m_s - 0.5).abs() < 1e-12);
    assert_eq!(stopped, RotorInflow::default());
    let (quick, begin) = hovering(Some(RotorTier::BemtOblique).into())?;
    assert_eq!(begin.inflow, VehicleInflow(None));
    assert_eq!(quick.plant().hover_inflow(&[speed; 4]), VehicleInflow(None));
    assert_eq!(quick.plant().rate(0.0, &begin).inflow, VehicleInflow(None));
    Ok(())
}

/// The lagged hover holds its place for a tenth of a second, and its flow stays a hover's.
#[test]
fn the_lagged_hover_holds() -> Result<(), Failure> {
    let (flight, start) = hovering(LAGGED)?;
    let mut world = World::new(flight, Rkmk4, start, 1000).map_err(|error| error.to_string())?;
    for _ in 0..100 {
        world.step();
    }
    let end = world.current();
    assert!((end.body.position - start.body.position).norm() < 1e-3);
    let change = end.inflow.rotors()[0].uniform_m_s / start.inflow.rotors()[0].uniform_m_s;
    assert!((change - 1.0).abs() < 0.02, "{change}");
    assert_ne!(end.inflow, start.inflow);
    Ok(())
}

fn hash(value: &impl StateHash) -> u64 {
    let mut hasher = StateHasher::new();
    value.hash_state(&mut hasher);
    hasher.finish()
}

/// Without the states a plant hashes as its body and power alone, as before they existed; with
/// them, every one counts.
#[test]
fn the_fingerprint_holds_the_flow_only_when_it_is_a_state() -> Result<(), Failure> {
    let (_, start) = hovering(LAGGED)?;
    let without = PlantState {
        inflow: VehicleInflow(None),
        ..start
    };
    let mut hasher = StateHasher::new();
    start.body.hash_state(&mut hasher);
    start.power.hash_state(&mut hasher);
    assert_eq!(hash(&without), hasher.finish());
    let mut seen = vec![hash(&without), hash(&start)];
    let nudges = [
        flow(1e-9, [0.0; 3]),
        flow(0.0, [1e-9, 0.0, 0.0]),
        flow(0.0, [0.0, 1e-9, 0.0]),
    ];
    for nudge in nudges {
        let mut flows = start.inflow.rotors();
        flows[3] = flows[3] + nudge;
        seen.push(hash(&PlantState {
            inflow: VehicleInflow(Some(flows)),
            ..start
        }));
    }
    seen.sort_unstable();
    seen.dedup();
    assert_eq!(seen.len(), 5, "every fingerprint differs");
    Ok(())
}

#[test]
fn flows_add_and_scale_and_none_is_zero() {
    let one = VehicleInflow(Some([flow(1.0, [2.0, 3.0, 4.0])]));
    let none = VehicleInflow::<1>::default();
    assert_eq!(one + none, one);
    assert_eq!(none + one, one);
    assert_eq!(none + none, none);
    let twice = VehicleInflow(Some([flow(2.0, [4.0, 6.0, 8.0])]));
    assert_eq!(one + one, twice);
    assert_eq!(one * 2.0, twice);
    assert_eq!(none * 2.0, none);
    assert_eq!(one.positions(), none);
    assert_eq!(one.velocities(), one);
    assert_eq!(one.project(), one);
}

/// A plant built for `choice` at `physics_hz`.
fn plant(choice: RotorChoice, physics_hz: u32) -> Result<VehiclePlant<4>, Failure> {
    Ok(VehiclePlant::from_airframe(
        &example()?,
        choice,
        sea_level(),
        physics_hz,
    )?)
}

#[test]
fn a_slower_physics_rate_is_refused() -> Result<(), Failure> {
    let airframe = example()?;
    let build = |choice, hz| VehiclePlant::<4>::from_airframe(&airframe, choice, sea_level(), hz);
    let refused = build(LAGGED, 999).err();
    assert!(
        matches!(refused, Some(PlantError::InflowRate { physics_hz: 999 })),
        "{refused:?}"
    );
    assert_eq!(
        refused.map(|error| error.to_string()).as_deref(),
        Some("dynamic inflow needs a physics rate of at least 1000 Hz, not 999 Hz")
    );
    assert!(build(LAGGED, 1000).is_ok());
    assert!(build(Some(RotorTier::BemtOblique).into(), 500).is_ok());
    Ok(())
}

#[test]
fn only_tier_three_takes_dynamic_inflow() -> Result<(), Failure> {
    let airframe = example()?;
    for tier in [RotorTier::Coefficients, RotorTier::Table, RotorTier::Bemt] {
        let choice = RotorChoice {
            tier: Some(tier),
            ..LAGGED
        };
        let refused = Multirotor::from_airframe(&airframe, choice).err();
        let expected = RotorModelError::Inflow {
            propeller: "10x4.7".to_owned(),
            tier: Some(tier),
        };
        let text = format!(
            "`dynamic` inflow needs the `bemt-oblique` model, not `{}`",
            tier.name()
        );
        assert!(expected.to_string().ends_with(&text), "{expected}");
        match refused {
            Some(VehicleError::Model(RotorModelError::Inflow { tier: found, .. })) => {
                assert_eq!(found, Some(tier));
            }
            other => return Err(format!("{other:?}").into()),
        }
        let written = VehicleRotor {
            model: Multirotor::from_airframe(&airframe, Some(tier))?.rotors()[0].model,
            ..rotor(Spin::Clockwise)?
        };
        let unusable = Multirotor::new(vec![rotor(Spin::Clockwise)?, written], None).err();
        assert!(matches!(unusable, Some(VehicleError::Inflow { index: 1 })));
        assert_eq!(
            unusable.map(|error| error.to_string()).as_deref(),
            Some("rotor 1 needs the `bemt-oblique` model for dynamic inflow")
        );
    }
    let quick = RotorChoice {
        inflow: Some(InflowKind::QuasiSteady),
        ..LAGGED
    };
    let first = airframe.rotors.first().ok_or("a rotor")?;
    assert_eq!(inflow_profile(&airframe, first, quick), Ok(None));
    assert!(!plant(quick, 1000)?.vehicle().has_inflow_states());
    assert!(plant(LAGGED, 1000)?.vehicle().has_inflow_states());
    Ok(())
}
