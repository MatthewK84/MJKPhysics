//! The vehicle plant (#114): the example quadrotor holds its hover at the allocator's duty
//! cycles, falls as quadratic drag says with its motors off, yaws the way its faster rotors'
//! reaction turns it, keeps its total angular momentum when nothing outside pushes it, draws
//! from its battery the charge its bus carries, and runs the same twice.

use mjk_aero::propulsion::{MotorModel, MotorSpeed, PowerState};
use mjk_aero::rotor::RotorTier;
use mjk_control::allocation::Wrench;
use mjk_dynamics::{
    Coordinates, IntegratorKind, LieSystem, Model, RigidBodyCoordinates, RigidBodyState,
    RigidBodyTangent, Rkmk4, System, World,
};
use mjk_env::{Air, G0_M_S2};
use mjk_math::{Rotation, Vec3};
use mjk_sim::allocator::Allocator;
use mjk_sim::config::{Airframe, load_airframe, sea_level};
use mjk_sim::flight::plant::{OpenLoop, PlantError, PlantState, PlantTangent, VehiclePlant};
use mjk_sim::rotor_inflow::VehicleInflow;
use mjk_sim::validation::body_aero::fall_closed_form;

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const PHYSICS_HZ: u32 = 1000;
const ALTITUDE_M: f64 = 50.0;

type Failure = Box<dyn std::error::Error>;
type Flight = World<OpenLoop<4>, Rkmk4>;

fn airframe(text: &str) -> Result<Airframe, Failure> {
    Ok(load_airframe("test.toml", text)?.airframe)
}

fn plant(airframe: &Airframe, air: Air) -> Result<VehiclePlant<4>, PlantError> {
    VehiclePlant::from_airframe(airframe, Some(RotorTier::Coefficients), air, PHYSICS_HZ)
}

/// At rest, level, [`ALTITUDE_M`] above the ground, the rotors at `speed_rad_s`.
fn aloft(speed_rad_s: f64) -> PlantState<4> {
    let position = Vec3::new(0.0, 0.0, -ALTITUDE_M);
    PlantState {
        body: RigidBodyCoordinates::from(RigidBodyState::at_rest(position, Rotation::identity())),
        power: PowerState {
            speeds: [MotorSpeed { speed_rad_s }; 4],
            ..PowerState::default()
        },
        inflow: VehicleInflow::default(),
    }
}

/// The example in steady hover: each rotor at the speed that carries a quarter of the weight,
/// the allocator's duty cycles at the bus voltage that results, and the battery's RC pair
/// charged to that current.
fn hover() -> Result<(Flight, PlantState<4>), Failure> {
    let airframe = airframe(EXAMPLE)?;
    let mut plant = plant(&airframe, sea_level())?;
    let allocator = Allocator::from_airframe(&airframe)?;
    let weight = Wrench {
        thrust_n: airframe.mass.mass_kg() * G0_M_S2,
        moment_b: Vec3::zero(),
    };
    let rc_ohm = airframe
        .battery
        .as_ref()
        .and_then(|b| b.rc)
        .ok_or("an RC pair")?
        .0;
    let mut duties = [0.5; 4];
    let mut start = aloft(0.0);
    for _ in 0..60 {
        plant.set_duties(&duties);
        let bus = plant.bus(&start);
        let commands = allocator.commands(weight, bus.voltage_v)?;
        let thrust = commands.allocation.thrust_n[0];
        start = aloft(speed_for(&airframe, thrust)?);
        start.power.battery.rc_voltage_v = bus.current_a * rc_ohm;
        duties.copy_from_slice(&commands.duty[..4]);
    }
    let world = World::new(OpenLoop::new(plant, duties), Rkmk4, start, PHYSICS_HZ)
        .map_err(|error| format!("{error:?}"))?;
    Ok((world, start))
}

/// The speed at which a rotor of the example gives `thrust_n` at tier 0.
fn speed_for(airframe: &Airframe, thrust_n: f64) -> Result<f64, Failure> {
    let rotor = airframe.rotors.first().ok_or("a rotor")?;
    let model = mjk_sim::config::rotor_model(airframe, rotor, Some(RotorTier::Coefficients))
        .map_err(|error| error.to_string())?;
    match model {
        Some(mjk_aero::rotor::RotorModel::Coefficients(c)) => {
            Ok((thrust_n / c.thrust_n_s2()).sqrt())
        }
        _ => Err("tier 0 coefficients".into()),
    }
}

fn steps(world: &mut Flight, count: u32) {
    for _ in 0..count {
        world.step();
    }
}

#[test]
fn the_hover_duties_hold_the_example_still() -> Result<(), Failure> {
    let (mut world, start) = hover()?;
    let rate = world.model().system().rate(0.0, &start);
    assert!(rate.body.velocity.norm() < 1e-5, "{rate:?}");
    assert!(
        rate.power.speeds.iter().all(|s| s.speed_rad_s.abs() < 1e-9),
        "{rate:?}"
    );
    steps(&mut world, 2 * PHYSICS_HZ);
    let end = world.current();
    // Over 2 s the pack gives up about 14 A·s, its voltage falls a little, and the vehicle sinks
    // by millimeters; it does not drift sideways or turn.
    let sunk = end.body.position.z - start.body.position.z;
    assert!((0.0..0.01).contains(&sunk), "{sunk}");
    assert!(end.body.position.x.abs() < 1e-12 && end.body.position.y.abs() < 1e-12);
    assert!(end.body.angular_velocity.norm() < 1e-12);
    let level = (end.body.attitude.w - 1.0).abs();
    assert!(level < 1e-12, "{level}");
    Ok(())
}

#[test]
fn with_its_motors_off_it_falls_as_quadratic_drag_says() -> Result<(), Failure> {
    let airframe = airframe(EXAMPLE)?;
    let plant = plant(&airframe, sea_level())?;
    let start = aloft(0.0);
    let mut world = World::new(OpenLoop::new(plant, [0.0; 4]), Rkmk4, start, PHYSICS_HZ)
        .map_err(|error| format!("{error:?}"))?;
    steps(&mut world, PHYSICS_HZ);
    let end = world.current();
    let [_, _, area_m2] = airframe.drag.ok_or("drag")?.area_m2;
    let density = sea_level().density_kg_m3;
    let terminal = (2.0 * airframe.mass.mass_kg() * G0_M_S2 / (density * area_m2)).sqrt();
    let (speed, distance) = fall_closed_form(terminal, 1.0);
    let fallen = end.body.position.z - start.body.position.z;
    assert!(
        (end.body.velocity.z - speed).abs() < 1e-9 * speed,
        "{:?} vs {speed}",
        end.body.velocity
    );
    assert!(
        (fallen - distance).abs() < 1e-9 * distance,
        "{fallen} vs {distance}"
    );
    assert!(
        end.power
            .speeds
            .iter()
            .all(|s| s.speed_rad_s.abs() < 1e-300)
    );
    assert!(end.power.battery.charge_drawn_a_s.abs() < 1e-300);
    Ok(())
}

#[test]
fn faster_counterclockwise_rotors_yaw_the_body_nose_right() -> Result<(), Failure> {
    let (mut world, _) = hover()?;
    let duties = world.model().plant().duties();
    // Rotors 0 and 1 turn counterclockwise seen from above; their reaction turns the body the
    // other way, clockwise seen from above, which is a positive yaw rate.
    let faster = [duties[0] * 1.05, duties[1] * 1.05, duties[2], duties[3]];
    world.model_mut().command(faster);
    steps(&mut world, 300);
    let omega = world.current().body.angular_velocity;
    assert!(omega.z > 0.1, "{omega:?}");
    assert!(omega.x.abs() < 1e-9 && omega.y.abs() < 1e-9, "{omega:?}");
    Ok(())
}

#[test]
fn with_nothing_outside_pushing_its_angular_momentum_is_kept() -> Result<(), Failure> {
    // In air 10⁻³⁰⁰ as dense as a kilogram per cubic meter the tier 1 rotors' loads are of that
    // order, nothing beside their spin; gravity acts at the center of mass. (Tier 0 ignores the
    // density, and air of no density at all leaves the ground effect's induced velocity 0/0.)
    let vacuum = Air {
        density_kg_m3: 1e-300,
        ..sea_level()
    };
    let airframe = airframe(EXAMPLE)?;
    let plant = VehiclePlant::from_airframe(&airframe, Some(RotorTier::Table), vacuum, PHYSICS_HZ)?;
    let mut start = aloft(0.0);
    start.body.angular_velocity = Vec3::new(0.3, -0.2, 0.1);
    for (speed, value) in start
        .power
        .speeds
        .iter_mut()
        .zip([400.0, 300.0, 200.0, 100.0])
    {
        speed.speed_rad_s = value;
    }
    let mut world = World::new(
        OpenLoop::new(plant, [0.9, 0.1, 0.6, 0.3]),
        Rkmk4,
        start,
        PHYSICS_HZ,
    )
    .map_err(|error| format!("{error:?}"))?;
    // Eq. (VEH-5), written out: rotors 0 and 1 turn counterclockwise about their axes, rotors 2
    // and 3 clockwise, every axis is body up, and each turns the motor's and propeller's inertia.
    let inertia = match world.model().plant().power().rotors[0].motor {
        MotorModel::Dc(motor) => motor.inertia_kg_m2(),
        MotorModel::Lag(_) => return Err("a DC motor".into()),
    };
    let props = *world.model().plant().props();
    let momentum = |y: &PlantState<4>| -> Result<Vec3<mjk_math::World>, Failure> {
        let state = y.body.to_state().ok_or("a state")?;
        let [a, b, c, d] = y.power.speeds.map(|s| s.speed_rad_s);
        let rotors_b = Vec3::new(0.0, 0.0, -inertia * (a + b - c - d));
        Ok(state
            .q_wb
            .rotate(props.inertia_kg_m2() * state.omega_rad_s + rotors_b))
    };
    let before = momentum(&start)?;
    steps(&mut world, PHYSICS_HZ / 2);
    let end = *world.current();
    let after = momentum(&end)?;
    assert!(
        (after - before).norm() < 1e-12 * before.norm(),
        "{before:?} vs {after:?}"
    );
    let spun_up = end.power.speeds[0].speed_rad_s - 400.0;
    assert!(spun_up > 100.0, "{spun_up}");
    Ok(())
}

#[test]
fn the_battery_gives_up_the_charge_its_bus_carries() -> Result<(), Failure> {
    let (mut world, start) = hover()?;
    let mut carried = 0.0;
    let mut before = world.model().plant().bus(&start).current_a;
    for _ in 0..PHYSICS_HZ {
        world.step();
        let after = world.model().plant().bus(world.current()).current_a;
        carried += 0.5 * (before + after) / f64::from(PHYSICS_HZ);
        before = after;
    }
    let drawn = world.current().power.battery.charge_drawn_a_s;
    assert!(drawn > 7.0, "{drawn}");
    assert!(
        (drawn - carried).abs() < 1e-9 * drawn,
        "{drawn} vs {carried}"
    );
    Ok(())
}

#[test]
fn two_runs_are_bit_identical() -> Result<(), Failure> {
    let mut runs = Vec::new();
    for _ in 0..2 {
        let (mut world, _) = hover()?;
        let duties = world.model().plant().duties();
        world
            .model_mut()
            .command([duties[0] * 1.1, duties[1], duties[2] * 0.9, duties[3]]);
        steps(&mut world, 200);
        runs.push((world.state_hash(), *world.current()));
    }
    let [(a_hash, a), (b_hash, b)] = runs.as_slice() else {
        return Err("two runs".into());
    };
    assert_eq!(a_hash, b_hash);
    assert_eq!(format!("{a:?}"), format!("{b:?}"));
    // The hash sees the state: the same vehicle a meter higher hashes differently.
    let (world, start) = hover()?;
    let mut higher = start;
    higher.body.position.z -= 1.0;
    let model = world.model().clone();
    let raised =
        World::new(model, Rkmk4, higher, PHYSICS_HZ).map_err(|error| format!("{error:?}"))?;
    assert_ne!(world.state_hash(), raised.state_hash());
    Ok(())
}

#[test]
fn the_hash_sees_the_battery_cutoff() -> Result<(), Failure> {
    let high = EXAMPLE.replace(
        "cutoff_voltage = { value = 3.3, unit = \"V\", source = \"illustrative\" }",
        "cutoff_voltage = { value = 4.5, unit = \"V\", source = \"illustrative\" }",
    );
    let start = aloft(500.0);
    let mut models = Vec::new();
    for text in [EXAMPLE.to_owned(), high] {
        let plant = plant(&airframe(&text)?, sea_level())?;
        let mut world = World::new(OpenLoop::new(plant, [0.5; 4]), Rkmk4, start, PHYSICS_HZ)
            .map_err(|error| format!("{error:?}"))?;
        world.step();
        models.push(world.model().clone());
    }
    // The same coordinates and commands; only the second pack has let go.
    let mut hashes = Vec::new();
    for model in models {
        assert!(
            model
                .plant()
                .duties()
                .iter()
                .all(|duty| (duty - 0.5).abs() < 1e-15)
        );
        let world =
            World::new(model, Rkmk4, start, PHYSICS_HZ).map_err(|error| format!("{error:?}"))?;
        hashes.push(world.state_hash());
    }
    assert_ne!(hashes.first(), hashes.get(1));
    Ok(())
}

#[test]
fn the_classical_method_flies_it_as_the_lie_group_method_does() -> Result<(), Failure> {
    let mut ends = Vec::new();
    for kind in [IntegratorKind::Rk4, IntegratorKind::Rkmk4] {
        let (world, start) = hover()?;
        let mut model = world.model().clone();
        let duties = model.plant().duties();
        model.command([
            duties[0] * 1.05,
            duties[1] * 1.05,
            duties[2],
            duties[3] * 0.97,
        ]);
        let mut flight =
            World::new(model, kind, start, PHYSICS_HZ).map_err(|error| format!("{error:?}"))?;
        for _ in 0..300 {
            flight.step();
        }
        ends.push(*flight.current());
    }
    let [rk4, rkmk4] = ends.as_slice() else {
        return Err("two runs".into());
    };
    let turned = rkmk4.body.angular_velocity.norm();
    assert!(turned > 0.1, "{turned}");
    let attitude = (rk4.body.attitude - rkmk4.body.attitude).norm();
    assert!(attitude < 1e-9, "{attitude}");
    let position = (rk4.body.position - rkmk4.body.position).norm();
    assert!(position < 1e-9, "{position}");
    Ok(())
}

#[test]
fn below_its_cutoff_the_pack_lets_go() -> Result<(), Failure> {
    let text = EXAMPLE.replace(
        "cutoff_voltage = { value = 3.3, unit = \"V\", source = \"illustrative\" }",
        "cutoff_voltage = { value = 4.5, unit = \"V\", source = \"illustrative\" }",
    );
    let airframe = airframe(&text)?;
    let plant = plant(&airframe, sea_level())?;
    let start = aloft(500.0);
    let mut world = World::new(OpenLoop::new(plant, [0.5; 4]), Rkmk4, start, PHYSICS_HZ)
        .map_err(|error| format!("{error:?}"))?;
    assert_eq!(world.model().cutoff(), None);
    world.step();
    let event = world.model().cutoff().ok_or("a cutoff")?;
    assert!((event.time_s - 0.001).abs() < 1e-15, "{event:?}");
    assert!(event.cell_voltage_v < 4.5, "{event:?}");
    let bus = world.model().plant().bus(world.current());
    assert!(
        bus.voltage_v.abs() < 1e-300 && bus.current_a.abs() < 1e-300,
        "{bus:?}"
    );
    Ok(())
}

#[test]
fn the_coordinates_split_and_join_as_their_parts_do() -> Result<(), Failure> {
    let (world, start) = hover()?;
    let plant = world.model().plant();
    let mut y = start;
    y.body.angular_velocity = Vec3::new(0.1, 0.2, 0.3);
    y.power.battery.rc_voltage_v = 0.01;
    assert_eq!(y.positions().body, y.body.positions());
    assert_eq!(y.positions().power, y.power.positions());
    assert_eq!(y.velocities().body, y.body.velocities());
    assert_eq!(y.velocities().power, y.power.velocities());
    assert_eq!(y.project().body, y.body.project());
    let u = PlantTangent {
        body: RigidBodyTangent {
            position: Vec3::new(1.0, 2.0, 3.0),
            velocity: Vec3::new(4.0, 5.0, 6.0),
            rotation: Vec3::new(0.1, 0.0, 0.0),
            angular_velocity: Vec3::new(7.0, 8.0, 9.0),
        },
        power: y.power,
        inflow: VehicleInflow::default(),
    };
    assert_eq!(u.positions().body, u.body.positions());
    assert_eq!(u.positions().power, u.power.positions());
    assert_eq!(u.velocities().body, u.body.velocities());
    assert_eq!(u.velocities().power, u.power.velocities());
    assert_eq!(u.project(), u);
    assert_eq!((u + u).body, u.body * 2.0);
    assert_eq!(plant.retract(&start, &PlantTangent::default()), start);
    let moved = plant.retract(&start, &u);
    assert_eq!(moved.body.velocity, start.body.velocity + u.body.velocity);
    assert_eq!(moved.power, start.power + u.power);
    Ok(())
}

#[test]
fn every_refusal_is_named() -> Result<(), Failure> {
    let example = airframe(EXAMPLE)?;
    let six: Result<VehiclePlant<6>, _> =
        VehiclePlant::from_airframe(&example, None, sea_level(), PHYSICS_HZ);
    assert_eq!(
        six.err(),
        Some(PlantError::RotorCount {
            expected: 6,
            found: 4
        })
    );
    let mut flat = example.clone();
    flat.battery = None;
    assert_eq!(plant(&flat, sea_level()).err(), Some(PlantError::NoBattery));
    let unpowered = airframe(&EXAMPLE.replace("motor = \"2212-920\"\n", ""))?;
    assert_eq!(
        plant(&unpowered, sea_level()).err(),
        Some(PlantError::NoMotor { index: 0 })
    );
    Ok(())
}

#[test]
fn every_refusal_reads_plainly() {
    let cases = [
        (
            PlantError::RotorCount {
                expected: 6,
                found: 4,
            },
            "the airframe has 4 rotors, but this vehicle is built for 6",
        ),
        (
            PlantError::NoMotor { index: 2 },
            "rotor 2 has no motor to turn it",
        ),
        (
            PlantError::NoBattery,
            "the airframe has no battery to power its motors",
        ),
    ];
    for (error, wanted) in cases {
        assert_eq!(error.to_string(), wanted);
    }
}
