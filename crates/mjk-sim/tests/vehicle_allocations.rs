//! A multirotor's loads on its body allocate nothing (#24), nor do its allocator's commands
//! (#25): 100 loads of the example quadrotor at each rotor tier, near the ground, moving and
//! turning, 1000 commands, many of them saturated, and 100 steps of the whole vehicle with its
//! rotors' induced flow as a state (#109), and 1000 ticks of a scenario stepped as a session
//! (#32), and 3000 of one that lands (#57), and 1000 with sensors running (#72), and 7000 of one that crashes (#60), and 1000 steps of a fixed-wing aircraft (#46), under a counting global allocator.
//!
//! This test runs without the test harness (`harness = false`), so no other thread allocates
//! while it measures; `main` panics through an assertion on any allocation.

use mjk_aero::propulsion::PowerState;
use mjk_aero::rotor::RotorTier;
use mjk_alloc_counter::{CountingAllocator, allocations};
use mjk_control::allocation::Wrench;
use mjk_control::fixed_wing::{WingPilot, WingPilotCommand};
use mjk_control::multirotor::Sticks;
use mjk_control::multirotor::{Mode, Setpoint};
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState, Rkmk4, World};
use mjk_math::{EulerAngles, Rotation, Vec3};
use mjk_sim::allocator::Allocator;
use mjk_sim::analysis::{TrimTarget, design, trim};
use mjk_sim::config::{
    InflowKind, RotorChoice, hover_calibration, load_airframe, load_scenario, sea_level,
};
use mjk_sim::flight::fixed_wing::{
    ControlInputs, FixedWingPlant, FixedWingState, OpenLoopWing, PropulsorChoice, Servos,
    WingFlight, WingMode,
};
use mjk_sim::flight::vehicle::Flight;
use mjk_sim::scenario::Session;
use mjk_sim::vehicle::Multirotor;

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");

const SQUARE: &str = include_str!("../../../scenarios/square.toml");

const SLUNG: &str = include_str!("../../../scenarios/x500-slung-load.toml");
const CRASH: &str = include_str!("../../../scenarios/x500-crash.toml");
const LANDING: &str = include_str!("../../../scenarios/x500-landing.toml");

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");

const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");

const LOADS: u32 = 100;

fn main() {
    let loaded = load_airframe("example-quadrotor.toml", EXAMPLE);
    assert!(loaded.is_ok(), "the example airframe loads");
    let Ok(loaded) = loaded else { return };
    let airframe = loaded.airframe;
    let calibration = airframe
        .rotors
        .first()
        .and_then(|rotor| hover_calibration(&airframe, rotor).ok().flatten());
    assert!(calibration.is_some(), "the example calibrates");
    let speed = calibration.map_or(0.0, |calibration| calibration.speed_rad_s);
    let speeds = [speed, 1.05 * speed, 0.95 * speed, speed];
    let air = sea_level();
    for tier in RotorTier::ALL {
        let vehicle = Multirotor::from_airframe(&airframe, Some(tier));
        assert!(vehicle.is_ok(), "{tier:?}");
        let Ok(vehicle) = vehicle else { return };
        let before = allocations();
        for step in 0..LOADS {
            let t = f64::from(step) * 0.01;
            let state = RigidBodyState {
                position_m: Vec3::new(0.0, 0.0, -0.1 - t),
                velocity_m_s: Vec3::new(3.0, 1.0, -0.5),
                q_wb: Rotation::from_euler(EulerAngles {
                    yaw_rad: t,
                    pitch_rad: -0.1,
                    roll_rad: 0.05,
                }),
                omega_rad_s: Vec3::new(0.2, -0.1, 0.3),
            };
            let loads = vehicle.loads(&state, &speeds, &air);
            assert!(loads.is_ok(), "{tier:?}: {loads:?}");
        }
        let during = allocations() - before;
        assert_eq!(
            during, 0,
            "{LOADS} loads at {tier:?} allocated {during} times"
        );
    }
    println!("vehicle_allocations: {LOADS} loads at each tier with no allocation");
    commands(&airframe);
    lagged_steps(&airframe);
    session_steps(&airframe);
    wing_steps();
    landing_steps();
    sensed_steps();
    slung_steps();
    crashing_steps();
    controlled_wing_steps();
}

/// 1000 steps of the Skywalker X8, its servos moving.
fn wing_steps() {
    let loaded = load_airframe("skywalker-x8.toml", X8);
    assert!(loaded.is_ok(), "the X8 loads");
    let Ok(loaded) = loaded else { return };
    let choice = PropulsorChoice::default();
    let plant = FixedWingPlant::from_airframe(&loaded.airframe, choice, sea_level(), 1000);
    assert!(plant.is_ok(), "{plant:?}");
    let Ok(plant) = plant else { return };
    let mut body = RigidBodyState::at_rest(Vec3::new(0.0, 0.0, -100.0), Rotation::identity());
    body.velocity_m_s = Vec3::new(20.0, 0.0, 1.0);
    let start = FixedWingState {
        body: RigidBodyCoordinates::from(body),
        power: PowerState::default(),
        servos: Servos::default(),
    };
    let controls = ControlInputs {
        throttle: 0.5,
        ..ControlInputs::default()
    };
    let world = World::new(OpenLoopWing::new(plant, controls), Rkmk4, start, 1000);
    assert!(world.is_ok(), "the rate is usable");
    let Ok(mut world) = world else { return };
    let before = allocations();
    for _ in 0..1000 {
        world.step();
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "1000 fixed-wing steps allocated {during} times");
    println!("vehicle_allocations: 1000 fixed-wing steps with no allocation");
}

/// 1000 steps of the Skywalker X8 under its controller, rolling into a turn.
fn controlled_wing_steps() {
    let loaded = load_airframe("skywalker-x8.toml", X8);
    assert!(loaded.is_ok(), "the X8 loads");
    let Ok(loaded) = loaded else { return };
    let choice = PropulsorChoice::default();
    let plant = FixedWingPlant::from_airframe(&loaded.airframe, choice, sea_level(), 1000);
    assert!(plant.is_ok(), "{plant:?}");
    let Ok(plant) = plant else { return };
    let target = TrimTarget {
        airspeed_m_s: 18.0,
        climb_rad: 0.0,
        turn_radius_m: None,
    };
    let found = trim(&plant, target).and_then(|start| Ok((start, design(&plant, 18.0)?)));
    assert!(found.is_ok(), "the X8 flies level");
    let Ok((start, gains)) = found else { return };
    let right = WingPilotCommand::FlyByWire(Sticks {
        roll: 1.0,
        ..Sticks::default()
    });
    let mode = WingMode::Pilot(WingPilot::new(right));
    let model = WingFlight::new(plant, gains, mode, 1000);
    assert!(model.is_ok(), "the rate divides");
    let Ok(model) = model else { return };
    let world = World::new(model, Rkmk4, start.state, 1000);
    assert!(world.is_ok(), "the rate is usable");
    let Ok(mut world) = world else { return };
    let before = allocations();
    for _ in 0..1000 {
        world.step();
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "1000 controlled steps allocated {during} times");
    println!("vehicle_allocations: 1000 controlled fixed-wing steps with no allocation");
}

/// 1000 ticks of the square scenario, one at a time, each with its snapshot and fingerprint (#32).
fn session_steps(airframe: &mjk_sim::config::Airframe) {
    let scenario = load_scenario("square.toml", SQUARE);
    assert!(scenario.is_ok(), "{scenario:?}");
    let Ok(scenario) = scenario else { return };
    let session = Session::new(&scenario, airframe);
    assert!(session.is_ok(), "the square can be flown");
    let Ok(mut session) = session else { return };
    let mut hash = session.state_hash();
    let before = allocations();
    for _ in 0..1000 {
        assert!(session.step(1).is_ok(), "the square flies");
        assert!(session.snapshot().iter().all(|value| value.is_finite()));
        hash ^= session.state_hash();
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "1000 session ticks allocated {during} times");
    assert_eq!(session.tick(), 1000, "hashes {hash:016x}");
    println!("vehicle_allocations: 1000 session ticks with no allocation");
}

/// 3000 ticks of the X500 as it comes down onto the ground and stands there (#57).
fn landing_steps() {
    let scenario = load_scenario("landing.toml", LANDING);
    let airframe = load_airframe("holybro-x500-v2.toml", X500);
    assert!(scenario.is_ok() && airframe.is_ok(), "the files load");
    let (Ok(scenario), Ok(loaded)) = (scenario, airframe) else {
        return;
    };
    let session = Session::new(&scenario, &loaded.airframe);
    assert!(session.is_ok(), "the landing can be flown");
    let Ok(mut session) = session else { return };
    assert!(session.step(6000).is_ok(), "the climb flies");
    let before = allocations();
    for _ in 0..3000 {
        assert!(session.step(1).is_ok(), "the landing flies");
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "3000 ticks of landing allocated {during} times");
    let flown = session.flown();
    let rows = flown.contacts.map_or(0, |contacts| contacts.rows());
    assert!(rows > 500, "{rows} steps on the ground");
    println!("vehicle_allocations: 3000 ticks of landing with no allocation");
}

/// 1000 ticks of the X500 with its sensors running, and their readings (#72).
fn sensed_steps() {
    let text = LANDING.replacen("airframe =", "sensors = true\nairframe =", 1);
    let scenario = load_scenario("landing.toml", &text);
    let airframe = load_airframe("holybro-x500-v2.toml", X500);
    assert!(scenario.is_ok() && airframe.is_ok(), "the files load");
    let (Ok(scenario), Ok(loaded)) = (scenario, airframe) else {
        return;
    };
    let session = Session::new(&scenario, &loaded.airframe);
    assert!(session.is_ok(), "the landing can be flown");
    let Ok(mut session) = session else { return };
    let before = allocations();
    for _ in 0..1000 {
        assert!(session.step(1).is_ok(), "the landing flies");
        assert!(session.readings().is_some(), "the sensors run");
    }
    let during = allocations() - before;
    assert_eq!(
        during, 0,
        "1000 ticks with sensors allocated {during} times"
    );
    println!("vehicle_allocations: 1000 ticks with sensors with no allocation");
}

/// 7000 ticks of the X500 from just before it hits a post until what is left of it lies still (#60).
fn crashing_steps() {
    let scenario = load_scenario("crash.toml", CRASH);
    let airframe = load_airframe("holybro-x500-v2.toml", X500);
    assert!(scenario.is_ok() && airframe.is_ok(), "the files load");
    let (Ok(scenario), Ok(loaded)) = (scenario, airframe) else {
        return;
    };
    let session = Session::new(&scenario, &loaded.airframe);
    assert!(session.is_ok(), "the crash can be flown");
    let Ok(mut session) = session else { return };
    assert!(session.step(5000).is_ok(), "the way there flies");
    let before = allocations();
    for _ in 0..7000 {
        assert!(session.step(1).is_ok(), "the crash flies");
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "7000 ticks of crashing allocated {during} times");
    assert!(session.flown().crashes.len() > 5, "it crashed");
    println!("vehicle_allocations: 7000 ticks of crashing with no allocation");
}

/// 3000 ticks of the X500 as it carries a load on a rope (#59).
fn slung_steps() {
    let scenario = load_scenario("slung.toml", SLUNG);
    let airframe = load_airframe("holybro-x500-v2.toml", X500);
    assert!(scenario.is_ok() && airframe.is_ok(), "the files load");
    let (Ok(scenario), Ok(loaded)) = (scenario, airframe) else {
        return;
    };
    let session = Session::new(&scenario, &loaded.airframe);
    assert!(session.is_ok(), "the load can be flown");
    let Ok(mut session) = session else { return };
    let before = allocations();
    for _ in 0..3000 {
        assert!(session.step(1).is_ok(), "the load flies");
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "3000 ticks with a load allocated {during} times");
    let flown = session.flown();
    assert_eq!(flown.load.map_or(0, |load| load.rows()), 301);
    println!("vehicle_allocations: 3000 ticks with a load with no allocation");
}

/// 100 steps of the controlled vehicle with its rotors' induced flow as a state (#109).
fn lagged_steps(airframe: &mjk_sim::config::Airframe) {
    let at = Vec3::new(0.0, 0.0, -10.0);
    let climb = Mode::Hold(Setpoint::Position {
        position_m: at + Vec3::new(2.0, 0.0, -1.0),
        yaw_rad: 0.0,
    });
    let choice = RotorChoice {
        tier: Some(RotorTier::BemtOblique),
        inflow: Some(InflowKind::Dynamic),
    };
    let flight = Flight::<4>::from_airframe(airframe, choice, sea_level(), 1000, climb);
    assert!(flight.is_ok(), "{flight:?}");
    let Ok(mut flight) = flight else { return };
    let start = flight.hover_at(at);
    assert!(start.is_ok(), "{start:?}");
    let Ok(start) = start else { return };
    let world = World::new(flight, Rkmk4, start, 1000);
    assert!(world.is_ok(), "the rate is usable");
    let Ok(mut world) = world else { return };
    let before = allocations();
    for _ in 0..LOADS {
        world.step();
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "{LOADS} lagged steps allocated {during} times");
    assert_ne!(world.current().inflow, start.inflow, "the flow moved");
    println!("vehicle_allocations: {LOADS} lagged steps with no allocation");
}

const COMMANDS: u32 = 1000;

/// 1000 allocations and their commands, from hover to well past saturation.
fn commands(airframe: &mjk_sim::config::Airframe) {
    let allocator = Allocator::from_airframe(airframe);
    assert!(allocator.is_ok(), "{allocator:?}");
    let Ok(allocator) = allocator else { return };
    let before = allocations();
    for step in 0..COMMANDS {
        let t = f64::from(step) * 1e-3;
        let request = Wrench {
            thrust_n: 5.0 + 40.0 * t,
            moment_b: Vec3::new(2.0 * t, -t, 0.5 * t),
        };
        let commands = allocator.commands(request, 11.1 - t);
        assert!(commands.is_ok(), "{commands:?}");
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "{COMMANDS} commands allocated {during} times");
    println!("vehicle_allocations: {COMMANDS} commands with no allocation");
}
