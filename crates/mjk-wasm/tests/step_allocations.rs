//! `Sim::step` allocates nothing (#32): steps of 1 to 16 ticks, then one into the scenario's end,
//! under a counting global allocator. Nor does it, or a command after the first, with a pilot (#39), nor on a
//! fixed-wing aircraft's route (#52), nor on uneven ground (#62).
//!
//! This test runs without the test harness (`harness = false`), so no other thread allocates
//! while it measures; `main` panics through an assertion on any allocation.

use mjk_alloc_counter::{CountingAllocator, allocations};
use mjk_wasm::Sim;

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const SCENARIO: &str = include_str!("../../../scenarios/hover.toml");
const ROUTE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const AIRFRAME: &str = include_str!("../../../airframes/example-quadrotor.toml");

fn main() {
    let sim = Sim::new(SCENARIO, AIRFRAME, None, None, None);
    assert!(sim.is_ok(), "the hover scenario loads");
    let Ok(mut sim) = sim else { return };
    let address = sim.snapshot_ptr();
    let telemetry = sim.telemetry_ptr();
    let before = allocations();
    for ticks in 1..=16 {
        assert_eq!(sim.step(ticks).ok(), Some(ticks));
    }
    let rest = sim.step(u32::MAX);
    let during = allocations() - before;
    assert_eq!(during, 0, "stepping allocated {during} times");
    assert_eq!(rest.ok(), Some(30_000 - 136), "the hover lasts 30 s");
    assert!(sim.finished());
    assert_eq!(sim.snapshot_ptr(), address, "the snapshot stays put");
    assert_eq!(sim.telemetry_ptr(), telemetry, "the telemetry stays put");
    println!("step_allocations: 30000 ticks with no allocation");
    piloted_steps();
    route_steps();
    terrain_steps();
}

/// 5 s in which a vehicle comes down on uneven ground and stands there.
fn terrain_steps() {
    let hill = "[ground]\nfriction = 0.8\n[ground.terrain]\nsouthwest_m = [-15.0, -15.0]\n\
                spacing_m = 10.0\nheights_m = [[0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.1, 0.0], \
                [0.0, 0.2, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0]]\n";
    let scenario = format!(
        "schema_version = 1\nkind = \"scenario\"\nname = \"hill\"\nairframe = \"x500.toml\"\n\
         rotor_model = \"coefficients\"\nduration_s = 5.0\nstart_m = [0.0, 0.0, -1.0]\n\
         cruise_m_s = 1.0\n{hill}[[mission]]\nland = {{}}\n"
    );
    let sim = Sim::new(&scenario, X500, None, None, None);
    assert!(sim.is_ok(), "the hill loads");
    let Ok(mut sim) = sim else { return };
    let before = allocations();
    for _ in 0..500 {
        assert_eq!(sim.step(10).ok(), Some(10));
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "standing on a hill allocated {during} times");
    println!("step_allocations: 5000 ticks over uneven ground with no allocation");
}

/// 60 s of a fixed-wing aircraft's route, a turn included.
fn route_steps() {
    let sim = Sim::new(ROUTE, X8, None, None, None);
    assert!(sim.is_ok(), "the route loads");
    let Ok(mut sim) = sim else { return };
    let before = allocations();
    for _ in 0..3750 {
        assert_eq!(sim.step(16).ok(), Some(16));
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "flying a route allocated {during} times");
    println!("step_allocations: 60000 ticks of a route with no allocation");
}

/// 6 s with a new command before every step, once the first has made room for them all.
fn piloted_steps() {
    let sim = Sim::new(SCENARIO, AIRFRAME, None, None, None);
    assert!(sim.is_ok(), "the hover scenario loads");
    let Ok(mut sim) = sim else { return };
    assert!(sim.command("position", 0.0, 0.0, 0.0, 1.0).is_ok());
    let before = allocations();
    for step in 0..750_u32 {
        let roll = 0.2 * f64::from(step % 5);
        let mode = if step % 200 < 100 {
            "position"
        } else {
            "altitude"
        };
        assert!(sim.command(mode, roll, -0.1, 0.1, 0.5).is_ok());
        assert_eq!(sim.step(8).ok(), Some(8));
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "piloted stepping allocated {during} times");
    println!("step_allocations: 6000 piloted ticks with no allocation");
}
