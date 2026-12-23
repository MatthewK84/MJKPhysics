//! `Sim::step` allocates nothing (#32): steps of 1 to 16 ticks, then one into the scenario's end,
//! under a counting global allocator.
//!
//! This test runs without the test harness (`harness = false`), so no other thread allocates
//! while it measures; `main` panics through an assertion on any allocation.

use mjk_alloc_counter::{CountingAllocator, allocations};
use mjk_wasm::Sim;

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const SCENARIO: &str = include_str!("../../../scenarios/hover.toml");
const AIRFRAME: &str = include_str!("../../../airframes/example-quadrotor.toml");

fn main() {
    let sim = Sim::new(SCENARIO, AIRFRAME);
    assert!(sim.is_ok(), "the hover scenario loads");
    let Ok(mut sim) = sim else { return };
    let address = sim.snapshot_ptr();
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
    println!("step_allocations: 30000 ticks with no allocation");
}
