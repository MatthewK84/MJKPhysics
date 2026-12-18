//! Sampling a planned trajectory allocates nothing (#28), nor does a follow mode's setpoint:
//! 10⁴ samples across a mission with every kind of primitive, before its start and after its
//! end, and 10⁴ setpoints, under a counting global allocator. Planning allocates, before the
//! flight.
//!
//! This test runs without the test harness (`harness = false`), so no other thread allocates
//! while it measures; `main` panics through an assertion on any allocation.

use mjk_alloc_counter::{CountingAllocator, allocations};
use mjk_control::multirotor::{Mode, Primitive, Setpoint, Trajectory};
use mjk_math::Vec3;

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const SAMPLES: u32 = 10_000;

fn main() {
    let mission = [
        Primitive::Takeoff { altitude_m: 10.0 },
        Primitive::Waypoint {
            position_m: Vec3::new(10.0, 0.0, -10.0),
            yaw_rad: Some(1.0),
            stop: false,
        },
        Primitive::Hold { duration_s: 2.0 },
        Primitive::Orbit {
            center_m: Vec3::new(0.0, 0.0, -10.0),
            radius_m: 10.0,
            turns: 1.5,
        },
        Primitive::Land,
    ];
    let planned = Trajectory::plan(Vec3::new(0.0, 0.0, 0.0), 0.0, &mission, 2.0);
    assert!(planned.is_ok(), "{planned:?}");
    let Ok(trajectory) = planned else { return };
    let span = trajectory.duration_s() + 2.0;
    let before = allocations();
    let mut north = 0.0;
    for step in 0..SAMPLES {
        let time = -1.0 + span * f64::from(step) / f64::from(SAMPLES);
        north += trajectory.sample(time).position_m.x;
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "{SAMPLES} samples allocated {during} times");
    assert!(north.is_finite(), "{north}");
    println!("trajectory_allocations: {SAMPLES} samples with no allocation");
    follow(trajectory, span);
}

/// 10⁴ setpoints of a follow mode.
fn follow(trajectory: Trajectory, span: f64) {
    let mut mode = Mode::Follow {
        trajectory,
        start_s: 1.0,
    };
    let before = allocations();
    let mut tracked = 0_u32;
    for step in 0..SAMPLES {
        let time = span * f64::from(step) / f64::from(SAMPLES);
        if matches!(mode.setpoint(Vec3::zero(), time), Setpoint::Track(_)) {
            tracked += 1;
        }
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "{SAMPLES} setpoints allocated {during} times");
    assert_eq!(tracked, SAMPLES);
    println!("trajectory_allocations: {SAMPLES} follow setpoints with no allocation");
}
