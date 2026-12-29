//! Sampling the sensors allocates nothing (#72): 10⁴ steps under a counting global allocator.
//!
//! This test runs without the test harness (`harness = false`), so no other thread allocates
//! while it measures; `main` panics through an assertion on any allocation.

use mjk_alloc_counter::{CountingAllocator, allocations};
use mjk_math::Vec3;
use mjk_sensors::inertial::{Imu, ImuData, Motion, TriadData};
use mjk_sensors::noise::NoiseData;

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const SAMPLES: u32 = 10_000;

const DATA: TriadData = TriadData {
    noise: NoiseData {
        random_walk: 1e-3,
        bias_instability: 1e-3,
        rate_random_walk: 1e-4,
    },
    turn_on_bias: 0.1,
    scale_error: 0.01,
    misalignment_rad: 0.01,
    range: 100.0,
    resolution: 1e-3,
    bandwidth_hz: 100.0,
};

fn main() {
    let made = Imu::new(
        &ImuData {
            accelerometer: DATA,
            gyro: DATA,
            offset_m: Vec3::new(0.01, 0.0, 0.0),
        },
        1000,
        72,
    );
    assert!(made.is_ok(), "{made:?}");
    let Ok(mut imu) = made else { return };
    let before = allocations();
    let mut total = 0.0;
    for _ in 0..SAMPLES {
        imu.step(&Motion::default());
        total += imu.reading().accelerometer.value.x;
    }
    let during = allocations() - before;
    assert_eq!(during, 0, "{SAMPLES} samples allocated {during} times");
    assert!(total.is_finite(), "{total}");
    println!("sensor_allocations: {SAMPLES} samples with no allocation");
}
