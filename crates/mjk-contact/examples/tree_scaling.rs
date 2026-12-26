//! Times a search for what is near one body, in scenes from 250 to 16,000 bodies, against trying
//! them all. `cargo run --release -p mjk-contact --example tree_scaling`.

use std::hint::black_box;
use std::time::Instant;

use mjk_contact::{Bounds, FixedTree, MovingTree};
use mjk_math::{Vec3, Xoshiro256StarStar};

/// `count` boxes 0.6 m wide at random, one to a cubic meter.
fn spread(count: u32) -> Vec<Bounds> {
    let mut random = Xoshiro256StarStar::named(56, "example/spread");
    let side_m = libm::cbrt(f64::from(count));
    let mut coordinate = || random.next_f64() * side_m;
    let mut cube = || {
        let low_m = Vec3::new(coordinate(), coordinate(), coordinate());
        Bounds {
            low_m,
            high_m: low_m + Vec3::new(0.6, 0.6, 0.6),
        }
    };
    (0..count).map(|_| cube()).collect()
}

/// The mean time of `search` over `bodies`, ns.
fn time_ns(bodies: &[Bounds], mut search: impl FnMut(&Bounds) -> usize) -> f64 {
    let start = Instant::now();
    let found: usize = bodies.iter().map(&mut search).sum();
    black_box(found);
    let count = u32::try_from(bodies.len()).unwrap_or(u32::MAX);
    start.elapsed().as_secs_f64() * 1e9 / f64::from(count)
}

fn main() {
    println!("| Bodies | Moving tree, ns | Fixed tree, ns | Trying all, ns |");
    println!("|---|---|---|---|");
    for count in [250, 1_000, 4_000, 16_000] {
        let bodies = spread(count);
        let mut moving = MovingTree::new(0.0);
        for (bounds, number) in bodies.iter().zip(0_u32..) {
            moving.insert(*bounds, number);
        }
        let fixed = FixedTree::new(bodies.iter().copied().zip(0_u32..).collect());
        let times = [
            time_ns(&bodies, |own| moving.near(own, |_| {})),
            time_ns(&bodies, |own| fixed.near(own, |_| {})),
            time_ns(&bodies, |own| {
                bodies.iter().filter(|other| other.overlaps(own)).count()
            }),
        ];
        let [moving_ns, fixed_ns, all_ns] = times;
        println!("| {count} | {moving_ns:.0} | {fixed_ns:.0} | {all_ns:.0} |");
    }
}
