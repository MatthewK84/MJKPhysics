//! The noise of an inertial sensor (#72): each part against a second simulation of its
//! definition and against its variance, the whole against the Allan variance of its processes,
//! and the estimator on records worked by hand.

use core::f64::consts::{LN_2, LN_10, PI};

use mjk_math::{Xoshiro256StarStar, state_hash};
use mjk_sensors::SensorError;
use mjk_sensors::allan::Record;
use mjk_sensors::noise::{Noise, NoiseData, allan_shares};

const NONE: NoiseData = NoiseData {
    random_walk: 0.0,
    bias_instability: 0.0,
    rate_random_walk: 0.0,
};

/// The memories of the bias instability's processes, s.
const MEMORIES_S: [f64; 6] = [0.1, 1.0, 10.0, 100.0, 1e3, 1e4];

fn noise(data: NoiseData, dt_s: f64, seed: u64) -> Result<Noise, SensorError> {
    Noise::new(&data, dt_s, Xoshiro256StarStar::named(seed, "test"))
}

#[test]
fn the_noise_is_the_sum_of_its_definitions() {
    let data = NoiseData {
        random_walk: 0.03,
        bias_instability: 0.02,
        rate_random_walk: 0.005,
    };
    let dt_s = 0.04;
    let mut subject = noise(data, dt_s, 3).expect("valid data");
    let mut draws = Xoshiro256StarStar::named(3, "test");
    let sigma = 0.02 * (LN_10 / PI).sqrt();
    let mut slow = MEMORIES_S.map(|_| sigma * draws.next_gaussian());
    let mut walk = 0.0;
    assert!((subject.drift() - slow.iter().sum::<f64>()).abs() < 1e-15);
    for _ in 0..500 {
        // The white noise's variance is N²/Δt and the walk's grows by K²Δt.
        let white = 0.03 / 0.2 * draws.next_gaussian();
        for (value, memory_s) in slow.iter_mut().zip(MEMORIES_S) {
            let kept = libm::exp(-dt_s / memory_s);
            let added = (-sigma * sigma * libm::expm1(-2.0 * dt_s / memory_s)).sqrt();
            *value = kept * *value + added * draws.next_gaussian();
        }
        walk += 0.005 * 0.2 * draws.next_gaussian();
        let drift = walk + slow.iter().sum::<f64>();
        let sample = subject.step();
        assert!((subject.drift() - drift).abs() < 1e-14);
        assert!((sample - white - drift).abs() < 1e-14);
    }
}

#[test]
fn the_bias_instability_is_as_strong_at_the_start_as_later() {
    let data = NoiseData {
        bias_instability: 2.0,
        ..NONE
    };
    let expected = 6.0 * 4.0 * LN_10 / PI;
    let (mut first, mut later) = (0.0, 0.0);
    let seeds = 20_000;
    for seed in 0..seeds {
        let mut subject = noise(data, 0.5, seed).expect("valid data");
        first += subject.drift() * subject.drift();
        for _ in 0..40 {
            subject.step();
        }
        later += subject.drift() * subject.drift();
    }
    for sum in [first, later] {
        let ratio = sum / f64::from(u32::try_from(seeds).expect("small")) / expected;
        // Four standard errors of a variance from 20 000 samples.
        assert!((ratio - 1.0).abs() < 0.04, "{ratio}");
    }
}

/// The Allan variance of a process of variance 1 that remembers for `memory_s`, Eq. (IMU-12).
fn process_variance(memory_s: f64, averaging_s: f64) -> f64 {
    let x = averaging_s / memory_s;
    2.0 / x * (1.0 - (3.0 - 4.0 * libm::exp(-x) + libm::exp(-2.0 * x)) / (2.0 * x))
}

#[test]
fn the_processes_add_up_to_a_level_allan_deviation() {
    let [_, level, _] = allan_shares(1.0);
    for step in 0..=100 {
        let averaging_s = libm::pow(3000.0, f64::from(step) / 100.0);
        let sum: f64 = MEMORIES_S
            .iter()
            .map(|memory_s| LN_10 / PI * process_variance(*memory_s, averaging_s))
            .sum();
        let ratio = (sum / level).sqrt();
        assert!((ratio - 1.0).abs() < 0.03, "{averaging_s} s: {ratio}");
    }
}

#[test]
fn the_curve_adds_the_three_noises() {
    let [n, b, k] = allan_shares(4.0);
    assert!((n - 0.25).abs() < 1e-15);
    assert!((b - 2.0 * LN_2 / PI).abs() < 1e-15);
    assert!((b.sqrt() - 0.664).abs() < 1e-3);
    assert!((k - 4.0 / 3.0).abs() < 1e-15);
    let data = NoiseData {
        random_walk: 2.0,
        bias_instability: 3.0,
        rate_random_walk: 5.0,
    };
    let expected = (4.0 * n + 9.0 * b + 25.0 * k).sqrt();
    assert!((data.allan_deviation(4.0) - expected).abs() < 1e-14);
}

#[test]
fn bad_noise_is_refused_by_name() {
    let one = |random_walk, bias_instability, rate_random_walk| NoiseData {
        random_walk,
        bias_instability,
        rate_random_walk,
    };
    let cases = [
        (one(-1.0, 0.0, 0.0), 0.1, "random walk"),
        (one(0.0, f64::NAN, 0.0), 0.1, "bias instability"),
        (one(0.0, 0.0, f64::INFINITY), 0.1, "rate random walk"),
        (NONE, 0.0, "time between samples"),
        (NONE, f64::INFINITY, "time between samples"),
    ];
    for (data, dt_s, name) in cases {
        let error = Noise::new(&data, dt_s, Xoshiro256StarStar::named(1, "test"))
            .expect_err("must be refused");
        assert_eq!(error.name, name);
    }
    let error =
        Noise::new(&NONE, -2.0, Xoshiro256StarStar::named(1, "test")).expect_err("must be refused");
    assert_eq!(
        error.to_string(),
        "a time between samples of -2 is not usable: it must be positive"
    );
}

#[test]
fn the_state_hash_covers_the_stream_and_what_drifts() {
    let bias = NoiseData {
        bias_instability: 1.0,
        ..NONE
    };
    let walk = NoiseData {
        rate_random_walk: 1.0,
        ..NONE
    };
    let first = noise(bias, 0.1, 1).expect("valid data");
    let mut second = first.clone();
    assert_eq!(state_hash(&first), state_hash(&second));
    second.step();
    assert_ne!(state_hash(&first), state_hash(&second));
    // After the same draws, two sensors differ only in what has drifted.
    let hashes = [bias, walk, NONE].map(|data| {
        let mut subject = noise(data, 0.1, 1).expect("valid data");
        subject.step();
        state_hash(&subject)
    });
    let [with_bias, with_walk, with_none] = hashes;
    assert_ne!(with_bias, with_none);
    assert_ne!(with_walk, with_none);
}

#[test]
fn the_allan_variance_of_records_worked_by_hand() {
    // Neighbors differ by 1, 2 and 4: half the mean of 1, 4 and 16.
    let record = Record::new([0.0, 1.0, 3.0, 7.0], 0.5);
    assert_eq!(record.variance(1), Some(3.5));
    // The means of the two halves are 0.5 and 5.
    assert_eq!(record.variance(2), Some(0.5 * 4.5 * 4.5));
    assert_eq!(record.variance(3), None);
    assert_eq!(record.variance(4), None);
    assert_eq!(record.variance(5), None);
    assert_eq!(record.variance(0), None);
    // The second stretch would start just past the last sample.
    assert_eq!(Record::new([1.0, 2.0, 3.0], 1.0).variance(2), None);
    assert!((record.averaging_s(3) - 1.5).abs() < 1e-15);
    assert_eq!(Record::new([], 1.0).variance(1), None);
}

#[test]
fn overlapping_stretches_all_count() {
    // Means over two of 0, 0, 1, 0, 0: 0, ½, ½, 0. Two pairs, each ½ apart.
    let record = Record::new([0.0, 0.0, 1.0, 0.0, 0.0], 1.0);
    assert_eq!(record.variance(2), Some(0.125));
}
