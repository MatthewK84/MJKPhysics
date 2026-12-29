//! The filter ahead of a sensor's sampling, Eq. (IMU-10): a second-order Butterworth low-pass.

use core::f64::consts::{PI, SQRT_2};

use mjk_math::{StateHash, StateHasher};

/// A low-pass filter that starts at rest at its first input.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LowPass {
    /// What the present input is weighted by: b₀, with b₁ = 2b₀ and b₂ = b₀.
    input: f64,
    /// What the last two outputs are weighted by: a₁ and a₂.
    output: [f64; 2],
    /// What the next two steps already have to add; none before the first input.
    waiting: Option<[f64; 2]>,
}

impl LowPass {
    /// Passes what is slower than `bandwidth_hz`, at `rate_hz` samples a second. The bandwidth
    /// must be between zero and half the rate.
    pub fn new(bandwidth_hz: f64, rate_hz: f64) -> Self {
        debug_assert!(bandwidth_hz > 0.0 && 2.0 * bandwidth_hz < rate_hz);
        let w = libm::tan(PI * bandwidth_hz / rate_hz);
        let scale = 1.0 / (1.0 + SQRT_2 * w + w * w);
        Self {
            input: w * w * scale,
            output: [
                2.0 * (w * w - 1.0) * scale,
                (1.0 - SQRT_2 * w + w * w) * scale,
            ],
            waiting: None,
        }
    }

    /// The output for the next input.
    pub fn step(&mut self, input: f64) -> f64 {
        let (b, [a1, a2]) = (self.input, self.output);
        // At rest at the first input, the output equals it.
        let rest = [input * (1.0 - b), input * (b - a2)];
        let [first, second] = self.waiting.unwrap_or(rest);
        let output = b * input + first;
        self.waiting = Some([
            2.0 * b * input - a1 * output + second,
            b * input - a2 * output,
        ]);
        output
    }
}

impl StateHash for LowPass {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.waiting.unwrap_or_default().hash_state(hasher);
    }
}
