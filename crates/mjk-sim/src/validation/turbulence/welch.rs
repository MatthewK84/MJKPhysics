//! Welch's estimate of a signal's spectral density, with a radix-2 Fourier transform.

use core::f64::consts::{PI, TAU};

/// The logarithm to base two of the samples in a segment.
const LOG_SEGMENT: u32 = 13;

/// The samples in a segment.
pub const SEGMENT: usize = 1 << LOG_SEGMENT;

/// Half the segment, the distance between the starts of neighboring segments.
const HOP: usize = SEGMENT / 2;

/// The variance of the mean over a band of lines, over that of as many independent estimates:
/// 35/18 because the Hann window spreads each frequency over neighboring lines, and 1/6 because
/// the segments overlap by half.
const REPETITION: f64 = 19.0 / 9.0;

/// A complex number: real and imaginary parts.
type Complex = [f64; 2];

/// `a · b`.
fn product([a, b]: Complex, [c, d]: Complex) -> Complex {
    [a * c - b * d, a * d + b * c]
}

/// `exp(i·angle)`.
fn turned(angle: f64) -> Complex {
    [libm::cos(angle), libm::sin(angle)]
}

/// The discrete Fourier transform of `values`, whose length is [`SEGMENT`], in place. It turns the way
/// `exp(i·angle)` does; a real signal's power is the same either way.
fn transform(values: &mut [Complex]) {
    for (index, reversed) in (0..SEGMENT).map(|i| (i, reversed(i))) {
        // Each pair changes places once: from its other end this swaps a value with itself.
        values.swap(index, index.max(reversed));
    }
    let mut half = 1_usize;
    for doubling in 0..LOG_SEGMENT {
        let angle = PI / libm::exp2(f64::from(doubling));
        let twiddles: Vec<Complex> = (0_u32..)
            .take(half)
            .map(|k| turned(angle * f64::from(k)))
            .collect();
        for block in values.chunks_exact_mut(2 * half) {
            let (low, high) = block.split_at_mut(half);
            for ((a, b), twiddle) in low.iter_mut().zip(high).zip(&twiddles) {
                let far = product(*b, *twiddle);
                *b = [a[0] - far[0], a[1] - far[1]];
                *a = [a[0] + far[0], a[1] + far[1]];
            }
        }
        half *= 2;
    }
}

/// `index` with its [`LOG_SEGMENT`] bits in the opposite order.
const fn reversed(index: usize) -> usize {
    index.reverse_bits() >> (usize::BITS - LOG_SEGMENT)
}

/// A one-sided spectral density over the angular frequency.
#[derive(Clone, Debug, PartialEq)]
pub struct Density {
    /// The distance between neighboring lines, rad/s.
    pub line_rad_s: f64,
    /// The density at each multiple of it, from zero, in units² per rad/s.
    pub lines: Vec<f64>,
    /// The segments averaged.
    pub segments: u32,
}

impl Density {
    /// The relative standard error of the mean of `lines` neighboring lines' ratios to the true
    /// density.
    #[must_use]
    pub fn standard_error(&self, lines: u32) -> f64 {
        libm::sqrt(REPETITION / (f64::from(self.segments) * f64::from(lines)))
    }
}

/// Welch's estimate of the density of `signal`, sampled every `dt_s`: the mean over segments of
/// [`SEGMENT`] samples that overlap by half, under a Hann window.
#[must_use]
pub fn welch(signal: &[f64], dt_s: f64) -> Density {
    let length = libm::exp2(f64::from(LOG_SEGMENT));
    let window: Vec<f64> = (0_u32..)
        .take(SEGMENT)
        .map(|k| 0.5 * (1.0 - libm::cos(TAU * f64::from(k) / length)))
        .collect();
    // The window's squares sum to three eighths of its length.
    let scale = dt_s / (PI * 0.375 * length);
    let mut lines = vec![0.0; HOP];
    let mut segments = 0_u32;
    for segment in signal.windows(SEGMENT).step_by(HOP) {
        let mut values: Vec<Complex> = segment
            .iter()
            .zip(&window)
            .map(|(value, weight)| [value * weight, 0.0])
            .collect();
        transform(&mut values);
        for (line, [re, im]) in lines.iter_mut().zip(&values) {
            *line += scale * (re * re + im * im);
        }
        segments += 1;
    }
    for line in &mut lines {
        *line /= f64::from(segments.max(1));
    }
    Density {
        line_rad_s: TAU / (length * dt_s),
        lines,
        segments,
    }
}
