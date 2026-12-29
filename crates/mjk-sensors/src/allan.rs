//! The Allan variance of a record, Eq. (IMU-9): how much the means of neighboring stretches of it
//! differ, for stretches of any length. It tells the noises of a sensor apart.

/// A record of evenly spaced samples, added up so that the mean of any stretch is one difference.
#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    /// The sum of the samples before each one, and of all.
    sums: Vec<f64>,
    dt_s: f64,
}

impl Record {
    /// The record of `samples`, taken every `dt_s`.
    #[must_use]
    pub fn new(samples: impl IntoIterator<Item = f64>, dt_s: f64) -> Self {
        let mut sums = vec![0.0];
        let mut total = 0.0;
        for sample in samples {
            total += sample;
            sums.push(total);
        }
        Self { sums, dt_s }
    }

    /// The time over which `averaged` samples are averaged, s.
    #[must_use]
    pub fn averaging_s(&self, averaged: u32) -> f64 {
        f64::from(averaged) * self.dt_s
    }

    /// The Allan variance of means over `averaged` samples, from every pair of neighboring
    /// stretches, also those that overlap; none if the record is too short for one.
    #[must_use]
    pub fn variance(&self, averaged: u32) -> Option<f64> {
        let length = usize::try_from(averaged)
            .ok()
            .filter(|&length| length > 0)?;
        let middle = self.sums.get(length..)?;
        let last = self.sums.get(length.checked_mul(2)?..)?;
        let (mut total, mut pairs) = (0.0, 0.0);
        for ((start, half), end) in self.sums.iter().zip(middle).zip(last) {
            let difference = end - 2.0 * half + start;
            total += difference * difference;
            pairs += 1.0;
        }
        let size = f64::from(averaged);
        (pairs > 0.0).then(|| total / (2.0 * size * size * pairs))
    }
}
