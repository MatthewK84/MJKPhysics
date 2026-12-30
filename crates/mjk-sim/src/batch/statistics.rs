//! What a batch says about its runs: percentiles, and how sure a share of passes is.

/// The percentiles given of each quantity, in percent.
pub const PERCENTILES: [f64; 5] = [0.0, 5.0, 50.0, 95.0, 100.0];

/// The two-sided 95 % point of the standard normal distribution.
const SURE: f64 = 1.959_963_984_540_054;

/// The [`PERCENTILES`] of `values`, Eq. (MC-3), or `None` if there are none or one is not a number.
/// Leaves `values` in order.
#[must_use]
pub fn percentiles(values: &mut [f64]) -> Option<[f64; PERCENTILES.len()]> {
    if values.is_empty() || values.iter().any(|value| value.is_nan()) {
        return None;
    }
    values.sort_by(f64::total_cmp);
    let mut found = [0.0; PERCENTILES.len()];
    for (own, percent) in found.iter_mut().zip(PERCENTILES) {
        *own = percentile(values, percent)?;
    }
    Some(found)
}

/// The value below which `percent` of `sorted` lies, between the two nearest of them.
fn percentile(sorted: &[f64], percent: f64) -> Option<f64> {
    let last = u32::try_from(sorted.len()).ok()?.checked_sub(1)?;
    let place = f64::from(last) * percent / 100.0;
    let (mut below, mut share) = (0, place);
    // Counting up finds the whole part of `place` without a conversion that could lose any.
    for index in 1..sorted.len() {
        if share < 1.0 {
            break;
        }
        (below, share) = (index, share - 1.0);
    }
    let low = *sorted.get(below)?;
    let high = sorted.get(below + 1).copied().unwrap_or(low);
    Some(low + share * (high - low))
}

/// Between which shares the chance of a pass lies, with 95 % confidence, when `passed` of `count` runs
/// passed: Wilson's score interval, Eq. (MC-4).
#[must_use]
pub fn chance(passed: u32, count: u32) -> [f64; 2] {
    if count == 0 {
        return [0.0, 1.0];
    }
    let all = f64::from(count);
    let share = f64::from(passed) / all;
    let widened = SURE * SURE / all;
    let middle = share + widened / 2.0;
    let half = SURE * libm::sqrt(share * (1.0 - share) / all + widened / (4.0 * all));
    let whole = 1.0 + widened;
    [
        ((middle - half) / whole).max(0.0),
        ((middle + half) / whole).min(1.0),
    ]
}

#[cfg(test)]
mod tests {
    use super::{chance, percentiles};

    /// By hand, and as `numpy.percentile` gives them.
    #[test]
    fn percentiles_lie_between_the_two_nearest_values() {
        let found = percentiles(&mut [5.0, 1.0, 4.0, 2.0, 3.0]).unwrap();
        let expected = [1.0, 1.2, 3.0, 4.8, 5.0];
        for (own, right) in found.into_iter().zip(expected) {
            assert!((own - right).abs() < 1e-12, "{own} for {right}");
        }
        assert_eq!(
            percentiles(&mut [7.0]).unwrap().map(f64::to_bits),
            [7.0_f64.to_bits(); 5]
        );
        assert!(percentiles(&mut []).is_none());
        assert!(percentiles(&mut [1.0, f64::NAN]).is_none());
    }

    /// The interval's ends solve |p̂ − p| = z √(p (1 − p) / n), which defines it.
    #[test]
    fn a_chance_is_as_far_off_as_its_own_spread_allows() {
        for (passed, count) in [(42_u32, 50_u32), (1, 9), (500, 1000)] {
            let share = f64::from(passed) / f64::from(count);
            for end in chance(passed, count) {
                let spread = (end * (1.0 - end) / f64::from(count)).sqrt();
                assert!(((share - end).abs() - super::SURE * spread).abs() < 1e-12);
            }
        }
        let [low, high] = chance(50, 50);
        assert!((0.92..0.94).contains(&low) && (high - 1.0).abs() < 1e-12);
        assert!(chance(0, 50)[0].abs() < 1e-12);
        assert_eq!(
            chance(0, 0).map(f64::to_bits),
            [0.0_f64, 1.0].map(f64::to_bits)
        );
    }
}
