//! Derivatives by central differences
//! ([#47](https://github.com/MatthewK84/MJKPhysics/issues/47)), Eq. (TRIM-6), with the step
//! chosen in [ADR 0008](https://matthewk84.github.io/MJKPhysics/adr/0008-derivatives.html).

use mjk_core::EngineError;
use mjk_math::DenseMatrix;

/// The step, as a part of each unknown's scale: near the cube root of the rounding unit, where
/// the truncation and rounding errors of a central difference are alike.
pub const STEP: f64 = 1e-5;

/// The derivatives of `function` at `at`, one row for each of its results and one column for
/// each unknown, stepping each by `step` times its entry in `scales`.
///
/// # Errors
///
/// [`EngineError::Numerical`] if `function` refuses a point or gives a result that is not
/// finite, naming the column.
pub fn jacobian(
    function: impl Fn(&[f64]) -> Option<Vec<f64>>,
    at: &[f64],
    scales: &[f64],
    step: f64,
) -> Result<DenseMatrix, EngineError> {
    let mut columns: Vec<Vec<f64>> = Vec::with_capacity(at.len());
    let mut point = at.to_vec();
    for (index, (value, scale)) in at.iter().zip(scales).enumerate() {
        let mut sample = |offset: f64| {
            if let Some(slot) = point.get_mut(index) {
                *slot = value + offset;
            }
            let found = function(&point);
            if let Some(slot) = point.get_mut(index) {
                *slot = *value;
            }
            found
        };
        let size = step * scale;
        let pair = sample(size).zip(sample(-size));
        let column = pair.map(|(after, before)| slope(&after, &before, size));
        match column {
            Some(entries) if entries.iter().all(|entry| entry.is_finite()) => columns.push(entries),
            _ => return Err(refused(*value)),
        }
    }
    DenseMatrix::from_columns(&columns).map_err(|_| refused(f64::NAN))
}

/// The slope between two results `size` to either side.
fn slope(after: &[f64], before: &[f64], size: f64) -> Vec<f64> {
    let pairs = after.iter().zip(before);
    pairs
        .map(|(high, low)| (high - low) / (2.0 * size))
        .collect()
}

/// The function has no derivative with an unknown at `value`.
const fn refused(value: f64) -> EngineError {
    EngineError::Numerical {
        sim_time_s: None,
        quantity: "a derivative by central differences",
        value,
    }
}
