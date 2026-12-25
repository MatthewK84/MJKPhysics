//! A damped least-squares iteration with a fixed bound
//! ([#47](https://github.com/MatthewK84/MJKPhysics/issues/47)), Eqs. (TRIM-6) to (TRIM-8), after
//! Levenberg and Marquardt.

use mjk_core::EngineError;
use mjk_math::{Cholesky, DenseMatrix};

use super::jacobian::{STEP, jacobian};

/// The largest result left at a solution.
pub const TOLERANCE: f64 = 1e-11;

/// The most steps the solver tries.
pub const MAX_ITERATIONS: u32 = 100;

/// Where to look for unknowns that bring every result of a function to zero.
#[derive(Clone, Copy, Debug)]
pub struct Search<'a> {
    /// What is looked for, as an error names it.
    pub name: &'static str,
    /// Where to start.
    pub first: &'a [f64],
    /// The scale of each unknown, for its derivative's step.
    pub scales: &'a [f64],
    /// The least of each unknown.
    pub lowest: &'a [f64],
    /// The most of each unknown.
    pub highest: &'a [f64],
}

impl Search<'_> {
    /// The unknowns `step` from `at`, within their limits.
    fn moved(&self, at: &[f64], step: &[f64]) -> Vec<f64> {
        let limits = self.lowest.iter().zip(self.highest);
        at.iter()
            .zip(step)
            .zip(limits)
            .map(|((value, change), (low, high))| (value + change).clamp(*low, *high))
            .collect()
    }
}

/// The sum of the squares of `values`.
fn squares(values: &[f64]) -> f64 {
    values.iter().map(|value| value * value).sum()
}

/// The largest size among `values`.
fn largest(values: &[f64]) -> f64 {
    values.iter().fold(0.0, |most, value| value.abs().max(most))
}

/// The damped least-squares step, Eq. (TRIM-7); none if the system cannot be solved.
fn damped_step(slopes: &DenseMatrix, results: &[f64], damping: f64) -> Option<Vec<f64>> {
    let mut normal = slopes.gram();
    let size = slopes.columns();
    for entry in normal.iter_mut().step_by(size + 1) {
        *entry *= 1.0 + damping;
    }
    let against: Vec<f64> = slopes
        .transpose_times(results)
        .iter()
        .map(|entry| -entry)
        .collect();
    Cholesky::factor(&normal, size).ok()?.solve(&against).ok()
}

/// The unknowns at which every result of `function` is smaller than [`TOLERANCE`], and the steps
/// taken. The function gives as many results at every point, at least as many as there are
/// unknowns, or none where it has none.
///
/// # Errors
///
/// [`EngineError::Numerical`] if the function has no result at the start or beside a point, and
/// [`EngineError::Convergence`] with the largest result left after [`MAX_ITERATIONS`] steps.
pub fn least_squares(
    function: impl Fn(&[f64]) -> Option<Vec<f64>>,
    search: &Search<'_>,
) -> Result<(Vec<f64>, u32), EngineError> {
    let mut at = search.first.to_vec();
    let mut left = function(&at).ok_or(EngineError::Numerical {
        sim_time_s: None,
        quantity: search.name,
        value: f64::NAN,
    })?;
    let mut slopes = jacobian(&function, &at, search.scales, STEP)?;
    let mut damping = 1e-3;
    for iteration in 0..MAX_ITERATIONS {
        if (0.0..TOLERANCE).contains(&largest(&left)) {
            return Ok((at, iteration));
        }
        let step = damped_step(&slopes, &left, damping);
        let tried = step.map(|step| search.moved(&at, &step));
        let better = tried
            .and_then(|next| Some((function(&next)?, next)))
            .filter(|(results, _)| (0.0..squares(&left)).contains(&squares(results)));
        let Some((results, next)) = better else {
            // Eq. (TRIM-8): a step that does not help is taken shorter.
            damping *= 10.0;
            continue;
        };
        damping *= 0.1;
        slopes = jacobian(&function, &next, search.scales, STEP)?;
        (left, at) = (results, next);
    }
    Err(EngineError::Convergence {
        solver: search.name,
        iterations: MAX_ITERATIONS,
        residual: largest(&left),
    })
}
