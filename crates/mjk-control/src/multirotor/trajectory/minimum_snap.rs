//! Minimum-snap segments through a run of points, Eqs. (TRAJ-6) to (TRAJ-8): the closed-form
//! solution of the unconstrained quadratic program (Richter, Bry and Roy).
//!
//! A run's two ends have every derivative fixed; between them it passes through points whose
//! velocity, acceleration and jerk are left free and shared by the segments that meet there.
//! The snap cost is a quadratic form in those free derivatives, so its minimum solves one
//! symmetric positive definite system. Time is measured in units of the mean duration first, so
//! the system's entries stay near 1 and neither overflow nor underflow whatever the segments
//! last.

use std::fmt;

use mjk_math::{Cholesky, DenseError};

use super::polynomial::{Polynomial7, SNAP_COST};

/// One axis of a run: every derivative at its two ends, and the positions it passes through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisRun<'a> {
    /// Position, velocity, acceleration and jerk at the start.
    pub start: [f64; 4],
    /// Position, velocity, acceleration and jerk at the end.
    pub end: [f64; 4],
    /// The positions passed through, in order.
    pub through: &'a [f64],
}

/// Why a run could not be solved.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SnapError {
    /// A run needs one duration per segment: one more than the points it passes through.
    Segments {
        /// Durations given.
        durations: usize,
        /// Points passed through.
        through: usize,
    },
    /// A duration, counted from 0, is not positive and finite.
    Duration {
        /// The segment.
        index: usize,
    },
    /// The reduced system could not be solved. For positive durations it is positive definite,
    /// so this is a bug.
    Solver(DenseError),
}

impl fmt::Display for SnapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Segments { durations, through } => write!(
                f,
                "{durations} durations for a run through {through} points: it needs {}",
                through.saturating_add(1)
            ),
            Self::Duration { index } => {
                write!(f, "segment {index}'s duration is not positive and finite")
            }
            Self::Solver(error) => write!(f, "the minimum-snap system: {error}"),
        }
    }
}

impl std::error::Error for SnapError {}

/// One endpoint derivative of a segment: a known value, or the index of a free unknown.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Dof {
    Fixed(f64),
    Free(usize),
}

/// The minimum-snap segments of one axis, one per duration in `durations_s`.
///
/// # Errors
///
/// A [`SnapError`] if the durations do not match the run or one is not positive and finite. A
/// NaN among the positions passes through to the segments.
pub fn minimum_snap(
    durations_s: &[f64],
    axis: &AxisRun<'_>,
) -> Result<Vec<Polynomial7>, SnapError> {
    check(durations_s, axis)?;
    let (total, count) = durations_s
        .iter()
        .fold((0.0, 0.0), |(sum, n), duration| (sum + duration, n + 1.0));
    let unit_s = total / count;
    let scaled: Vec<f64> = durations_s
        .iter()
        .map(|duration| duration / unit_s)
        .collect();
    let run = Normalized {
        start: in_unit(axis.start, unit_s),
        end: in_unit(axis.end, unit_s),
        through: axis.through,
        segments: scaled.len(),
    };
    let free = run.solve(&scaled)?;
    let knots: Vec<[f64; 4]> = (0..=run.segments)
        .map(|knot| from_unit(run.dofs(knot).map(|dof| value(dof, &free)), unit_s))
        .collect();
    Ok(knots
        .iter()
        .zip(knots.iter().skip(1))
        .zip(durations_s)
        .map(|((start, end), duration)| Polynomial7::from_endpoints(*start, *end, *duration))
        .collect())
}

/// One duration per segment, each positive and finite.
fn check(durations_s: &[f64], axis: &AxisRun<'_>) -> Result<(), SnapError> {
    if durations_s.len() != axis.through.len().saturating_add(1) {
        return Err(SnapError::Segments {
            durations: durations_s.len(),
            through: axis.through.len(),
        });
    }
    match durations_s
        .iter()
        .position(|duration| !duration.is_finite() || *duration <= 0.0)
    {
        Some(index) => Err(SnapError::Duration { index }),
        None => Ok(()),
    }
}

/// Derivatives in seconds, expressed with `unit_s` as the unit of time: the `k`-th times
/// `unit_sᵏ`, Eq. (TRAJ-8).
fn in_unit(derivatives: [f64; 4], unit_s: f64) -> [f64; 4] {
    let mut scale = 1.0;
    derivatives.map(|derivative| {
        let scaled = derivative * scale;
        scale *= unit_s;
        scaled
    })
}

/// Derivatives with `unit_s` as the unit of time, back in seconds.
fn from_unit(derivatives: [f64; 4], unit_s: f64) -> [f64; 4] {
    let per_unit = 1.0 / unit_s;
    let mut scale = 1.0;
    derivatives.map(|derivative| {
        let scaled = derivative * scale;
        scale *= per_unit;
        scaled
    })
}

/// A free unknown's solved value, or a fixed value.
fn value(dof: Dof, free: &[f64]) -> f64 {
    match dof {
        Dof::Fixed(known) => known,
        Dof::Free(index) => free.get(index).copied().unwrap_or(f64::NAN),
    }
}

/// A run with time in units of its mean duration.
struct Normalized<'a> {
    start: [f64; 4],
    end: [f64; 4],
    through: &'a [f64],
    segments: usize,
}

impl Normalized<'_> {
    /// The four derivatives at knot `knot`, counted from 0 at the start: all fixed at the two
    /// ends; between them the position fixed and the rest free, three unknowns per knot.
    fn dofs(&self, knot: usize) -> [Dof; 4] {
        if knot == 0 {
            return self.start.map(Dof::Fixed);
        }
        if knot >= self.segments {
            return self.end.map(Dof::Fixed);
        }
        let base = 3 * (knot - 1);
        let position = self.through.get(knot - 1).copied().unwrap_or(f64::NAN);
        [
            Dof::Fixed(position),
            Dof::Free(base),
            Dof::Free(base + 1),
            Dof::Free(base + 2),
        ]
    }

    /// The eight endpoint derivatives of segment `segment`: its start's, then its end's.
    fn segment_dofs(&self, segment: usize) -> [Dof; 8] {
        let [p0, v0, a0, j0] = self.dofs(segment);
        let [p1, v1, a1, j1] = self.dofs(segment + 1);
        [p0, v0, a0, j0, p1, v1, a1, j1]
    }

    /// The free unknowns that minimize the snap cost, Eq. (TRAJ-7), for normalized durations
    /// `scaled`.
    fn solve(&self, scaled: &[f64]) -> Result<Vec<f64>, SnapError> {
        let size = 3 * (self.segments - 1);
        let mut hessian = vec![0.0; size * size];
        let mut gradient = vec![0.0; size];
        for (segment, tau) in scaled.iter().enumerate() {
            let local = self.segment_dofs(segment);
            accumulate(&mut hessian, &mut gradient, &local, *tau);
        }
        let negative: Vec<f64> = gradient.iter().map(|value| -value).collect();
        Cholesky::factor(&hessian, size)
            .and_then(|factor| factor.solve(&negative))
            .map_err(SnapError::Solver)
    }
}

/// Adds one segment's snap cost, Eq. (TRAJ-6), to the reduced system: the free-free part to the
/// Hessian and the free-fixed part to the gradient.
fn accumulate(hessian: &mut [f64], gradient: &mut [f64], local: &[Dof; 8], tau: f64) {
    let tau3 = tau * tau * tau;
    let per_tau7 = 1.0 / (tau3 * tau3 * tau);
    let scale = [1.0, tau, tau * tau, tau3, 1.0, tau, tau * tau, tau3];
    let size = gradient.len();
    for ((row_dof, cost_row), row_scale) in local.iter().zip(&SNAP_COST).zip(scale) {
        let Dof::Free(row) = *row_dof else {
            continue;
        };
        let weights = cost_row.map(|cost| cost * row_scale * per_tau7);
        let hessian_row = hessian.chunks_exact_mut(size.max(1)).nth(row);
        add_row(hessian_row, gradient.get_mut(row), local, &weights, &scale);
    }
}

/// Adds one free unknown's row of a segment's cost.
fn add_row(
    hessian_row: Option<&mut [f64]>,
    gradient: Option<&mut f64>,
    local: &[Dof; 8],
    weights: &[f64; 8],
    scale: &[f64; 8],
) {
    let (Some(hessian_row), Some(gradient)) = (hessian_row, gradient) else {
        return;
    };
    for ((column_dof, weight), column_scale) in local.iter().zip(weights).zip(scale) {
        let entry = weight * column_scale;
        match *column_dof {
            Dof::Free(column) => {
                if let Some(slot) = hessian_row.get_mut(column) {
                    *slot += entry;
                }
            }
            Dof::Fixed(known) => *gradient += entry * known,
        }
    }
}
