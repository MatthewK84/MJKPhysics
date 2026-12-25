//! Eigenvalues of a general real matrix
//! ([#48](https://github.com/MatthewK84/MJKPhysics/issues/48)), for the modes of an aircraft's
//! linear model.
//!
//! The matrix is scaled by powers of two so that its rows and columns are alike in size, reduced
//! to Hessenberg form by reflections, and then to blocks of one or two rows on its diagonal by
//! Francis's double-shift QR iteration, which keeps to real numbers and so gives exactly conjugate
//! pairs. The iterations are bounded.
//!
//! Reference: G. H. Golub, C. F. Van Loan, *Matrix Computations*, 4th ed., Johns Hopkins
//! University Press, 2013, §7.4 and §7.5.

use mjk_core::EngineError;

use crate::dense::DenseMatrix;

/// The most QR steps for each eigenvalue.
pub const MAX_QR_STEPS_EACH: u32 = 30;

/// After this many steps without an eigenvalue, one step takes unusual shifts, which gets the
/// iteration out of a cycle.
const STEPS_BEFORE_UNUSUAL: u32 = 10;

/// The most passes over the matrix to scale it.
const MAX_SCALING_PASSES: u32 = 16;

/// A complex number.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Complex {
    /// The real part.
    pub re: f64,
    /// The imaginary part.
    pub im: f64,
}

impl Complex {
    /// Its distance from zero.
    #[must_use]
    pub fn abs(self) -> f64 {
        libm::hypot(self.re, self.im)
    }
}

/// A square matrix being worked on, row by row.
struct Square {
    size: usize,
    entries: Vec<f64>,
}

/// A reflection `I − scale·v vᵀ` that turns a vector onto its first axis.
struct Reflection {
    v: Vec<f64>,
    scale: f64,
    /// The first entry of the turned vector; the others are zero.
    first: f64,
}

impl Reflection {
    /// The reflection for `x`; none if everything past its first entry is zero already.
    fn of(x: &[f64]) -> Option<Self> {
        let (head, tail) = x.split_first()?;
        let rest: f64 = tail.iter().map(|value| value * value).sum();
        if rest <= 0.0 {
            return None;
        }
        let first = -(head * head + rest).sqrt().copysign(*head);
        let pivot = head - first;
        let mut v = Vec::with_capacity(x.len());
        v.push(pivot);
        v.extend_from_slice(tail);
        Some(Self {
            v,
            scale: 2.0 / (pivot * pivot + rest),
            first,
        })
    }
}

impl Square {
    fn at(&self, row: usize, column: usize) -> f64 {
        let index = row * self.size + column;
        self.entries.get(index).copied().unwrap_or(0.0)
    }

    fn set(&mut self, row: usize, column: usize, value: f64) {
        if let Some(entry) = self.entries.get_mut(row * self.size + column) {
            *entry = value;
        }
    }

    /// The sizes of row and column `index` without the diagonal: the sums of their entries'.
    fn sizes(&self, index: usize) -> (f64, f64) {
        let others = (0..self.size).filter(|other| *other != index);
        others.fold((0.0, 0.0), |(row, column), other| {
            let across = self.at(index, other).abs();
            let down = self.at(other, index).abs();
            (row + across, column + down)
        })
    }

    /// Multiplies row `index` by `factor` and divides the column by it.
    fn scale(&mut self, index: usize, factor: f64) {
        for other in 0..self.size {
            self.set(index, other, self.at(index, other) * factor);
            self.set(other, index, self.at(other, index) / factor);
        }
    }

    /// One pass of scaling by powers of two, which rounds nothing; true if it changed anything.
    fn balance_once(&mut self) -> bool {
        let mut changed = false;
        for index in 0..self.size {
            let (row, column) = self.sizes(index);
            if row <= 0.0 || column <= 0.0 {
                continue;
            }
            let factor = libm::exp2(libm::round(0.5 * libm::log2(column / row)));
            let better = row * factor + column / factor < 0.95 * (row + column);
            if better {
                self.scale(index, factor);
                changed = true;
            }
        }
        changed
    }

    /// Scales the matrix until its rows and columns are alike.
    fn balance(&mut self) {
        for _ in 0..MAX_SCALING_PASSES {
            if !self.balance_once() {
                return;
            }
        }
    }

    /// Reflects the rows from `top` on, in `columns`.
    fn reflect_rows(
        &mut self,
        by: &Reflection,
        top: usize,
        columns: core::ops::RangeInclusive<usize>,
    ) {
        for column in columns {
            let rows = top..top + by.v.len();
            let dot: f64 = rows
                .clone()
                .zip(&by.v)
                .map(|(row, v)| v * self.at(row, column))
                .sum();
            for (row, v) in rows.zip(&by.v) {
                let entry = self.at(row, column) - by.scale * dot * v;
                self.set(row, column, entry);
            }
        }
    }

    /// Reflects the columns from `left` on, in `rows`.
    fn reflect_columns(
        &mut self,
        by: &Reflection,
        left: usize,
        rows: core::ops::RangeInclusive<usize>,
    ) {
        for row in rows {
            let columns = left..left + by.v.len();
            let dot: f64 = columns
                .clone()
                .zip(&by.v)
                .map(|(column, v)| v * self.at(row, column))
                .sum();
            for (column, v) in columns.zip(&by.v) {
                let entry = self.at(row, column) - by.scale * dot * v;
                self.set(row, column, entry);
            }
        }
    }

    /// Reduces the matrix to Hessenberg form: zero below its first subdiagonal.
    fn reduce(&mut self) {
        let last = self.size.saturating_sub(1);
        for column in 0..last {
            let below: Vec<f64> = (column + 1..self.size)
                .map(|row| self.at(row, column))
                .collect();
            let Some(by) = Reflection::of(&below) else {
                continue;
            };
            self.reflect_rows(&by, column + 1, column..=last);
            self.reflect_columns(&by, column + 1, 0..=last);
            self.set(column + 1, column, by.first);
            for row in column + 2..self.size {
                self.set(row, column, 0.0);
            }
        }
    }

    /// The top of the block that ends at `bottom`: the row past the last subdiagonal entry that
    /// is negligible beside its neighbors on the diagonal.
    fn top_of_block(&self, bottom: usize) -> usize {
        let negligible = |row: &usize| {
            let above = row.saturating_sub(1);
            let beside = self.at(above, above).abs() + self.at(*row, *row).abs();
            self.at(*row, above).abs() <= f64::EPSILON * beside
        };
        (1..=bottom).rev().find(negligible).unwrap_or(0)
    }

    /// The sum and product of the two shifts: the trailing two rows' eigenvalues, or, `unusual`,
    /// numbers of the size of the subdiagonal there.
    fn shifts(&self, bottom: usize, unusual: bool) -> (f64, f64) {
        let above = bottom - 1;
        if unusual {
            let size = self.at(bottom, above).abs() + self.at(above, bottom - 2).abs();
            return (1.5 * size, size * size);
        }
        let (a, d) = (self.at(above, above), self.at(bottom, bottom));
        let product = a * d - self.at(above, bottom) * self.at(bottom, above);
        (a + d, product)
    }

    /// Clears the entry in row `below` left of the diagonal of `row`, if that is in the block
    /// from `top`.
    fn clear_left_of(&mut self, row: usize, top: usize, below: usize) {
        if row > top {
            self.set(below, row - 1, 0.0);
        }
    }

    /// One double-shift step on the block of three or more rows from `top` to `bottom`.
    fn qr_step(&mut self, top: usize, bottom: usize, unusual: bool) {
        let (sum, product) = self.shifts(bottom, unusual);
        let (first, second) = (self.at(top, top), self.at(top + 1, top + 1));
        let down = self.at(top + 1, top);
        let mut bulge = vec![
            first * first + self.at(top, top + 1) * down - sum * first + product,
            down * (first + second - sum),
            down * self.at(top + 2, top + 1),
        ];
        for row in top..bottom {
            if let Some(by) = Reflection::of(&bulge) {
                let left = row.saturating_sub(1).max(top);
                self.reflect_rows(&by, row, left..=bottom);
                self.reflect_columns(&by, row, top..=bottom.min(row + 3));
            }
            for below in row + 1..=bottom.min(row + 2) {
                // The reflection made these zero, but for rounding.
                self.clear_left_of(row, top, below);
            }
            bulge = (row + 1..=bottom.min(row + 3))
                .map(|below| self.at(below, row))
                .collect();
        }
    }

    /// The eigenvalues of the two rows from `top`.
    fn pair(&self, top: usize) -> [Complex; 2] {
        let (a, d) = (self.at(top, top), self.at(top + 1, top + 1));
        let cross = self.at(top, top + 1) * self.at(top + 1, top);
        let half = 0.5 * (a - d);
        let square = half * half + cross;
        if square < 0.0 {
            let (re, im) = (d + half, (-square).sqrt());
            return [Complex { re, im }, Complex { re, im: -im }];
        }
        // The larger root first, so that nothing cancels.
        let far = half + square.sqrt().copysign(half);
        let near = if far.abs() > 0.0 { -cross / far } else { 0.0 };
        [d + far, d + near].map(|re| Complex { re, im: 0.0 })
    }
}

/// The eigenvalues of the square `matrix`, the largest first and a conjugate pair with its
/// positive imaginary part first.
///
/// # Errors
///
/// [`EngineError::Numerical`] if the matrix is not square or has an entry that is not finite, and
/// [`EngineError::Convergence`] if an eigenvalue is not found in [`MAX_QR_STEPS_EACH`] steps.
pub fn eigenvalues(matrix: &DenseMatrix) -> Result<Vec<Complex>, EngineError> {
    let entries: Vec<f64> = matrix.rows().flatten().copied().collect();
    let size = matrix.columns();
    let odd = entries.iter().find(|entry| !entry.is_finite()).copied();
    let whole = (entries.len() == size * size).then_some(());
    if let Some(value) = odd.or_else(|| whole.map_or(Some(f64::NAN), |()| None)) {
        return Err(EngineError::Numerical {
            sim_time_s: None,
            quantity: "a square matrix's entry",
            value,
        });
    }
    let mut work = Square { size, entries };
    work.balance();
    work.reduce();
    let mut found = iterate(&mut work)?;
    found.sort_by(|one, other| {
        let by_size = other.abs().total_cmp(&one.abs());
        by_size
            .then(other.re.total_cmp(&one.re))
            .then(other.im.total_cmp(&one.im))
    });
    Ok(found)
}

/// Splits eigenvalues off the bottom of the Hessenberg matrix `work` until none is left.
fn iterate(work: &mut Square) -> Result<Vec<Complex>, EngineError> {
    let mut found: Vec<Complex> = Vec::with_capacity(work.size);
    // The rows left, and the steps since the last eigenvalue.
    let (mut left, mut steps) = (work.size, 0);
    let bound = MAX_QR_STEPS_EACH.saturating_mul(u32::try_from(work.size).unwrap_or(u32::MAX));
    for _ in 0..=bound {
        let Some(bottom) = left.checked_sub(1) else {
            return Ok(found);
        };
        let top = work.top_of_block(bottom);
        if bottom - top < 2 {
            let one = Complex {
                re: work.at(bottom, bottom),
                im: 0.0,
            };
            if top == bottom {
                found.push(one);
            } else {
                found.extend(work.pair(top));
            }
            (left, steps) = (top, 0);
            continue;
        }
        steps += 1;
        if steps > MAX_QR_STEPS_EACH {
            break;
        }
        work.qr_step(top, bottom, steps % STEPS_BEFORE_UNUSUAL == 0);
    }
    let bottom = left.saturating_sub(1);
    Err(EngineError::Convergence {
        solver: "eigenvalues by QR",
        iterations: MAX_QR_STEPS_EACH,
        residual: work.at(bottom, bottom.saturating_sub(1)).abs(),
    })
}
