//! A small dense solver for symmetric positive definite systems
//! ([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)).
//!
//! [`Cholesky`] factors `A = L Lᵀ` once and solves for any number of right-hand sides. It is for
//! systems of tens to a few hundred unknowns set up before a run, such as the minimum-snap
//! trajectory's: it allocates, so it is never called inside a physics step.
//!
//! The arithmetic is additions, multiplications, divisions and square roots in a fixed order,
//! all correctly rounded by IEEE 754, so every platform gives the same bits.

use std::fmt;

/// Why a system could not be solved.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DenseError {
    /// The matrix or the right-hand side has the wrong number of entries.
    Shape {
        /// Entries expected.
        expected: usize,
        /// Entries given.
        found: usize,
    },
    /// The matrix is not positive definite, or holds a NaN: the pivot of this column, counted
    /// from 0, is not positive.
    NotPositiveDefinite {
        /// The column.
        column: usize,
    },
}

impl fmt::Display for DenseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Shape { expected, found } => {
                write!(f, "expected {expected} entries, found {found}")
            }
            Self::NotPositiveDefinite { column } => {
                write!(
                    f,
                    "not positive definite: the pivot of column {column} is not positive"
                )
            }
        }
    }
}

impl std::error::Error for DenseError {}

/// A dense matrix, stored row by row.
#[derive(Clone, Debug, PartialEq)]
pub struct DenseMatrix {
    columns: usize,
    /// Every row, one after another; its length is a multiple of `columns`.
    entries: Vec<f64>,
}

impl DenseMatrix {
    /// The matrix whose rows of `columns` entries follow one another in `entries`.
    ///
    /// # Errors
    ///
    /// [`DenseError::Shape`] if there is no entry or a row is incomplete.
    pub fn from_rows(entries: Vec<f64>, columns: usize) -> Result<Self, DenseError> {
        let whole = entries.len().checked_rem(columns) == Some(0);
        if whole && !entries.is_empty() {
            return Ok(Self { columns, entries });
        }
        Err(DenseError::Shape {
            expected: columns,
            found: entries.len(),
        })
    }

    /// The matrix with these columns.
    ///
    /// # Errors
    ///
    /// [`DenseError::Shape`] if there is no entry or the columns differ in length.
    pub fn from_columns(columns: &[Vec<f64>]) -> Result<Self, DenseError> {
        let rows = columns.first().map_or(0, Vec::len);
        if let Some(other) = columns.iter().find(|column| column.len() != rows) {
            return Err(DenseError::Shape {
                expected: rows,
                found: other.len(),
            });
        }
        let row = |index: usize| columns.iter().filter_map(move |column| column.get(index));
        let entries: Vec<f64> = (0..rows).flat_map(row).copied().collect();
        Self::from_rows(entries, columns.len())
    }

    /// The number of columns.
    #[must_use]
    pub const fn columns(&self) -> usize {
        self.columns
    }

    /// The rows from the top.
    #[must_use]
    pub fn rows(&self) -> impl DoubleEndedIterator<Item = &[f64]> {
        self.entries.chunks_exact(self.columns)
    }

    /// The entry in `row` and `column`, counted from 0; none outside the matrix.
    #[must_use]
    pub fn get(&self, row: usize, column: usize) -> Option<f64> {
        self.rows().nth(row)?.get(column).copied()
    }

    /// `Aᵀ A`, row by row.
    #[must_use]
    pub fn gram(&self) -> Vec<f64> {
        let mut sums = vec![0.0; self.columns.saturating_mul(self.columns)];
        for row in self.rows() {
            let products = row.iter().flat_map(|a| row.iter().map(move |b| a * b));
            for (sum, product) in sums.iter_mut().zip(products) {
                *sum += product;
            }
        }
        sums
    }

    /// `Aᵀ b`; rows past the shorter of the two are left out.
    #[must_use]
    pub fn transpose_times(&self, b: &[f64]) -> Vec<f64> {
        let mut sums = vec![0.0; self.columns];
        for (row, weight) in self.rows().zip(b) {
            for (sum, entry) in sums.iter_mut().zip(row) {
                *sum += entry * weight;
            }
        }
        sums
    }
}

/// The Cholesky factor `L` of a symmetric positive definite matrix `A = L Lᵀ`.
#[derive(Clone, Debug, PartialEq)]
pub struct Cholesky {
    /// `L`'s diagonal.
    diagonal: Vec<f64>,
    /// `L`'s rows left of the diagonal: row `i` holds `i` entries.
    below: Vec<Vec<f64>>,
}

impl Cholesky {
    /// Factors the `size × size` matrix stored row by row in `matrix`. Only the lower triangle
    /// and the diagonal are read; the matrix is taken to be symmetric.
    ///
    /// # Errors
    ///
    /// [`DenseError::Shape`] if `matrix` does not hold `size²` entries, and
    /// [`DenseError::NotPositiveDefinite`] at the first column whose pivot is not positive,
    /// which a NaN anywhere it is read also gives.
    pub fn factor(matrix: &[f64], size: usize) -> Result<Self, DenseError> {
        let expected = size.saturating_mul(size);
        if matrix.len() != expected {
            return Err(DenseError::Shape {
                expected,
                found: matrix.len(),
            });
        }
        let mut factor = Self {
            diagonal: Vec::with_capacity(size),
            below: Vec::with_capacity(size),
        };
        if size == 0 {
            return Ok(factor);
        }
        for (column, row) in matrix.chunks_exact(size).enumerate() {
            let (off, pivot) = factor.next_row(row, column);
            if pivot.is_nan() || pivot <= 0.0 {
                return Err(DenseError::NotPositiveDefinite { column });
            }
            factor.diagonal.push(pivot.sqrt());
            factor.below.push(off);
        }
        Ok(factor)
    }

    /// Row `index` of `L` left of the diagonal, from row `index` of `A`, and the pivot whose
    /// square root is its diagonal entry.
    fn next_row(&self, row: &[f64], index: usize) -> (Vec<f64>, f64) {
        let mut off: Vec<f64> = Vec::with_capacity(index);
        for ((a, diagonal), previous) in row.iter().zip(&self.diagonal).zip(&self.below) {
            let dot: f64 = off.iter().zip(previous).map(|(x, y)| x * y).sum();
            off.push((a - dot) / diagonal);
        }
        let square: f64 = off.iter().map(|x| x * x).sum();
        let on_diagonal = row.get(index).copied().unwrap_or(f64::NAN);
        (off, on_diagonal - square)
    }

    /// The number of unknowns.
    #[must_use]
    pub fn size(&self) -> usize {
        self.diagonal.len()
    }

    /// The solution `x` of `A x = b`.
    ///
    /// # Errors
    ///
    /// [`DenseError::Shape`] if `b` does not hold one entry per unknown.
    pub fn solve(&self, b: &[f64]) -> Result<Vec<f64>, DenseError> {
        if b.len() != self.size() {
            return Err(DenseError::Shape {
                expected: self.size(),
                found: b.len(),
            });
        }
        let mut x = self.forward(b);
        self.backward(&mut x);
        Ok(x)
    }

    /// `y` with `L y = b`, row by row from the top.
    fn forward(&self, b: &[f64]) -> Vec<f64> {
        let mut y: Vec<f64> = Vec::with_capacity(b.len());
        for ((value, diagonal), off) in b.iter().zip(&self.diagonal).zip(&self.below) {
            let dot: f64 = off.iter().zip(&y).map(|(l, solved)| l * solved).sum();
            y.push((value - dot) / diagonal);
        }
        y
    }

    /// Overwrites `y` with `x`, where `Lᵀ x = y`, from the bottom: once an unknown is known, row
    /// `i` of `L` holds its coefficients in every equation above.
    fn backward(&self, y: &mut [f64]) {
        let mut remaining = y;
        for (diagonal, off) in self.diagonal.iter().zip(&self.below).rev() {
            let Some((last, above)) = core::mem::take(&mut remaining).split_last_mut() else {
                break;
            };
            *last /= diagonal;
            for (value, l) in above.iter_mut().zip(off) {
                *value -= l * *last;
            }
            remaining = above;
        }
    }
}
