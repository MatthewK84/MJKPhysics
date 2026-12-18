//! The dense Cholesky solver.

use mjk_math::{Cholesky, DenseError, Xoshiro256StarStar};

/// A matrix whose factor and solution are small integers, so every step is exact.
const EXACT: [f64; 9] = [4.0, 12.0, -16.0, 12.0, 37.0, -43.0, -16.0, -43.0, 98.0];

fn bits(values: &[f64]) -> Vec<u64> {
    values.iter().map(|value| value.to_bits()).collect()
}

#[test]
fn solves_an_exact_system_to_the_bit() -> Result<(), DenseError> {
    // L = [[2, 0, 0], [6, 1, 0], [-8, 5, 3]], and A [1, 2, 3] = [-20, -43, 192].
    let factor = Cholesky::factor(&EXACT, 3)?;
    assert_eq!(factor.size(), 3);
    let x = factor.solve(&[-20.0, -43.0, 192.0])?;
    assert_eq!(bits(&x), bits(&[1.0, 2.0, 3.0]));
    Ok(())
}

#[test]
fn reads_only_the_lower_triangle() -> Result<(), DenseError> {
    let mut upper_garbage = EXACT;
    for index in [1, 2, 5] {
        upper_garbage[index] = f64::NAN;
    }
    let x = Cholesky::factor(&upper_garbage, 3)?.solve(&[-20.0, -43.0, 192.0])?;
    assert_eq!(bits(&x), bits(&[1.0, 2.0, 3.0]));
    Ok(())
}

#[test]
fn solves_many_right_hand_sides_with_one_factor() -> Result<(), DenseError> {
    let factor = Cholesky::factor(&EXACT, 3)?;
    let unit = factor.solve(&[4.0, 12.0, -16.0])?;
    assert_eq!(bits(&unit), bits(&[1.0, 0.0, 0.0]));
    let last = factor.solve(&[-16.0, -43.0, 98.0])?;
    assert_eq!(bits(&last), bits(&[0.0, 0.0, 1.0]));
    Ok(())
}

/// `n I + Σ u uᵀ` over `n` seeded vectors `u`, which is symmetric positive definite.
fn random_spd(size: usize, seed: u64) -> Vec<f64> {
    let mut random = Xoshiro256StarStar::from_seed(seed);
    let ridge = f64::from(u32::try_from(size).unwrap_or(0));
    let mut a: Vec<f64> = (0..size * size)
        .map(|index| if index % (size + 1) == 0 { ridge } else { 0.0 })
        .collect();
    for _ in 0..size {
        let u: Vec<f64> = (0..size).map(|_| random.next_f64() * 2.0 - 1.0).collect();
        for (row, scale) in a.chunks_exact_mut(size).zip(&u) {
            for (entry, other) in row.iter_mut().zip(&u) {
                *entry += scale * other;
            }
        }
    }
    a
}

#[test]
fn a_larger_system_leaves_a_residual_at_rounding() -> Result<(), DenseError> {
    let size = 60;
    let a = random_spd(size, 28);
    let expected: Vec<f64> = (0..size)
        .map(|i| f64::from(u32::try_from(i).unwrap_or(0)) - 30.0)
        .collect();
    let b: Vec<f64> = (0..size)
        .map(|row| (0..size).map(|k| a[row * size + k] * expected[k]).sum())
        .collect();
    let x = Cholesky::factor(&a, size)?.solve(&b)?;
    let worst = x
        .iter()
        .zip(&expected)
        .map(|(found, wanted)| (found - wanted).abs())
        .fold(0.0, f64::max);
    assert!(worst < 1e-11, "largest error {worst:e}");
    Ok(())
}

#[test]
fn refuses_a_matrix_that_is_not_positive_definite() {
    let indefinite = [1.0, 2.0, 2.0, 1.0];
    assert_eq!(
        Cholesky::factor(&indefinite, 2),
        Err(DenseError::NotPositiveDefinite { column: 1 })
    );
    let singular = [1.0, 1.0, 1.0, 1.0];
    assert_eq!(
        Cholesky::factor(&singular, 2),
        Err(DenseError::NotPositiveDefinite { column: 1 })
    );
    let negative = [-1.0, 0.0, 0.0, 1.0];
    assert_eq!(
        Cholesky::factor(&negative, 2),
        Err(DenseError::NotPositiveDefinite { column: 0 })
    );
}

#[test]
fn a_nan_is_never_hidden() {
    let mut lower_nan = EXACT;
    lower_nan[3] = f64::NAN;
    assert_eq!(
        Cholesky::factor(&lower_nan, 3),
        Err(DenseError::NotPositiveDefinite { column: 1 })
    );
    let mut diagonal_nan = EXACT;
    diagonal_nan[0] = f64::NAN;
    assert_eq!(
        Cholesky::factor(&diagonal_nan, 3),
        Err(DenseError::NotPositiveDefinite { column: 0 })
    );
}

#[test]
fn checks_shapes() -> Result<(), DenseError> {
    assert_eq!(
        Cholesky::factor(&EXACT, 2),
        Err(DenseError::Shape {
            expected: 4,
            found: 9
        })
    );
    let factor = Cholesky::factor(&EXACT, 3)?;
    assert_eq!(
        factor.solve(&[1.0, 2.0]),
        Err(DenseError::Shape {
            expected: 3,
            found: 2
        })
    );
    Ok(())
}

#[test]
fn an_empty_system_has_an_empty_solution() -> Result<(), DenseError> {
    let factor = Cholesky::factor(&[], 0)?;
    assert_eq!(factor.size(), 0);
    assert!(factor.solve(&[])?.is_empty());
    Ok(())
}

#[test]
fn errors_explain_themselves() {
    let shape = DenseError::Shape {
        expected: 4,
        found: 9,
    };
    assert_eq!(shape.to_string(), "expected 4 entries, found 9");
    let pivot = DenseError::NotPositiveDefinite { column: 1 };
    assert_eq!(
        pivot.to_string(),
        "not positive definite: the pivot of column 1 is not positive"
    );
}
