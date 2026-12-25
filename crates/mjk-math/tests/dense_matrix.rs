//! Dense matrices of any shape (#47).

use mjk_math::{Cholesky, DenseError, DenseMatrix};

/// `[1 2 3; 4 5 6]`.
fn two_by_three() -> Result<DenseMatrix, DenseError> {
    DenseMatrix::from_rows(vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0], 3)
}

#[test]
fn rows_and_columns_give_the_same_matrix() -> Result<(), DenseError> {
    let by_rows = two_by_three()?;
    let by_columns = DenseMatrix::from_columns(&[vec![1.0, 4.0], vec![2.0, 5.0], vec![3.0, 6.0]])?;
    assert_eq!(by_rows, by_columns);
    assert_eq!(by_rows.columns(), 3);
    assert_eq!(by_rows.rows().count(), 2);
    assert_eq!(by_rows.get(1, 0), Some(4.0));
    assert_eq!(by_rows.get(0, 2), Some(3.0));
    assert_eq!((by_rows.get(2, 0), by_rows.get(0, 3)), (None, None));
    Ok(())
}

#[test]
fn products_with_the_transpose() -> Result<(), DenseError> {
    let matrix = two_by_three()?;
    let gram = vec![17.0, 22.0, 27.0, 22.0, 29.0, 36.0, 27.0, 36.0, 45.0];
    assert_eq!(matrix.gram(), gram);
    assert_eq!(matrix.transpose_times(&[2.0, -1.0]), vec![-2.0, -1.0, 0.0]);
    Ok(())
}

/// The straight line nearest three points, by the normal equations.
#[test]
fn a_least_squares_line() -> Result<(), DenseError> {
    let design = DenseMatrix::from_columns(&[vec![1.0; 3], vec![0.0, 1.0, 2.0]])?;
    let against = design.transpose_times(&[1.0, 2.0, 6.0]);
    let line = Cholesky::factor(&design.gram(), 2)?.solve(&against)?;
    let off = [line[0] - 0.5, line[1] - 2.5];
    assert!(off.iter().all(|gap| gap.abs() < 1e-14), "{line:?}");
    Ok(())
}

#[test]
fn incomplete_matrices_are_refused() {
    let shape = |expected, found| Some(DenseError::Shape { expected, found });
    let rows = |count: usize, columns| DenseMatrix::from_rows(vec![1.0; count], columns).err();
    assert_eq!(rows(5, 3), shape(3, 5));
    assert_eq!(rows(0, 3), shape(3, 0));
    assert_eq!(rows(3, 0), shape(0, 3));
    let columns = |columns: &[Vec<f64>]| DenseMatrix::from_columns(columns).err();
    assert_eq!(columns(&[vec![1.0, 2.0], vec![1.0]]), shape(2, 1));
    assert_eq!(columns(&[]), shape(0, 0));
}
