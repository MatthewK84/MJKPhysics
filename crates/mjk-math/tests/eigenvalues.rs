//! Eigenvalues of general matrices against LAPACK's (#48), from `tools/eigen_reference.py`, and
//! against closed forms.

use mjk_core::EngineError;
use mjk_math::{Complex, DenseMatrix, MAX_QR_STEPS_EACH, eigenvalues};

const FIXTURE: &str = include_str!("fixtures/eigenvalues.txt");

type Failure = Box<dyn std::error::Error>;

struct Case {
    name: &'static str,
    matrix: DenseMatrix,
    values: Vec<Complex>,
}

fn numbers(line: &str) -> Result<Vec<f64>, Failure> {
    let found: Result<Vec<f64>, _> = line.split_whitespace().map(str::parse).collect();
    Ok(found?)
}

fn cases() -> Result<Vec<Case>, Failure> {
    let mut lines = FIXTURE.lines();
    let mut found = Vec::new();
    while let Some(title) = lines.next() {
        let (name, size) = title.split_once(' ').ok_or("a title")?;
        let size: usize = size.parse()?;
        let rows: Vec<&str> = lines.by_ref().take(size).collect();
        let pairs = numbers(lines.next().ok_or("the eigenvalues")?)?;
        let whole = pairs.iter().step_by(2);
        let imaginary = pairs.iter().skip(1).step_by(2);
        let values = whole
            .zip(imaginary)
            .map(|(re, im)| Complex { re: *re, im: *im });
        found.push(Case {
            name,
            matrix: DenseMatrix::from_rows(numbers(&rows.join(" "))?, size)?,
            values: values.collect(),
        });
    }
    Ok(found)
}

/// The largest distance between two sets, each value matched with the nearest one left.
fn distance(found: &[Complex], wanted: &[Complex]) -> f64 {
    let mut left = wanted.to_vec();
    let mut most: f64 = if found.len() == wanted.len() {
        0.0
    } else {
        f64::INFINITY
    };
    for value in found {
        let gap = |other: &Complex| libm::hypot(value.re - other.re, value.im - other.im);
        let order = left.iter().enumerate();
        let nearest = order.min_by(|(_, a), (_, b)| gap(a).total_cmp(&gap(b)));
        if let Some((index, _)) = nearest {
            most = most.max(gap(&left.swap_remove(index)));
        }
    }
    most
}

#[test]
fn lapacks_eigenvalues() -> Result<(), Failure> {
    let cases = cases()?;
    assert_eq!(cases.len(), 13);
    for case in cases {
        let found = eigenvalues(&case.matrix)?;
        let scale = case
            .values
            .iter()
            .fold(0.0, |most: f64, value| most.max(value.abs()));
        let gap = distance(&found, &case.values) / scale.max(1.0);
        println!("{} {gap:.1e}", case.name);
        // Frank's small eigenvalues magnify rounding by up to 2800, in LAPACK as here.
        let limit = if case.name == "frank" { 1e-12 } else { 1e-13 };
        assert!(gap < limit, "{}: {gap:e} {found:?}", case.name);
    }
    Ok(())
}

#[test]
fn the_largest_comes_first_and_pairs_are_conjugate() -> Result<(), Failure> {
    // (λ + 5)(λ² + 2λ + 10)(λ − 1)
    let companion = vec![
        -6.0, -13.0, -30.0, 50.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0,
    ];
    let found = eigenvalues(&DenseMatrix::from_rows(companion, 4)?)?;
    let wanted = [(-5.0, 0.0), (-1.0, 3.0), (-1.0, -3.0), (1.0, 0.0)];
    assert_eq!(found.len(), 4);
    for (value, (re, im)) in found.iter().zip(wanted) {
        assert!(
            (value.re - re).abs() < 1e-13 && (value.im - im).abs() < 1e-13,
            "{found:?}"
        );
    }
    let [_, one, other, _] = found.as_slice() else {
        return Err("four".into());
    };
    assert_eq!(
        *other,
        Complex {
            re: one.re,
            im: -one.im
        }
    );
    // Equal sizes: the larger first.
    let signs = eigenvalues(&DenseMatrix::from_rows(vec![-2.0, 0.0, 0.0, 2.0], 2)?)?;
    let reals: Vec<f64> = signs.iter().map(|value| value.re).collect();
    assert_eq!(reals, vec![2.0, -2.0]);
    Ok(())
}

#[test]
fn two_by_two_blocks_in_closed_form() -> Result<(), Failure> {
    // Real roots of either sign of half the difference, a double root, and near cancellation.
    let cases = [
        ([4.0, 1.0, 2.0, 3.0], [5.0, 2.0]),
        ([3.0, 1.0, 2.0, 4.0], [5.0, 2.0]),
        ([1.0, 1.0, 0.0, 1.0], [1.0, 1.0]),
        ([1.0, 0.0, 1.0, 1.0], [1.0, 1.0]),
        ([1.0, 1e-9, 1e-9, 0.0], [1.0, -1e-18]),
    ];
    for (entries, wanted) in cases {
        let found = eigenvalues(&DenseMatrix::from_rows(entries.to_vec(), 2)?)?;
        let near = found.iter().zip(wanted).all(|(value, real)| {
            (value.re - real).abs() <= 1e-15 * real.abs() && value.im.abs() <= 0.0
        });
        assert!(near, "{entries:?}: {found:?}");
    }
    assert!((Complex { re: 3.0, im: -4.0 }.abs() - 5.0).abs() < 1e-15);
    Ok(())
}

#[test]
fn unusable_matrices_are_refused() -> Result<(), Failure> {
    let quantity = |entries: Vec<f64>, columns| -> Result<String, Failure> {
        match eigenvalues(&DenseMatrix::from_rows(entries, columns)?) {
            Err(EngineError::Numerical { quantity, .. }) => Ok(quantity.to_owned()),
            other => Err(format!("{other:?}").into()),
        }
    };
    let expected = "a square matrix's entry";
    assert_eq!(quantity(vec![1.0; 6], 3)?, expected);
    assert_eq!(quantity(vec![1.0, f64::NAN, 0.0, 1.0], 2)?, expected);
    assert_eq!(quantity(vec![f64::INFINITY], 1)?, expected);
    // Products of entries this large overflow, and no step helps.
    let huge = vec![
        1e300, -1e300, 1e300, 1e300, 1e300, -1e300, -1e300, 1e300, 1e300,
    ];
    let refused = eigenvalues(&DenseMatrix::from_rows(huge, 3)?);
    assert!(
        matches!(
            refused,
            Err(EngineError::Convergence { iterations, .. }) if iterations == MAX_QR_STEPS_EACH
        ),
        "{refused:?}"
    );
    Ok(())
}
