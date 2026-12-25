//! The damped least-squares solver (#47) on problems worked out by hand: the damping of a step,
//! how it grows and falls, the limits, and what is refused.

use std::cell::RefCell;

use mjk_core::EngineError;
use mjk_sim::analysis::{MAX_ITERATIONS, Search, least_squares};

type Failure = Box<dyn std::error::Error>;

/// True if `found` has a point within 1e-9 of `wanted`. The points beside others, for the
/// derivatives, are 1e-5 away.
fn visited(found: &RefCell<Vec<Vec<f64>>>, wanted: &[f64]) -> bool {
    let near = |point: &Vec<f64>| {
        let gaps = point.iter().zip(wanted);
        gaps.map(|(one, other)| (one - other).abs())
            .fold(0.0, f64::max)
            < 1e-9
    };
    found.borrow().iter().any(near)
}

/// From 3, a plain Newton step for the arctangent goes to −9.5, and the next ones ever farther.
#[test]
fn a_step_that_does_not_help_is_taken_shorter() -> Result<(), Failure> {
    let points = RefCell::new(Vec::new());
    let function = |at: &[f64]| {
        points.borrow_mut().push(at.to_vec());
        Some(vec![libm::atan(*at.first()?)])
    };
    let search = Search {
        name: "arctangent",
        first: &[3.0],
        scales: &[1.0],
        lowest: &[-100.0],
        highest: &[100.0],
    };
    let (at, steps) = least_squares(function, &search)?;
    assert!(at.iter().all(|value| value.abs() < 1e-11), "{at:?}");
    // The arctangent of 3 over its slope there, 1/10.
    let plain = 10.0 * libm::atan(3.0);
    let after = |damping: f64| 3.0 - plain / (1.0 + damping);
    for damping in [1e-3, 1e-2, 0.1, 1.0, 10.0] {
        assert!(visited(&points, &[after(damping)]), "{damping}");
    }
    assert!(!visited(&points, &[after(100.0)]));
    // The last of them helped, so the next step has a tenth of its damping.
    let from = after(10.0);
    let next = from - libm::atan(from) * (1.0 + from * from) / 2.0;
    assert!(visited(&points, &[next]), "{next}");
    assert!((10..=20).contains(&steps), "{steps}");
    Ok(())
}

/// Two straight lines: x + y = 3 and y = 1.
fn lines(at: &[f64]) -> Option<Vec<f64>> {
    let [x, y] = at else { return None };
    Some(vec![x + y - 3.0, y - 1.0])
}

#[test]
fn damping_is_a_share_of_the_diagonal() -> Result<(), Failure> {
    let points = RefCell::new(Vec::new());
    let function = |at: &[f64]| {
        points.borrow_mut().push(at.to_vec());
        lines(at)
    };
    let search = Search {
        name: "lines",
        first: &[0.0, 0.0],
        scales: &[1.0, 1.0],
        lowest: &[-9.0, -9.0],
        highest: &[9.0, 9.0],
    };
    let (at, _) = least_squares(function, &search)?;
    let [x, y] = at.as_slice() else {
        return Err("two unknowns".into());
    };
    assert!((x - 2.0).abs() < 1e-10 && (y - 1.0).abs() < 1e-10, "{at:?}");
    // The first step solves [[g, 1], [1, 2g]] (x, y) = (3, 4) with g = 1.001.
    let (grown, size) = (1.001, 2.0 * 1.001 * 1.001 - 1.0);
    let first = [(6.0 * grown - 4.0) / size, (4.0 * grown - 3.0) / size];
    assert!(visited(&points, &first), "{first:?}");
    Ok(())
}

#[test]
fn a_solution_beyond_the_limits_is_not_found() {
    let search = Search {
        name: "lines",
        first: &[0.0, 0.0],
        scales: &[1.0, 1.0],
        lowest: &[0.0, 0.0],
        highest: &[1.5, 9.0],
    };
    let found = least_squares(lines, &search);
    let Err(EngineError::Convergence {
        solver,
        iterations,
        residual,
    }) = found
    else {
        assert!(found.is_err(), "{found:?}");
        return;
    };
    assert_eq!((solver, iterations), ("lines", MAX_ITERATIONS));
    // x stays at 1.5, so the lines miss each other by a half in all.
    assert!((0.2..=0.5).contains(&residual), "{residual}");
}

#[test]
fn a_function_without_a_result_is_refused() {
    let search = Search {
        name: "nothing",
        first: &[1.0],
        scales: &[1.0],
        lowest: &[0.0],
        highest: &[2.0],
    };
    let found = least_squares(|_| None, &search);
    let named = matches!(
        found,
        Err(EngineError::Numerical {
            quantity: "nothing",
            ..
        })
    );
    assert!(named, "{found:?}");
}
