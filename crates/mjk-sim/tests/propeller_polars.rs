//! The E63 polars (#21) are the committed XFOIL output: every tabulated value is the converged
//! point at its Reynolds number and angle in `xfoil/e63_polars.txt`, and the few angles where no
//! sweep converged are linear between the nearest converged neighbors.

use core::f64::consts::PI;

use mjk_sim::validation::propeller::e63::rows;

/// Every converged XFOIL point, as `sweep.sh` wrote it.
const XFOIL: &str = include_str!("../src/validation/propeller/xfoil/e63_polars.txt");

/// A converged point: Reynolds number, angle in degrees, lift, drag.
type Point = [f64; 4];

/// One line of the XFOIL file as a point, or `None` for a comment or a malformed line.
fn point(line: &str) -> Option<Point> {
    if line.starts_with('#') {
        return None;
    }
    let mut fields = line.split_whitespace().map(str::parse::<f64>);
    let mut next = || fields.next().and_then(Result::ok);
    Some([next()?, next()?, next()?, next()?])
}

/// The lift and drag converged at `reynolds` and `alpha_deg`.
fn lookup(points: &[Point], reynolds: f64, alpha_deg: f64) -> Option<(f64, f64)> {
    points
        .iter()
        .find(|[re, alpha, _, _]| (re - reynolds).abs() < 0.5 && (alpha - alpha_deg).abs() < 0.01)
        .map(|[_, _, lift, drag]| (*lift, *drag))
}

/// The nearest converged point from `alpha_deg` in steps of `step_deg`, within four steps.
fn nearest(
    points: &[Point],
    reynolds: f64,
    alpha_deg: f64,
    step_deg: f64,
) -> Option<(f64, (f64, f64))> {
    (1..=4)
        .map(|n| alpha_deg + f64::from(n) * step_deg)
        .find_map(|at| lookup(points, reynolds, at).map(|found| (at, found)))
}

#[test]
fn every_table_value_is_the_xfoil_output_or_between_its_neighbors() {
    let points: Vec<Point> = XFOIL.lines().filter_map(point).collect();
    assert_eq!(
        points.len(),
        XFOIL.lines().filter(|line| !line.starts_with('#')).count()
    );
    let (mut checked, mut filled) = (0, 0);
    for row in rows() {
        let first_deg = (row.first_alpha_rad * 180.0 / PI * 4.0).round() / 4.0;
        assert!((row.alpha_step_rad - 0.5 * PI / 180.0).abs() < 1e-15);
        for (k, (lift, drag)) in (0..).zip(row.lift.iter().zip(row.drag)) {
            let alpha_deg = first_deg + 0.5 * f64::from(k);
            let at = format!("Re {}, {alpha_deg}°", row.reynolds);
            if let Some((xfoil_lift, xfoil_drag)) = lookup(&points, row.reynolds, alpha_deg) {
                assert!((lift - xfoil_lift).abs() < 1e-12, "lift at {at}");
                assert!((drag - xfoil_drag).abs() < 1e-12, "drag at {at}");
                checked += 1;
                continue;
            }
            let (below_deg, below) = nearest(&points, row.reynolds, alpha_deg, -0.5).unwrap();
            let (above_deg, above) = nearest(&points, row.reynolds, alpha_deg, 0.5).unwrap();
            let fraction = (alpha_deg - below_deg) / (above_deg - below_deg);
            let expected_lift = below.0 + (above.0 - below.0) * fraction;
            let expected_drag = below.1 + (above.1 - below.1) * fraction;
            assert!((lift - expected_lift).abs() < 1e-4, "filled lift at {at}");
            assert!((drag - expected_drag).abs() < 1e-5, "filled drag at {at}");
            filled += 1;
        }
    }
    // The angles the module notes as filled: 1 at 20 000, 3 at 30 000, 2 at 50 000 and at
    // 75 000, 1 at 100 000 and at 200 000.
    assert_eq!(filled, 10);
    assert!(checked > 300, "{checked} checked");
}
