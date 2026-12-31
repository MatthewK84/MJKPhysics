//! The polars of the E63 (#21) and the SDA1075 (#102) are the committed XFOIL output: every tabulated
//! value is the converged point at its Reynolds number and angle in `xfoil/`, and the few angles
//! where no sweep converged are linear between the nearest converged neighbors.

use core::f64::consts::PI;

use mjk_aero::rotor::PolarRow;
use mjk_sim::airfoils::{e63, sda1075};

/// Every converged XFOIL point of the E63, as `sweep.sh` wrote it.
const E63: &str = include_str!("../src/airfoils/xfoil/e63_polars.txt");

/// The same for the SDA1075.
const SDA1075: &str = include_str!("../src/airfoils/xfoil/sda1075_polars.txt");

/// The SDA1075's published coordinates.
const SDA1075_DAT: &str = include_str!("../src/airfoils/xfoil/sda1075.dat");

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

/// Checks `rows` against the XFOIL output `file`, and gives how many values are its points and how
/// many are between two of them.
fn compare(file: &str, rows: &[PolarRow<'_>]) -> (usize, usize) {
    let points: Vec<Point> = file.lines().filter_map(point).collect();
    assert_eq!(
        points.len(),
        file.lines().filter(|line| !line.starts_with('#')).count()
    );
    let (mut checked, mut filled) = (0, 0);
    for row in rows {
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
            let neighbors = nearest(&points, row.reynolds, alpha_deg, -0.5).zip(nearest(
                &points,
                row.reynolds,
                alpha_deg,
                0.5,
            ));
            assert!(neighbors.is_some(), "no neighbors at {at}");
            let Some(((below_deg, below), (above_deg, above))) = neighbors else {
                continue;
            };
            let fraction = (alpha_deg - below_deg) / (above_deg - below_deg);
            let expected_lift = below.0 + (above.0 - below.0) * fraction;
            let expected_drag = below.1 + (above.1 - below.1) * fraction;
            assert!((lift - expected_lift).abs() < 1e-4, "filled lift at {at}");
            assert!((drag - expected_drag).abs() < 1e-5, "filled drag at {at}");
            filled += 1;
        }
    }
    (checked, filled)
}

#[test]
fn every_e63_value_is_the_xfoil_output_or_between_its_neighbors() {
    let (checked, filled) = compare(E63, &e63::rows());
    // The angles the module notes as filled: 1 at 20 000, 3 at 30 000, 2 at 50 000 and at
    // 75 000, 1 at 100 000 and at 200 000.
    assert_eq!(filled, 10);
    assert!(checked > 300, "{checked} checked");
}

#[test]
fn every_sda1075_value_is_the_xfoil_output_or_between_its_neighbors() {
    let (checked, filled) = compare(SDA1075, &sda1075::rows());
    // The angles the module notes as filled: 1 at 40 000, 2 at 60 000 and 1 at 80 000.
    assert_eq!((checked, filled), (424, 4));
}

#[test]
fn the_sda1075_outline_is_the_published_coordinates() {
    let published: Vec<[f64; 2]> = SDA1075_DAT
        .lines()
        .skip(1)
        .filter_map(|line| {
            let mut fields = line.split_whitespace().map(str::parse::<f64>);
            let mut next = || fields.next().and_then(Result::ok);
            Some([next()?, next()?])
        })
        .collect();
    assert_eq!(published.len(), 61);
    assert_eq!(published, sda1075::OUTLINE.to_vec());
}
