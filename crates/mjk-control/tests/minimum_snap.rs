//! Minimum-snap segments (#28): the exact matrices against their definitions, the rest-to-rest
//! closed form, a segment's endpoints and derivatives, and a run's continuity, optimality, time
//! scaling and errors.

use mjk_control::multirotor::{
    AxisRun, HERMITE, Polynomial7, SNAP_COST, STOP_FACTOR, SnapError, minimum_snap,
};
use mjk_math::DenseError;

type Failure = Box<dyn std::error::Error>;

/// Uneven durations, s, for a run through four points.
const DURATIONS: [f64; 5] = [1.0, 2.5, 0.7, 1.8, 3.0];

/// The points that run passes through.
const THROUGH: [f64; 4] = [2.0, -1.0, 4.0, 3.5];

/// The run, moving at both ends.
const fn moving_run() -> AxisRun<'static> {
    AxisRun {
        start: [0.0, 0.5, -0.2, 0.1],
        end: [1.0, 0.0, 0.3, -0.4],
        through: &THROUGH,
    }
}

/// The run, at rest at both ends.
const fn resting_run() -> AxisRun<'static> {
    AxisRun {
        start: [0.0, 0.0, 0.0, 0.0],
        end: [1.0, 0.0, 0.0, 0.0],
        through: &THROUGH,
    }
}

/// `n` as a float.
fn real(n: usize) -> f64 {
    u32::try_from(n).map_or(f64::NAN, f64::from)
}

/// `j!/(j − k)!`, the factor the `k`-th derivative of `τʲ` brings; 0 for `k > j`.
fn falling(j: usize, k: usize) -> f64 {
    if k > j {
        return 0.0;
    }
    (0..k).map(|i| real(j - i)).product()
}

/// The `k`-th derivative in `τ`, at `tau`, of the polynomial with coefficients `coefficients`.
fn in_tau(coefficients: &[f64; 8], tau: f64, k: usize) -> f64 {
    coefficients
        .iter()
        .enumerate()
        .filter(|(j, _)| *j >= k)
        .map(|(j, coefficient)| coefficient * falling(j, k) * libm::pow(tau, real(j - k)))
        .sum()
}

/// `∫₀¹ τ⁽ⁱ⁻⁴⁾ τ⁽ʲ⁻⁴⁾ dτ` times the snap factors: the snap cost of the coefficients, Eq. (TRAJ-4).
fn coefficient_cost(i: usize, j: usize) -> f64 {
    if i < 4 || j < 4 {
        return 0.0;
    }
    falling(i, 4) * falling(j, 4) / real(i + j - 7)
}

/// Position, velocity, acceleration and jerk at each end of `segment`.
fn ends(segment: &Polynomial7) -> ([f64; 4], [f64; 4]) {
    let [p0, v0, a0, j0, _] = segment.derivatives(0.0);
    let [p1, v1, a1, j1, _] = segment.derivatives(segment.duration_s());
    ([p0, v0, a0, j0], [p1, v1, a1, j1])
}

/// The snap cost of `segment` from its endpoint derivatives, Eq. (TRAJ-4).
fn cost(segment: &Polynomial7) -> f64 {
    let duration = segment.duration_s();
    let (start, end) = ends(segment);
    let powers = [
        1.0,
        duration,
        duration * duration,
        duration * duration * duration,
    ];
    let scaled: Vec<f64> = start
        .iter()
        .chain(&end)
        .zip(powers.iter().cycle())
        .map(|(derivative, power)| derivative * power)
        .collect();
    let form: f64 = SNAP_COST
        .iter()
        .zip(&scaled)
        .map(|(row, left)| {
            left * row
                .iter()
                .zip(&scaled)
                .map(|(r, right)| r * right)
                .sum::<f64>()
        })
        .sum();
    form / libm::pow(duration, 7.0)
}

/// True if `found` is within `tolerance` of `expected`, relative to its size or 1.
fn near(found: f64, expected: f64, tolerance: f64) -> bool {
    (found - expected).abs() <= tolerance * expected.abs().max(1.0)
}

#[test]
fn hermite_inverts_the_endpoint_map() {
    for column in 0..8 {
        let coefficients = HERMITE.map(|row| row[column]);
        let derivatives = [0.0, 1.0].map(|tau| [0, 1, 2, 3].map(|k| in_tau(&coefficients, tau, k)));
        for (row, value) in derivatives.as_flattened().iter().enumerate() {
            let expected = if row == column { 1.0 } else { 0.0 };
            assert!(near(*value, expected, 1e-12), "{row}, {column}: {value}");
        }
    }
}

#[test]
fn the_snap_cost_is_the_integral_of_squared_snap() {
    for a in 0..8 {
        for b in 0..8 {
            let mut entry = 0.0;
            for (i, j) in (0..8).flat_map(|i| (0..8).map(move |j| (i, j))) {
                entry += HERMITE[i][a] * coefficient_cost(i, j) * HERMITE[j][b];
            }
            let tabled = SNAP_COST[a][b];
            assert!(
                near(entry, tabled, 1e-12),
                "{a}, {b}: {entry} against {tabled}"
            );
            assert_eq!(tabled.to_bits(), SNAP_COST[b][a].to_bits(), "symmetric");
        }
    }
}

#[test]
fn a_rest_to_rest_segment_is_the_septic_smoothstep() {
    let segment = Polynomial7::from_endpoints([0.0; 4], [3.0, 0.0, 0.0, 0.0], 2.0);
    let expected: [f64; 8] = [0.0, 0.0, 0.0, 0.0, 105.0, -252.0, 210.0, -60.0];
    for (found, wanted) in segment.coefficients().iter().zip(expected) {
        assert_eq!(
            (found + 0.0).to_bits(),
            wanted.to_bits(),
            "{found} against {wanted}"
        );
    }
    assert_eq!(segment.duration_s().to_bits(), 2.0_f64.to_bits());
    let peak = segment.derivatives(1.0)[1];
    assert!(near(peak, STOP_FACTOR * 3.0 / 2.0, 1e-15), "{peak}");
    assert!(near(cost(&segment), 100_800.0 * 9.0 / 128.0, 1e-12));
}

#[test]
fn a_segment_meets_its_endpoint_derivatives() {
    let start = [1.5, -0.7, 2.2, -3.1];
    let end = [-4.0, 0.9, -1.3, 5.0];
    let segment = Polynomial7::from_endpoints(start, end, 2.7);
    let (at_start, at_end) = ends(&segment);
    for k in 0..4 {
        assert!(near(at_start[k], start[k], 1e-14), "start, order {k}");
        assert!(
            near(at_end[k], end[k], 1e-12),
            "end, order {k}: {}",
            at_end[k]
        );
    }
}

#[test]
fn a_segments_derivatives_match_finite_differences() {
    let segment = Polynomial7::from_endpoints([1.5, -0.7, 2.2, -3.1], [-4.0, 0.9, -1.3, 5.0], 2.7);
    let step = 1e-5;
    for time in [0.3, 1.1, 2.4] {
        let before = segment.derivatives(time - step);
        let after = segment.derivatives(time + step);
        let at = segment.derivatives(time);
        for k in 0..4 {
            let slope = (after[k] - before[k]) / (2.0 * step);
            assert!(
                near(slope, at[k + 1], 1e-6),
                "{time} s, order {k}: {slope} against {}",
                at[k + 1]
            );
        }
    }
}

#[test]
fn a_single_rest_to_rest_run_peaks_at_its_stop_factor() -> Result<(), Failure> {
    let run = AxisRun {
        start: [0.0; 4],
        end: [10.0, 0.0, 0.0, 0.0],
        through: &[],
    };
    let segments = minimum_snap(&[4.0], &run)?;
    assert_eq!(segments.len(), 1);
    let peak = segments[0].derivatives(2.0)[1];
    assert!(near(peak, STOP_FACTOR * 10.0 / 4.0, 1e-14), "{peak}");
    Ok(())
}

#[test]
fn a_run_meets_its_ends_and_passes_through_its_points() -> Result<(), Failure> {
    let run = moving_run();
    let segments = minimum_snap(&DURATIONS, &run)?;
    assert_eq!(segments.len(), DURATIONS.len());
    let (start, _) = ends(&segments[0]);
    let (_, end) = ends(&segments[4]);
    for k in 0..4 {
        assert!(near(start[k], run.start[k], 1e-12), "start, order {k}");
        assert!(near(end[k], run.end[k], 1e-9), "end, order {k}: {}", end[k]);
    }
    for (segment, duration) in segments.iter().zip(DURATIONS) {
        assert_eq!(segment.duration_s().to_bits(), duration.to_bits());
    }
    for (segment, point) in segments[1..].iter().zip(THROUGH) {
        assert!(near(segment.derivatives(0.0)[0], point, 1e-12), "{point}");
    }
    Ok(())
}

#[test]
fn a_run_is_continuous_through_snap_at_the_points_it_passes() -> Result<(), Failure> {
    let segments = minimum_snap(&DURATIONS, &moving_run())?;
    for (index, (before, after)) in segments.iter().zip(&segments[1..]).enumerate() {
        let left = before.derivatives(before.duration_s());
        let right = after.derivatives(0.0);
        for k in 0..5 {
            assert!(
                near(left[k], right[k], 1e-9),
                "knot {}, order {k}: {} against {}",
                index + 1,
                left[k],
                right[k]
            );
        }
    }
    Ok(())
}

#[test]
fn a_run_costs_less_than_any_run_nudged_at_a_point() -> Result<(), Failure> {
    let segments = minimum_snap(&DURATIONS, &moving_run())?;
    let best: f64 = segments.iter().map(cost).sum();
    let perturbations = (1..segments.len())
        .flat_map(|knot| (1..4).map(move |order| (knot, order)))
        .flat_map(|(knot, order)| [-1e-3, 1e-3].map(|delta| (knot, order, delta)));
    for (knot, order, delta) in perturbations {
        let mut endpoints: Vec<([f64; 4], [f64; 4])> = segments.iter().map(ends).collect();
        endpoints[knot - 1].1[order] += delta;
        endpoints[knot].0[order] += delta;
        let nudged: f64 = endpoints
            .iter()
            .zip(DURATIONS)
            .map(|((start, end), duration)| {
                cost(&Polynomial7::from_endpoints(*start, *end, duration))
            })
            .sum();
        assert!(
            nudged > best,
            "knot {knot}, order {order}, {delta}: {nudged} against {best}"
        );
    }
    Ok(())
}

#[test]
fn a_run_at_rest_keeps_its_shape_when_its_durations_scale() -> Result<(), Failure> {
    let base = minimum_snap(&DURATIONS, &resting_run())?;
    for factor in [1e-3, 1e3] {
        let scaled = minimum_snap(&DURATIONS.map(|duration| duration * factor), &resting_run())?;
        for (original, stretched) in base.iter().zip(&scaled) {
            for fraction in [0.25, 0.5, 0.75] {
                let at = original.derivatives(fraction * original.duration_s());
                let stretched_at = stretched.derivatives(fraction * stretched.duration_s());
                assert!(near(stretched_at[0], at[0], 1e-10), "{factor}: position");
                assert!(
                    near(stretched_at[1] * factor, at[1], 1e-9),
                    "{factor}: velocity"
                );
            }
        }
    }
    Ok(())
}

#[test]
fn a_run_with_the_wrong_number_of_durations_is_refused() {
    let found = minimum_snap(&[1.0, 1.0], &moving_run());
    assert_eq!(
        found,
        Err(SnapError::Segments {
            durations: 2,
            through: 4
        })
    );
    let error = SnapError::Segments {
        durations: 2,
        through: 4,
    };
    assert_eq!(
        error.to_string(),
        "2 durations for a run through 4 points: it needs 5"
    );
}

#[test]
fn a_duration_that_is_not_positive_and_finite_is_refused() {
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let mut durations = DURATIONS;
        durations[3] = bad;
        let found = minimum_snap(&durations, &moving_run());
        assert_eq!(found, Err(SnapError::Duration { index: 3 }), "{bad}");
    }
    let error = SnapError::Duration { index: 3 };
    assert_eq!(
        error.to_string(),
        "segment 3's duration is not positive and finite"
    );
    let solver = SnapError::Solver(DenseError::NotPositiveDefinite { column: 2 });
    assert_eq!(
        solver.to_string(),
        "the minimum-snap system: not positive definite: the pivot of column 2 is not positive"
    );
}

#[test]
fn a_nan_point_passes_through_to_the_segments() -> Result<(), Failure> {
    let through = [2.0, f64::NAN, 4.0, 3.5];
    let run = AxisRun {
        through: &through,
        ..moving_run()
    };
    let segments = minimum_snap(&DURATIONS, &run)?;
    assert!(segments[2].derivatives(0.0)[0].is_nan());
    assert!(
        segments
            .iter()
            .all(|segment| segment.duration_s().is_finite())
    );
    Ok(())
}
