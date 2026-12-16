//! Control allocation (#25): for quad X, quad +, hexa X and octo X layouts built from geometry,
//! an unsaturated request is produced exactly; a saturated one keeps roll and pitch before yaw
//! and yaw before the collective, within every rotor's limits; and every refusal is named.

use core::f64::consts::PI;

use mjk_control::allocation::{
    AllocationError, Effectiveness, MAX_ROTORS, RotorGeometry, Turning, Wrench,
};
use mjk_math::Vec3;

const ARM_M: f64 = 0.225;
const TORQUE_RATIO_M: f64 = 0.015;
const MAX_N: f64 = 6.0;

/// A layout of `count` rotors on a circle, the first at `first_deg` from the nose, spins
/// alternating from counterclockwise.
fn ring(count: usize, first_deg: f64) -> Vec<RotorGeometry> {
    let step = 360.0 / f64::from(u32::try_from(count).unwrap_or(1));
    (0..count)
        .map(|index| {
            let k = f64::from(u32::try_from(index).unwrap_or(0));
            let angle = (first_deg + k * step) * PI / 180.0;
            let turning = if index % 2 == 0 {
                Turning::CounterClockwise
            } else {
                Turning::Clockwise
            };
            RotorGeometry {
                hub_b: Vec3::new(ARM_M * libm::cos(angle), ARM_M * libm::sin(angle), -0.03),
                axis_b: Vec3::new(0.0, 0.0, -1.0),
                turning,
                torque_ratio_m: TORQUE_RATIO_M,
            }
        })
        .collect()
}

/// Quad X, quad +, hexa X and octo X.
fn layouts() -> Vec<(&'static str, Vec<RotorGeometry>)> {
    vec![
        ("quad X", ring(4, 45.0)),
        ("quad +", ring(4, 0.0)),
        ("hexa X", ring(6, 30.0)),
        ("octo X", ring(8, 22.5)),
    ]
}

fn build(rotors: &[RotorGeometry]) -> Result<Effectiveness, AllocationError> {
    Effectiveness::new(rotors)
}

fn same(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs().max(1.0)
}

fn same_wrench(a: Wrench, b: Wrench, tolerance: f64) -> bool {
    a.to_array()
        .into_iter()
        .zip(b.to_array())
        .all(|(x, y)| same(x, y, tolerance))
}

/// A repeatable number in [0, 1) from `seed`.
fn uniform(seed: u32) -> f64 {
    let x = libm::sin(f64::from(seed) * 12.9898) * 43_758.545_3;
    x - x.floor()
}

/// Entry `(row, col)` of `B·B⁺`.
fn product(effectiveness: &Effectiveness, row: usize, col: usize) -> f64 {
    let matrix = effectiveness.matrix();
    let values = matrix.get(row).copied().unwrap_or_default();
    values
        .iter()
        .zip(effectiveness.inverse())
        .map(|(b, inv)| b * inv.get(col).copied().unwrap_or(f64::NAN))
        .sum()
}

#[test]
fn the_pseudo_inverse_is_a_right_inverse() -> Result<(), AllocationError> {
    for (name, rotors) in layouts() {
        let effectiveness = build(&rotors)?;
        for (row, col) in (0..4).flat_map(|row| (0..4).map(move |col| (row, col))) {
            let value = product(&effectiveness, row, col);
            let wanted = if row == col { 1.0 } else { 0.0 };
            assert!(same(value, wanted, 1e-12), "{name} ({row}, {col}): {value}");
        }
    }
    Ok(())
}

/// Five rotors at uneven places, tilted a little, with different torque ratios: their
/// effectiveness has no symmetry, so `B·Bᵀ` is full rather than diagonal.
fn uneven() -> Vec<RotorGeometry> {
    let places = [
        (
            [0.21, 0.18, -0.02],
            [0.05, -0.03],
            Turning::CounterClockwise,
            0.012,
        ),
        (
            [-0.17, 0.24, -0.05],
            [-0.04, 0.02],
            Turning::Clockwise,
            0.018,
        ),
        (
            [-0.20, -0.19, -0.01],
            [0.02, 0.06],
            Turning::CounterClockwise,
            0.015,
        ),
        (
            [0.23, -0.15, -0.04],
            [-0.03, -0.05],
            Turning::Clockwise,
            0.011,
        ),
        (
            [0.02, -0.01, -0.03],
            [0.07, 0.01],
            Turning::Clockwise,
            0.020,
        ),
    ];
    places
        .into_iter()
        .map(|(hub, [x, y], turning, torque_ratio_m)| RotorGeometry {
            hub_b: Vec3::from_array(hub),
            axis_b: Vec3::new(x, y, -1.0) / libm::sqrt(x * x + y * y + 1.0),
            turning,
            torque_ratio_m,
        })
        .collect()
}

#[test]
fn the_pseudo_inverse_of_an_uneven_layout_is_a_right_inverse() -> Result<(), AllocationError> {
    let effectiveness = build(&uneven())?;
    let gram_01: f64 = effectiveness
        .matrix()
        .first()
        .copied()
        .unwrap_or_default()
        .iter()
        .zip(effectiveness.matrix().get(1).copied().unwrap_or_default())
        .map(|(a, b)| a * b)
        .sum();
    assert!(gram_01.abs() > 1e-3, "{gram_01}");
    for (row, col) in (0..4).flat_map(|row| (0..4).map(move |col| (row, col))) {
        let value = product(&effectiveness, row, col);
        let wanted = if row == col { 1.0 } else { 0.0 };
        assert!(same(value, wanted, 1e-12), "({row}, {col}): {value}");
    }
    Ok(())
}

/// A quad X with arms of 1 km and the torque ratio `torque_ratio_m`.
fn giant(torque_ratio_m: f64) -> Vec<RotorGeometry> {
    ring(4, 45.0)
        .into_iter()
        .map(|rotor| RotorGeometry {
            hub_b: rotor.hub_b * (1000.0 / ARM_M),
            torque_ratio_m,
            ..rotor
        })
        .collect()
}

#[test]
fn the_rank_test_is_relative_to_the_strongest_axis() {
    // Roll and pitch weigh about 2·10⁶ in B·Bᵀ. Yaw at 4·10⁻⁶ is below 10⁻⁹ of that and refused;
    // yaw at 4·10⁻² is above it and kept.
    assert_eq!(Effectiveness::new(&giant(1e-3)), Err(AllocationError::Rank));
    assert!(Effectiveness::new(&giant(0.1)).is_ok());
}

#[test]
fn hover_shares_the_thrust_equally() -> Result<(), AllocationError> {
    for (name, rotors) in layouts() {
        let effectiveness = build(&rotors)?;
        let limits = vec![MAX_N; rotors.len()];
        let n = f64::from(u32::try_from(rotors.len()).unwrap_or(1));
        let request = Wrench {
            thrust_n: 2.0 * n,
            moment_b: Vec3::zero(),
        };
        let allocation = effectiveness.allocate(request, &limits)?;
        for thrust in allocation.thrust_n.iter().take(rotors.len()) {
            assert!(same(*thrust, 2.0, 1e-12), "{name}: {thrust}");
        }
        let unused = allocation.thrust_n.get(rotors.len()..).unwrap_or_default();
        assert!(unused.iter().all(|thrust| thrust.abs() < 1e-300));
        assert!(!allocation.saturated, "{name}");
    }
    Ok(())
}

#[test]
fn an_unsaturated_request_is_produced_exactly() -> Result<(), AllocationError> {
    for (name, rotors) in layouts() {
        let effectiveness = build(&rotors)?;
        let limits = vec![MAX_N; rotors.len()];
        for case in 0..200 {
            let mut thrusts = [0.0; MAX_ROTORS];
            for (index, thrust) in thrusts.iter_mut().take(rotors.len()).enumerate() {
                let seed = case * 16 + u32::try_from(index).unwrap_or(0) + 1;
                *thrust = MAX_N * (0.4 + 0.2 * uniform(seed));
            }
            let request = effectiveness.wrench(&thrusts);
            let allocation = effectiveness.allocate(request, &limits)?;
            assert!(!allocation.saturated, "{name} case {case}");
            assert!(same(allocation.roll_pitch_scale, 1.0, 0.0), "{name}");
            assert!(same(allocation.yaw_scale, 1.0, 0.0), "{name}");
            assert!(
                same_wrench(allocation.achieved, request, 1e-12),
                "{name} case {case}: {:?} vs {request:?}",
                allocation.achieved
            );
            let unconstrained = effectiveness.unconstrained(request);
            let pairs = allocation.thrust_n.iter().zip(unconstrained);
            assert!(pairs.into_iter().all(|(a, b)| same(*a, b, 1e-12)), "{name}");
        }
    }
    Ok(())
}

fn within_limits(thrust_n: &[f64], count: usize) -> bool {
    thrust_n
        .iter()
        .take(count)
        .all(|thrust| (0.0..=MAX_N).contains(thrust))
}

#[test]
fn too_much_yaw_is_cut_before_roll_and_pitch() -> Result<(), AllocationError> {
    for (name, rotors) in layouts() {
        let effectiveness = build(&rotors)?;
        let limits = vec![MAX_N; rotors.len()];
        let n = f64::from(u32::try_from(rotors.len()).unwrap_or(1));
        let request = Wrench {
            thrust_n: 0.5 * MAX_N * n,
            moment_b: Vec3::new(0.3, -0.2, 2.0),
        };
        let allocation = effectiveness.allocate(request, &limits)?;
        let achieved = allocation.achieved.moment_b;
        assert!(allocation.saturated, "{name}");
        assert!(same(allocation.roll_pitch_scale, 1.0, 0.0), "{name}");
        assert!(
            allocation.yaw_scale > 0.0 && allocation.yaw_scale < 1.0,
            "{name}"
        );
        assert!(
            same(achieved.x, 0.3, 1e-12) && same(achieved.y, -0.2, 1e-12),
            "{name}"
        );
        assert!(
            same(achieved.z, 2.0 * allocation.yaw_scale, 1e-12),
            "{name}"
        );
        assert!(within_limits(&allocation.thrust_n, rotors.len()), "{name}");
        assert!(
            touches_both_limits(&allocation.thrust_n, rotors.len()),
            "{name}"
        );
    }
    Ok(())
}

/// True if some rotor is at zero and another at its maximum: no more of the reduced component
/// would fit.
fn touches_both_limits(thrust_n: &[f64], count: usize) -> bool {
    let used = thrust_n.get(..count).unwrap_or_default();
    let low = used.iter().copied().fold(f64::INFINITY, f64::min);
    let high = used.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    low.abs() < 1e-9 && (high - MAX_N).abs() < 1e-9
}

#[test]
fn too_much_roll_and_pitch_keep_their_direction_and_yaw_takes_what_is_left()
-> Result<(), AllocationError> {
    for (name, rotors) in layouts() {
        let effectiveness = build(&rotors)?;
        let limits = vec![MAX_N; rotors.len()];
        let request = Wrench {
            thrust_n: 10.0,
            moment_b: Vec3::new(8.0, 4.0, 0.5),
        };
        let allocation = effectiveness.allocate(request, &limits)?;
        let achieved = allocation.achieved.moment_b;
        let scale = allocation.roll_pitch_scale;
        assert!(scale > 0.0 && scale < 1.0, "{name}: {scale}");
        assert!(same(achieved.x, 8.0 * scale, 1e-12), "{name}");
        assert!(same(achieved.y, 4.0 * scale, 1e-12), "{name}");
        assert!(
            same(achieved.z, 0.5 * allocation.yaw_scale, 1e-12),
            "{name}"
        );
        assert!((0.0..1.0).contains(&allocation.yaw_scale), "{name}");
        assert!(within_limits(&allocation.thrust_n, rotors.len()), "{name}");
        assert!(
            touches_both_limits(&allocation.thrust_n, rotors.len()),
            "{name}"
        );
    }
    Ok(())
}

#[test]
fn the_collective_gives_way_last() -> Result<(), AllocationError> {
    for (name, rotors) in layouts() {
        let effectiveness = build(&rotors)?;
        let limits = vec![MAX_N; rotors.len()];
        let n = f64::from(u32::try_from(rotors.len()).unwrap_or(1));
        let moment = Vec3::new(0.2, 0.1, -0.05);
        let high = Wrench {
            thrust_n: 2.0 * MAX_N * n,
            moment_b: moment,
        };
        let full = effectiveness.allocate(high, &limits)?;
        assert!(
            full.saturated && same(full.roll_pitch_scale, 1.0, 0.0),
            "{name}"
        );
        assert!(same(full.yaw_scale, 1.0, 0.0), "{name}");
        assert!(same_wrench(
            Wrench {
                thrust_n: 0.0,
                moment_b: full.achieved.moment_b
            },
            Wrench {
                thrust_n: 0.0,
                moment_b: moment
            },
            1e-12
        ));
        assert!(full.achieved.thrust_n < high.thrust_n, "{name}");
        let used = full.thrust_n.get(..rotors.len()).unwrap_or_default();
        assert!(
            used.iter().any(|t| (t - MAX_N).abs() < 1e-9),
            "{name}: {used:?}"
        );
        let low = Wrench {
            thrust_n: -5.0,
            moment_b: moment,
        };
        let idle = effectiveness.allocate(low, &limits)?;
        assert!(idle.saturated, "{name}");
        let lowest = idle.thrust_n.get(..rotors.len()).unwrap_or_default();
        assert!(lowest.iter().any(|t| t.abs() < 1e-9), "{name}: {lowest:?}");
        assert!(within_limits(&idle.thrust_n, rotors.len()), "{name}");
        assert!(same(idle.achieved.moment_b.x, 0.2, 1e-12), "{name}");
    }
    Ok(())
}

#[test]
fn zero_limits_give_zero_thrust() -> Result<(), AllocationError> {
    let rotors = ring(4, 45.0);
    let effectiveness = build(&rotors)?;
    let request = Wrench {
        thrust_n: 5.0,
        moment_b: Vec3::new(1.0, 1.0, 1.0),
    };
    let allocation = effectiveness.allocate(request, &[0.0; 4])?;
    assert!(allocation.thrust_n.iter().all(|t| t.abs() < 1e-300));
    assert!(allocation.roll_pitch_scale.abs() < 1e-300 && allocation.yaw_scale.abs() < 1e-300);
    Ok(())
}

#[test]
fn a_cut_moment_is_reported_even_when_the_thrust_is_met() -> Result<(), AllocationError> {
    // With zero limits a zero thrust is met exactly, so only the moment scales can report the cut.
    let effectiveness = build(&ring(4, 45.0))?;
    let ask = |x: f64, z: f64| Wrench {
        thrust_n: 0.0,
        moment_b: Vec3::new(x, 0.0, z),
    };
    let nothing = effectiveness.allocate(ask(0.0, 0.0), &[0.0; 4])?;
    assert!(!nothing.saturated);
    let roll = effectiveness.allocate(ask(1.0, 0.0), &[0.0; 4])?;
    assert!(roll.saturated);
    assert!(roll.roll_pitch_scale.abs() < 1e-300 && same(roll.yaw_scale, 1.0, 0.0));
    let yaw = effectiveness.allocate(ask(0.0, 1.0), &[0.0; 4])?;
    assert!(yaw.saturated);
    assert!(same(yaw.roll_pitch_scale, 1.0, 0.0) && yaw.yaw_scale.abs() < 1e-300);
    Ok(())
}

fn rotor(hub: [f64; 3], axis: [f64; 3], turning: Turning) -> RotorGeometry {
    RotorGeometry {
        hub_b: Vec3::from_array(hub),
        axis_b: Vec3::from_array(axis),
        turning,
        torque_ratio_m: TORQUE_RATIO_M,
    }
}

#[test]
fn every_refusal_is_named() {
    assert_eq!(
        Effectiveness::new(&[]),
        Err(AllocationError::RotorCount { rotors: 0 })
    );
    let nine = ring(8, 0.0)
        .into_iter()
        .chain(ring(1, 0.0))
        .collect::<Vec<_>>();
    assert_eq!(
        Effectiveness::new(&nine),
        Err(AllocationError::RotorCount { rotors: 9 })
    );
    let mut bad = ring(4, 45.0);
    if let Some(rotor) = bad.get_mut(2) {
        rotor.torque_ratio_m = f64::NAN;
    }
    assert_eq!(
        Effectiveness::new(&bad),
        Err(AllocationError::Geometry { index: 2 })
    );
    let same_spin: Vec<RotorGeometry> = ring(4, 45.0)
        .into_iter()
        .map(|rotor| RotorGeometry {
            turning: Turning::Clockwise,
            ..rotor
        })
        .collect();
    assert_eq!(Effectiveness::new(&same_spin), Err(AllocationError::Rank));
    let mut pusher = ring(4, 45.0);
    pusher.push(rotor([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], Turning::Clockwise));
    assert_eq!(
        Effectiveness::new(&pusher),
        Err(AllocationError::Collective { index: 4 })
    );
}

#[test]
fn bad_limits_and_requests_are_refused() -> Result<(), AllocationError> {
    let effectiveness = build(&ring(4, 45.0))?;
    let hover = Wrench {
        thrust_n: 10.0,
        moment_b: Vec3::zero(),
    };
    assert_eq!(
        effectiveness.allocate(hover, &[MAX_N; 3]),
        Err(AllocationError::Limits {
            expected: 4,
            found: 3
        })
    );
    for limit in [-1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(
            effectiveness.allocate(hover, &[MAX_N, limit, MAX_N, MAX_N]),
            Err(AllocationError::Limit { index: 1 })
        );
    }
    let lost = Wrench {
        thrust_n: f64::NAN,
        moment_b: Vec3::zero(),
    };
    assert_eq!(
        effectiveness.allocate(lost, &[MAX_N; 4]),
        Err(AllocationError::Request)
    );
    Ok(())
}

#[test]
fn every_refusal_reads_plainly() {
    let messages = [
        (
            AllocationError::RotorCount { rotors: 9 },
            "an allocation has 1 to 8 rotors; found 9",
        ),
        (
            AllocationError::Geometry { index: 2 },
            "rotor 2 needs a finite hub, axis and torque ratio",
        ),
        (
            AllocationError::Rank,
            "the rotors cannot produce thrust, roll, pitch and yaw independently",
        ),
        (
            AllocationError::Collective { index: 4 },
            "more collective thrust would not raise rotor 4's thrust",
        ),
        (
            AllocationError::Limits {
                expected: 4,
                found: 3,
            },
            "expected 4 maximum thrusts; found 3",
        ),
        (
            AllocationError::Limit { index: 1 },
            "rotor 1's maximum thrust must be finite and not negative",
        ),
        (
            AllocationError::Request,
            "the requested wrench must be finite",
        ),
    ];
    for (error, wanted) in messages {
        assert_eq!(error.to_string(), wanted);
    }
}

#[test]
fn the_columns_follow_the_geometry() -> Result<(), AllocationError> {
    let rotors = ring(4, 45.0);
    let effectiveness = build(&rotors)?;
    let matrix = effectiveness.matrix();
    let front_right = matrix.map(|row| row.first().copied().unwrap_or(f64::NAN));
    let arm = ARM_M / 2.0_f64.sqrt();
    let wanted = [1.0, -arm, arm, TORQUE_RATIO_M];
    for (value, expected) in front_right.into_iter().zip(wanted) {
        assert!(same(value, expected, 1e-12), "{front_right:?}");
    }
    assert_eq!(effectiveness.rotors(), 4);
    Ok(())
}
