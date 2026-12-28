//! Missions flown as minimum-snap trajectories (#28): each primitive's points and stops, the
//! timing rule, continuity across pieces, an orbit's circle, sampling outside the trajectory,
//! the follow mode, and the errors.

use mjk_control::multirotor::{
    FlatOutput, MAX_POINTS, MIN_SEGMENT_S, Mode, Primitive, STOP_FACTOR, Setpoint, Trajectory,
    TrajectoryError, YAW_RATE_RAD_S,
};
use mjk_math::{Vec3, World};

type Failure = Box<dyn std::error::Error>;

/// The cruise speed every test plans for, m/s.
const CRUISE: f64 = 2.0;

/// The heading every test starts at, rad.
const YAW: f64 = 0.3;

/// Where every test starts unless it says otherwise: 10 m up.
const fn origin() -> Vec3<World> {
    Vec3::new(0.0, 0.0, -10.0)
}

/// `mission` from rest at the origin.
fn plan(mission: &[Primitive]) -> Result<Trajectory, TrajectoryError> {
    Trajectory::plan(origin(), YAW, mission, CRUISE)
}

/// A waypoint at `position_m`, keeping the heading.
const fn waypoint(position_m: Vec3<World>, stop: bool) -> Primitive {
    Primitive::Waypoint {
        position_m,
        yaw_rad: None,
        stop,
    }
}

/// True if `found` is within `tolerance` of `expected`.
fn near(found: f64, expected: f64, tolerance: f64) -> bool {
    (found - expected).abs() <= tolerance
}

/// True if two vectors are within `tolerance` of each other.
fn near_vec(found: Vec3<World>, expected: Vec3<World>, tolerance: f64) -> bool {
    (found - expected).norm() <= tolerance
}

/// The largest gap, over `samples` times across `trajectory`, between each of velocity,
/// acceleration and jerk and the central difference of the one below it.
fn largest_difference_gap(trajectory: &Trajectory, samples: u32) -> f64 {
    let step = 1e-5;
    (1..samples)
        .map(|i| trajectory.duration_s() * f64::from(i) / f64::from(samples))
        .map(|time| {
            let before = trajectory.sample(time - step);
            let after = trajectory.sample(time + step);
            let at = trajectory.sample(time);
            let slope = |low: Vec3<World>, high: Vec3<World>| (high - low) / (2.0 * step);
            let velocity = slope(before.position_m, after.position_m) - at.velocity_m_s;
            let acceleration =
                slope(before.velocity_m_s, after.velocity_m_s) - at.acceleration_m_s2;
            let jerk = slope(before.acceleration_m_s2, after.acceleration_m_s2) - at.jerk_m_s3;
            velocity.norm().max(acceleration.norm()).max(jerk.norm())
        })
        .fold(0.0, f64::max)
}

#[test]
fn an_empty_mission_rests_at_its_start() -> Result<(), Failure> {
    let trajectory = plan(&[])?;
    assert_eq!(trajectory.segments(), 0);
    assert_eq!(trajectory.duration_s().to_bits(), 0.0_f64.to_bits());
    let rest = FlatOutput::hold(origin(), YAW);
    for time in [-1.0, 0.0, 5.0] {
        assert_eq!(trajectory.sample(time), rest, "{time} s");
    }
    assert_eq!(trajectory.end(), rest);
    Ok(())
}

#[test]
fn a_takeoff_climbs_straight_up_peaking_at_the_cruise_speed() -> Result<(), Failure> {
    let ground = Vec3::new(1.0, 2.0, 0.0);
    let takeoff = [Primitive::Takeoff { altitude_m: 10.0 }];
    let trajectory = Trajectory::plan(ground, YAW, &takeoff, CRUISE)?;
    assert_eq!(trajectory.segments(), 1);
    let duration = trajectory.duration_s();
    assert!(
        near(duration, STOP_FACTOR * 10.0 / CRUISE, 1e-12),
        "{duration}"
    );
    let middle = trajectory.sample(duration / 2.0);
    let climbing = Vec3::new(0.0, 0.0, -CRUISE);
    assert!(near_vec(middle.velocity_m_s, climbing, 1e-9), "{middle:?}");
    assert!(near_vec(middle.position_m, Vec3::new(1.0, 2.0, -5.0), 1e-9));
    assert_eq!(
        trajectory.end(),
        FlatOutput::hold(Vec3::new(1.0, 2.0, -10.0), YAW)
    );
    Ok(())
}

#[test]
fn a_landing_descends_straight_to_the_ground() -> Result<(), Failure> {
    let trajectory = plan(&[Primitive::Land])?;
    assert_eq!(trajectory.end(), FlatOutput::hold(Vec3::zero(), YAW));
    let duration = trajectory.duration_s();
    assert!(
        near(duration, STOP_FACTOR * 10.0 / CRUISE, 1e-12),
        "{duration}"
    );
    let at_end = trajectory.sample(duration * (1.0 - 1e-9));
    assert!(near_vec(at_end.position_m, Vec3::zero(), 1e-9));
    Ok(())
}

/// Over a slope, takeoff and landing measure from the ground below the vehicle.
#[test]
fn a_slope_moves_takeoffs_and_landings_with_the_ground() -> Result<(), Failure> {
    let start = Vec3::new(0.0, 0.0, 0.0);
    let there = Vec3::new(20.0, -10.0, -30.0);
    let mission = [
        Primitive::Takeoff { altitude_m: 5.0 },
        waypoint(there, true),
        Primitive::Takeoff { altitude_m: 7.0 },
        Primitive::Land,
    ];
    // The ground rises 0.5 m for each meter north and 0.25 m for each meter east.
    let trajectory = Trajectory::plan_over(
        |[north, east]| 0.5 * north + 0.25 * east,
        start,
        YAW,
        &mission,
        CRUISE,
    )?;
    let landed = Vec3::new(20.0, -10.0, -7.5);
    assert!(near_vec(trajectory.end().position_m, landed, 1e-12));
    let descent_s = trajectory.last_leg_s();
    let above = trajectory.sample(descent_s).position_m;
    assert!(
        near_vec(above, Vec3::new(20.0, -10.0, -14.5), 1e-9),
        "{above:?}"
    );
    let leg_s = STOP_FACTOR * 7.0 / CRUISE;
    assert!(near(trajectory.duration_s() - descent_s, leg_s, 1e-9));
    assert!(near(
        Trajectory::plan(start, YAW, &[], CRUISE)?.last_leg_s(),
        0.0,
        0.0
    ));
    Ok(())
}

/// Where there is no ground, a mission can fly over but neither take off nor land.
#[test]
fn takeoffs_and_landings_need_ground() {
    let away = waypoint(Vec3::new(20.0, 0.0, -5.0), true);
    let cliff = |mission: &[Primitive]| {
        let height_m = |[north, _]: [f64; 2]| if north > 10.0 { f64::NEG_INFINITY } else { 0.0 };
        Trajectory::plan_over(height_m, Vec3::zero(), YAW, mission, CRUISE)
    };
    assert!(cliff(&[Primitive::Takeoff { altitude_m: 5.0 }, away]).is_ok());
    let reason = "there is no ground below it";
    let refused = TrajectoryError::Primitive { index: 1, reason };
    for last in [Primitive::Land, Primitive::Takeoff { altitude_m: 7.0 }] {
        assert_eq!(cliff(&[away, last]), Err(refused.clone()));
    }
}

#[test]
fn a_hold_stops_and_waits_in_place() -> Result<(), Failure> {
    let first = Vec3::new(10.0, 0.0, -10.0);
    let mission = [
        waypoint(first, false),
        Primitive::Hold { duration_s: 3.0 },
        waypoint(Vec3::new(10.0, 10.0, -10.0), true),
    ];
    let trajectory = plan(&mission)?;
    assert_eq!(trajectory.segments(), 2);
    let leg = STOP_FACTOR * 10.0 / CRUISE;
    assert!(near(trajectory.duration_s(), 2.0 * leg + 3.0, 1e-12));
    let rest = FlatOutput::hold(first, YAW);
    for time in [leg, leg + 1.5, leg + 2.999] {
        assert_eq!(trajectory.sample(time), rest, "{time} s");
    }
    let arriving = trajectory.sample(leg * (1.0 - 1e-9));
    assert!(near_vec(arriving.position_m, first, 1e-9));
    Ok(())
}

#[test]
fn a_hold_at_the_start_or_the_end_waits_there() -> Result<(), Failure> {
    let waiting = plan(&[Primitive::Hold { duration_s: 2.0 }])?;
    assert_eq!(waiting.segments(), 0);
    assert_eq!(waiting.duration_s().to_bits(), 2.0_f64.to_bits());
    assert_eq!(waiting.sample(1.0), FlatOutput::hold(origin(), YAW));
    let north = Vec3::new(10.0, 0.0, -10.0);
    let mission = [waypoint(north, false), Primitive::Hold { duration_s: 2.0 }];
    let trajectory = plan(&mission)?;
    let leg = STOP_FACTOR * 10.0 / CRUISE;
    assert!(near(trajectory.duration_s(), leg + 2.0, 1e-12));
    assert_eq!(trajectory.sample(leg + 1.0), FlatOutput::hold(north, YAW));
    Ok(())
}

#[test]
fn takeoff_and_landing_stop_even_after_a_point_flown_through() -> Result<(), Failure> {
    let north = Vec3::new(10.0, 0.0, -10.0);
    // Each leg is 10 m with one end at rest, so both take the one-stop time.
    let leg = (1.0 + (STOP_FACTOR - 1.0) / 2.0) * 10.0 / CRUISE;
    for (last, height) in [
        (Primitive::Takeoff { altitude_m: 20.0 }, -20.0),
        (Primitive::Land, 0.0),
    ] {
        let mission = [waypoint(north, false), last, waypoint(origin(), true)];
        let trajectory = plan(&mission)?;
        let there = trajectory.sample(2.0 * leg);
        let stopped = FlatOutput::hold(Vec3::new(10.0, 0.0, height), YAW);
        assert!(
            near_vec(there.position_m, stopped.position_m, 1e-9),
            "{last:?}: {there:?}"
        );
        assert!(there.velocity_m_s.norm() < 1e-9, "{last:?}: {there:?}");
    }
    Ok(())
}

#[test]
fn a_holds_wait_stays_at_its_own_point() -> Result<(), Failure> {
    let wait = Primitive::Hold { duration_s: 3.0 };
    let climb = STOP_FACTOR * 10.0 / CRUISE;
    let takeoff = plan(&[wait, Primitive::Takeoff { altitude_m: 20.0 }])?;
    assert!(near(takeoff.duration_s(), 3.0 + climb, 1e-12));
    let circle = Primitive::Orbit {
        center_m: origin(),
        radius_m: 10.0,
        turns: 1.0,
    };
    let orbit_alone = plan(&[circle])?.duration_s();
    let orbit_after = plan(&[wait, circle])?.duration_s();
    assert!(
        near(orbit_after, orbit_alone + 3.0, 1e-9),
        "{orbit_after} against {orbit_alone}"
    );
    Ok(())
}

#[test]
fn a_waypoint_passed_through_is_flown_through_at_speed() -> Result<(), Failure> {
    let first = Vec3::new(10.0, 0.0, -10.0);
    let mission = [
        waypoint(first, false),
        waypoint(Vec3::new(10.0, 10.0, -10.0), true),
    ];
    let trajectory = plan(&mission)?;
    assert_eq!(trajectory.segments(), 2);
    let leg = (1.0 + (STOP_FACTOR - 1.0) / 2.0) * 10.0 / CRUISE;
    assert!(near(trajectory.duration_s(), 2.0 * leg, 1e-12));
    let passing = trajectory.sample(leg);
    assert!(near_vec(passing.position_m, first, 1e-9), "{passing:?}");
    assert!(passing.velocity_m_s.norm() > 0.5 * CRUISE, "{passing:?}");
    Ok(())
}

#[test]
fn a_turn_in_place_is_timed_by_the_yaw_rate_the_short_way_round() -> Result<(), Failure> {
    let turn = Primitive::Waypoint {
        position_m: origin(),
        yaw_rad: Some(core::f64::consts::TAU + YAW - 0.5),
        stop: true,
    };
    let trajectory = plan(&[turn])?;
    let end = trajectory.end();
    assert!(near(end.yaw_rad, YAW - 0.5, 1e-12), "{end:?}");
    let duration = trajectory.duration_s();
    assert!(
        near(duration, STOP_FACTOR * 0.5 / YAW_RATE_RAD_S, 1e-12),
        "{duration}"
    );
    let middle = trajectory.sample(duration / 2.0);
    assert!(near(middle.yaw_rad, YAW - 0.25, 1e-12));
    assert!(near_vec(middle.position_m, origin(), 1e-12));
    Ok(())
}

#[test]
fn a_segment_that_goes_nowhere_lasts_the_shortest_segment() -> Result<(), Failure> {
    let trajectory = plan(&[waypoint(origin(), true)])?;
    assert_eq!(trajectory.segments(), 1);
    assert_eq!(trajectory.duration_s().to_bits(), MIN_SEGMENT_S.to_bits());
    assert_eq!(trajectory.sample(0.25), FlatOutput::hold(origin(), YAW));
    Ok(())
}

#[test]
fn a_trajectory_is_continuous_to_jerk_across_its_pieces() -> Result<(), Failure> {
    let mission = [
        Primitive::Takeoff { altitude_m: 15.0 },
        waypoint(Vec3::new(8.0, 3.0, -15.0), false),
        waypoint(Vec3::new(8.0, 12.0, -12.0), false),
        Primitive::Hold { duration_s: 1.0 },
        waypoint(Vec3::new(-4.0, 6.0, -12.0), false),
        Primitive::Land,
    ];
    let trajectory = plan(&mission)?;
    assert_eq!(trajectory.segments(), 5);
    let gap = largest_difference_gap(&trajectory, 4000);
    assert!(gap < 1e-4, "{gap}");
    Ok(())
}

/// An orbit of `turns` around a center 10 m south of a start 10 m further out.
fn orbit(turns: f64) -> Result<Trajectory, TrajectoryError> {
    let start = Vec3::new(20.0, 0.0, -10.0);
    let circle = Primitive::Orbit {
        center_m: origin(),
        radius_m: 10.0,
        turns,
    };
    Trajectory::plan(start, YAW, &[circle], CRUISE)
}

/// The largest distance from the orbit's circle and its height, and the largest heading change,
/// over `samples` times from `from_s` to `to_s`.
fn orbit_deviation(trajectory: &Trajectory, from_s: f64, to_s: f64, samples: u32) -> [f64; 3] {
    (0..=samples)
        .map(|i| trajectory.sample(from_s + (to_s - from_s) * f64::from(i) / f64::from(samples)))
        .map(|at| {
            let offset = at.position_m - origin();
            let radial = (offset.x * offset.x + offset.y * offset.y).sqrt();
            [
                (radial - 10.0).abs(),
                offset.z.abs(),
                (at.yaw_rad - YAW).abs(),
            ]
        })
        .fold([0.0; 3], |[r, z, y], [dr, dz, dy]| {
            [r.max(dr), z.max(dz), y.max(dy)]
        })
}

/// When an orbit from 10 m outside its circle stops at its entry.
fn entered_s() -> f64 {
    STOP_FACTOR * 10.0 / CRUISE
}

#[test]
fn an_orbit_passes_a_point_every_thirty_degrees_at_its_height_and_heading() -> Result<(), Failure> {
    let trajectory = orbit(1.0)?;
    assert_eq!(trajectory.segments(), 13);
    let entry = trajectory.sample(entered_s());
    assert!(
        near_vec(entry.position_m, Vec3::new(10.0, 0.0, -10.0), 1e-9),
        "{entry:?}"
    );
    let end = trajectory.end();
    assert!(
        near_vec(end.position_m, Vec3::new(10.0, 0.0, -10.0), 1e-12),
        "{end:?}"
    );
    let [radial, height, heading] =
        orbit_deviation(&trajectory, entered_s(), trajectory.duration_s(), 20_000);
    assert!(radial < 0.2, "{radial}");
    assert!(height < 1e-9 && heading < 1e-12, "{height}, {heading}");
    Ok(())
}

#[test]
fn an_orbit_holds_its_circle_away_from_its_entry_and_exit() -> Result<(), Failure> {
    let trajectory = orbit(10.0)?;
    assert_eq!(trajectory.segments(), 121);
    let span = trajectory.duration_s() - entered_s();
    let from = entered_s() + 0.2 * span;
    let to = entered_s() + 0.8 * span;
    let [radial, _, _] = orbit_deviation(&trajectory, from, to, 40_000);
    assert!(radial < 1e-6, "{radial}");
    Ok(())
}

#[test]
fn an_orbit_turns_clockwise_from_above_for_positive_turns() -> Result<(), Failure> {
    let soon = entered_s() + 4.0;
    let clockwise = orbit(0.5)?.sample(soon);
    assert!(clockwise.position_m.y > 1.0, "{clockwise:?}");
    let counter = orbit(-0.5)?.sample(soon);
    assert!(counter.position_m.y < -1.0, "{counter:?}");
    let half = orbit(0.5)?.end();
    assert!(
        near_vec(half.position_m, Vec3::new(-10.0, 0.0, -10.0), 1e-9),
        "{half:?}"
    );
    Ok(())
}

#[test]
fn an_orbit_enters_its_circle_at_the_point_nearest_the_vehicle() -> Result<(), Failure> {
    let center_m = Vec3::new(5.0, 5.0, -10.0);
    let circle = Primitive::Orbit {
        center_m,
        radius_m: 4.0,
        turns: 0.25,
    };
    let east_of_center = Vec3::new(5.0, 15.0, -10.0);
    let trajectory = Trajectory::plan(east_of_center, YAW, &[circle], CRUISE)?;
    let entered = trajectory.sample(STOP_FACTOR * 6.0 / CRUISE);
    assert!(
        near_vec(entered.position_m, Vec3::new(5.0, 9.0, -10.0), 1e-9),
        "{entered:?}"
    );
    let south = Vec3::new(1.0, 5.0, -10.0);
    assert!(
        near_vec(trajectory.end().position_m, south, 1e-12),
        "{:?}",
        trajectory.end()
    );
    Ok(())
}

#[test]
fn an_orbit_from_its_center_enters_its_circle_to_the_north() -> Result<(), Failure> {
    let circle = Primitive::Orbit {
        center_m: origin(),
        radius_m: 5.0,
        turns: 0.25,
    };
    let trajectory = plan(&[circle])?;
    assert_eq!(trajectory.segments(), 4);
    let east = Vec3::new(0.0, 5.0, -10.0);
    assert!(near_vec(trajectory.end().position_m, east, 1e-12));
    Ok(())
}

/// The largest acceleration over `samples` times across `trajectory`, m/s².
fn peak_acceleration(trajectory: &Trajectory, samples: u32) -> f64 {
    (0..=samples)
        .map(|i| trajectory.duration_s() * f64::from(i) / f64::from(samples))
        .map(|time| trajectory.sample(time).acceleration_m_s2.norm())
        .fold(0.0, f64::max)
}

#[test]
fn an_orbit_from_its_entry_point_pauses_there_and_does_not_lurch() -> Result<(), Failure> {
    let circle = Primitive::Orbit {
        center_m: origin(),
        radius_m: 10.0,
        turns: 1.0,
    };
    let on_circle = Vec3::new(10.0, 0.0, -10.0);
    let trajectory = Trajectory::plan(on_circle, YAW, &[circle], CRUISE)?;
    assert_eq!(trajectory.segments(), 13);
    let rest = FlatOutput::hold(on_circle, YAW);
    for time in [0.0, 0.25, 0.999 * MIN_SEGMENT_S] {
        assert_eq!(trajectory.sample(time), rest, "{time} s");
    }
    let peak = peak_acceleration(&trajectory, 20_000);
    assert!(peak < 1.2, "{peak}");
    Ok(())
}

#[test]
fn sampling_before_the_start_rests_there_and_a_nan_time_gives_nan() -> Result<(), Failure> {
    let trajectory = plan(&[waypoint(Vec3::new(10.0, 0.0, -10.0), true)])?;
    assert_eq!(trajectory.sample(-1.0), FlatOutput::hold(origin(), YAW));
    let after = trajectory.sample(trajectory.duration_s() + 1.0);
    assert_eq!(after, trajectory.end());
    let unknown = trajectory.sample(f64::NAN);
    let all_nan = [
        unknown.position_m,
        unknown.velocity_m_s,
        unknown.acceleration_m_s2,
        unknown.jerk_m_s3,
        unknown.snap_m_s4,
    ]
    .iter()
    .flat_map(|vector| vector.to_array())
    .chain([
        unknown.yaw_rad,
        unknown.yaw_rate_rad_s,
        unknown.yaw_acceleration_rad_s2,
    ])
    .all(f64::is_nan);
    assert!(all_nan, "{unknown:?}");
    Ok(())
}

#[test]
fn a_follow_mode_samples_its_trajectory_from_its_start() -> Result<(), Failure> {
    let trajectory = plan(&[waypoint(Vec3::new(10.0, 0.0, -10.0), true)])?;
    let mut mode = Mode::Follow {
        trajectory: trajectory.clone(),
        start_s: 2.0,
    };
    let rest = Setpoint::Track(FlatOutput::hold(origin(), YAW));
    assert_eq!(mode.setpoint(Vec3::zero(), 1.0), rest);
    let moving = Setpoint::Track(trajectory.sample(1.5));
    assert_eq!(mode.setpoint(Vec3::zero(), 3.5), moving);
    let done = Setpoint::Track(trajectory.end());
    assert_eq!(mode.setpoint(Vec3::zero(), 1e6), done);
    Ok(())
}

#[test]
fn a_start_or_cruise_speed_that_is_not_usable_is_refused() {
    let nowhere = Vec3::new(f64::NAN, 0.0, 0.0);
    let start = Trajectory::plan(nowhere, YAW, &[], CRUISE);
    assert_eq!(start, Err(TrajectoryError::Start));
    let facing = Trajectory::plan(origin(), f64::INFINITY, &[], CRUISE);
    assert_eq!(facing, Err(TrajectoryError::Start));
    for cruise in [0.0, -1.0, f64::INFINITY] {
        let found = Trajectory::plan(origin(), YAW, &[], cruise);
        assert_eq!(
            found,
            Err(TrajectoryError::Cruise { value: cruise }),
            "{cruise}"
        );
    }
    let nan = Trajectory::plan(origin(), YAW, &[], f64::NAN);
    assert!(matches!(nan, Err(TrajectoryError::Cruise { value }) if value.is_nan()));
    assert_eq!(
        TrajectoryError::Start.to_string(),
        "the start's position and heading must be finite"
    );
    assert_eq!(
        TrajectoryError::Cruise { value: -1.0 }.to_string(),
        "the cruise speed must be positive and finite; found -1"
    );
}

/// Primitives that are not usable, and why.
fn unusable() -> Vec<(Primitive, &'static str)> {
    let finite_takeoff = "the takeoff altitude must be finite";
    let finite_waypoint = "the waypoint's position must be finite";
    let finite_heading = "the waypoint's heading must be finite";
    let hold = "the hold's duration must be finite and not negative";
    let center = "the orbit's center must be finite";
    let radius = "the orbit's radius must be positive and finite";
    let turns = "the orbit's turns must be finite, not zero, and at most 10 either way";
    let nan = Vec3::new(0.0, f64::NAN, 0.0);
    let heading = |yaw: f64| Primitive::Waypoint {
        position_m: origin(),
        yaw_rad: Some(yaw),
        stop: true,
    };
    let circle = |center_m: Vec3<World>, radius_m: f64, count: f64| Primitive::Orbit {
        center_m,
        radius_m,
        turns: count,
    };
    vec![
        (
            Primitive::Takeoff {
                altitude_m: f64::NAN,
            },
            finite_takeoff,
        ),
        (waypoint(nan, true), finite_waypoint),
        (heading(f64::NAN), finite_heading),
        (heading(f64::NEG_INFINITY), finite_heading),
        (Primitive::Hold { duration_s: -1.0 }, hold),
        (
            Primitive::Hold {
                duration_s: f64::INFINITY,
            },
            hold,
        ),
        (circle(nan, 5.0, 1.0), center),
        (circle(origin(), 0.0, 1.0), radius),
        (circle(origin(), f64::INFINITY, 1.0), radius),
        (circle(origin(), 5.0, 0.0), turns),
        (circle(origin(), 5.0, 10.5), turns),
        (circle(origin(), 5.0, -10.5), turns),
        (circle(origin(), 5.0, f64::NAN), turns),
    ]
}

#[test]
fn a_primitive_that_is_not_usable_is_refused_with_its_step_and_reason() {
    for (primitive, reason) in unusable() {
        let found = plan(&[Primitive::Hold { duration_s: 1.0 }, primitive]);
        let expected = TrajectoryError::Primitive { index: 1, reason };
        assert_eq!(found, Err(expected.clone()), "{primitive:?}");
        assert_eq!(expected.to_string(), format!("mission step 1: {reason}"));
    }
}

#[test]
fn primitives_at_the_edge_of_usable_are_accepted() {
    let tiny = |turns: f64| Primitive::Orbit {
        center_m: origin(),
        radius_m: 1e-3,
        turns,
    };
    let edges = [Primitive::Hold { duration_s: 0.0 }, tiny(10.0), tiny(-10.0)];
    for primitive in edges {
        assert!(plan(&[primitive]).is_ok(), "{primitive:?}");
    }
}

#[test]
fn a_mission_of_too_many_points_is_refused() {
    let stops: Vec<Primitive> = (1..MAX_POINTS)
        .map(|i| {
            waypoint(
                Vec3::new(f64::from(u32::try_from(i).unwrap_or(0)), 0.0, -10.0),
                true,
            )
        })
        .collect();
    assert_eq!(stops.len(), MAX_POINTS - 1);
    let largest = plan(&stops);
    assert!(largest.is_ok(), "{largest:?}");
    assert_eq!(
        largest.map(|trajectory| trajectory.segments()),
        Ok(MAX_POINTS - 1)
    );
    let mut one_more = stops.clone();
    one_more.push(Primitive::Land);
    assert_eq!(plan(&one_more), Err(TrajectoryError::TooManyPoints));
    let circle = Primitive::Orbit {
        center_m: origin(),
        radius_m: 5.0,
        turns: 10.0,
    };
    let orbits = plan(&[circle, circle, circle]);
    assert_eq!(orbits, Err(TrajectoryError::TooManyPoints));
    assert_eq!(
        TrajectoryError::TooManyPoints.to_string(),
        format!("the mission becomes more than {MAX_POINTS} points")
    );
}
