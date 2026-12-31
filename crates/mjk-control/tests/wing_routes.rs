//! The autopilot of fixed-wing aircraft on its own (#49): routes against their geometry, the
//! guidance against the arcs it should fly, and the energy loops against their equations.

use core::f64::consts::{FRAC_PI_2, PI, TAU};

use mjk_control::fixed_wing::{
    AttitudeDemand, Autopilot, EnergyDemand, EnergyGains, EnergyLoops, EnergyState, Follower,
    GuidanceGains, Leg, Motion, Route, RouteError, RouteStep, TurnLimits, WingControls, WingState,
    bank_toward,
};
use mjk_math::{Vec3, World};

const G: f64 = 9.8;
const LIMITS: TurnLimits = TurnLimits {
    arc_bank_rad: 0.5,
    max_bank_rad: 0.7,
    gravity_m_s2: G,
};
const GUIDE: GuidanceGains = GuidanceGains {
    lead_s: 2.5,
    switch_s: 0.5,
    gravity_m_s2: G,
};

type Failure = Box<dyn std::error::Error>;

const fn at(north: f64, east: f64, height: f64) -> Vec3<World> {
    Vec3::new(north, east, -height)
}

const fn point(north: f64, east: f64, height: f64) -> RouteStep {
    RouteStep::Waypoint {
        position_m: at(north, east, height),
        airspeed_m_s: None,
    }
}

const fn circle(north: f64, east: f64, turns: Option<f64>, clockwise: bool) -> RouteStep {
    RouteStep::Loiter {
        center_m: at(north, east, 100.0),
        radius_m: 100.0,
        turns,
        clockwise,
        airspeed_m_s: None,
    }
}

/// The place a distance along a leg, found with the leg's own aim from a point of it.
fn along(leg: &Leg, start: Vec3<World>, length_m: f64) -> Vec3<World> {
    let step: f64 = 0.05;
    let mut here = start;
    let mut left = length_m;
    for _ in 0..200_000 {
        if left <= 0.0 {
            break;
        }
        let [north, east] = leg.aim(here, step.min(left));
        here = Vec3::new(north, east, here.z);
        left -= step;
    }
    here
}

fn near(one: f64, other: f64, within: f64) -> bool {
    (one - other).abs() <= within
}

// ---------------------------------------------------------------- routes

/// Each leg begins where the one before ends, in its direction and at its height.
#[test]
fn legs_join_without_a_corner_or_a_step() -> Result<(), Failure> {
    let routes = [
        vec![
            point(500.0, 0.0, 120.0),
            point(500.0, 400.0, 90.0),
            circle(0.0, 600.0, Some(1.25), false),
            point(-600.0, 0.0, 100.0),
            circle(-900.0, 500.0, Some(0.0), true),
            circle(-300.0, 900.0, None, true),
        ],
        vec![
            circle(400.0, 0.0, Some(2.0), true),
            circle(800.0, 300.0, Some(1.0), false),
            circle(1300.0, 100.0, None, false),
        ],
    ];
    for steps in routes {
        let route = Route::plan(at(0.0, 0.0, 100.0), &steps, 20.0, &LIMITS)?;
        let mut here = at(0.0, 0.0, 100.0);
        let mut last: Option<f64> = None;
        for (leg, next) in route.legs().iter().zip(route.legs().iter().skip(1)) {
            let start = leg.beside(here);
            assert!(near(start.right_m, 0.0, 0.02), "{start:?} {leg:?}");
            assert!(near(start.along_m, 0.0, 0.02), "{start:?} {leg:?}");
            let end = along(leg, here, leg.length_m());
            let before = along(leg, here, leg.length_m() - 0.05);
            let course = libm::atan2(end.y - before.y, end.x - before.x);
            let turn = next.start_course_rad() - course;
            assert!(libm::cos(turn) > 1.0 - 1e-5, "{turn} into {next:?}");
            let height = leg.height_m(leg.length_m());
            assert!(near(height, next.height_m(0.0), 1e-9), "{leg:?}");
            last = Some(height);
            here = Vec3::new(end.x, end.y, here.z);
        }
        assert!(last.is_some());
        let end = route.legs().last().ok_or("a leg")?;
        assert!(end.length_m().is_infinite() && end.slope().abs() <= 0.0);
        assert!(near(end.height_m(1e9), 100.0, 1e-9));
    }
    Ok(())
}

/// A square corner: the arc's radius is that of its bank, and it takes as much off both lines.
#[test]
fn a_waypoints_arc() -> Result<(), Failure> {
    let slow = RouteStep::Waypoint {
        position_m: at(500.0, 400.0, 100.0),
        airspeed_m_s: Some(25.0),
    };
    let steps = [
        point(500.0, 0.0, 120.0),
        slow,
        circle(900.0, 900.0, None, true),
    ];
    let route = Route::plan(at(0.0, 0.0, 100.0), &steps, 20.0, &LIMITS)?;
    let [first, arc, second] = [0, 1, 2].map(|index| route.legs().get(index));
    let (first, arc, second) = (
        first.ok_or("a line")?,
        arc.ok_or("an arc")?,
        second.ok_or("a line")?,
    );
    // The faster of the two legs sets the radius.
    let radius = 25.0 * 25.0 / (G * libm::tan(0.5));
    assert!(near(first.length_m(), 500.0 - radius, 1e-9));
    assert!(near(arc.length_m(), radius * FRAC_PI_2, 1e-9));
    assert!(near(first.slope(), 20.0 / first.length_m(), 1e-12));
    assert!(near(arc.height_m(3.0), 120.0, 1e-9) && arc.slope().abs() <= 0.0);
    assert!(near(second.start_course_rad(), FRAC_PI_2, 1e-9));
    let speeds = [first, arc, second].map(Leg::airspeed_m_s);
    assert_eq!(speeds.to_vec(), [20.0, 20.0, 25.0]);
    // The corner itself is outside the arc, to its left.
    let corner = arc.beside(at(500.0, 0.0, 120.0));
    let away = radius * (libm::sqrt(2.0) - 1.0);
    assert!(near(corner.right_m, -away, 1e-9), "{corner:?}");
    assert!(near(corner.along_m, radius * PI / 4.0, 1e-9), "{corner:?}");
    Ok(())
}

#[test]
fn a_waypoint_in_line_has_no_arc() -> Result<(), Failure> {
    let steps = [point(200.0, 0.0, 100.0), circle(900.0, 100.0, None, true)];
    let straight = Route::plan(at(0.0, 0.0, 100.0), &steps, 20.0, &LIMITS)?;
    let lengths = straight.legs().iter().map(Leg::length_m);
    assert_eq!(straight.legs().len(), 3);
    assert!(near(lengths.take(2).sum(), 900.0, 1e-9));
    Ok(())
}

/// A circle is left after the turns asked for, at the point that leads on.
#[test]
fn a_loiters_turns() -> Result<(), Failure> {
    // In and out on the same line, tangent to the circle: whole turns.
    for (clockwise, east) in [(true, 100.0), (false, -100.0)] {
        for (turns, flown) in [(1.0, 1.0), (1.5, 2.0), (0.0, 0.0)] {
            let steps = [
                circle(500.0, east, Some(turns), clockwise),
                circle(1500.0, east, None, clockwise),
            ];
            let route = Route::plan(at(0.0, 0.0, 100.0), &steps, 20.0, &LIMITS)?;
            let leg = route.legs().get(1).ok_or("a circle")?;
            let round = libm::fmod(leg.length_m() / (TAU * 100.0), 1.0);
            assert!(near(round.min(1.0 - round), 0.0, 1e-9), "{leg:?}");
            // Rounding may add a turn to one that ends where it began.
            let extra = leg.length_m() / (TAU * 100.0) - flown;
            assert!(near(extra, 0.0, 1e-9) || near(extra, 1.0, 1e-9), "{extra}");
            assert!(leg.lap_m().is_some_and(|lap| near(lap, TAU * 100.0, 1e-9)));
            let line = route.legs().first().ok_or("a line")?;
            assert!(near(line.length_m(), 500.0, 1e-9) && line.lap_m().is_none());
        }
    }
    Ok(())
}

#[test]
fn a_loiter_from_anywhere() -> Result<(), Failure> {
    let home = circle(0.0, 0.0, None, true);
    let outside = Route::loiter(at(300.0, 0.0, 160.0), home, 20.0, &LIMITS)?;
    let line = outside.legs().first().ok_or("a line")?;
    let length = libm::sqrt(300.0_f64 * 300.0 - 100.0 * 100.0);
    assert_eq!(outside.legs().len(), 2);
    assert!(near(line.length_m(), length, 1e-9));
    assert!(near(line.slope(), -60.0 / length, 1e-12));
    let inside = Route::loiter(at(30.0, 0.0, 160.0), home, 20.0, &LIMITS)?;
    let only = inside.legs().first().ok_or("a circle")?;
    assert_eq!(inside.legs().len(), 1);
    assert!(near(only.beside(at(30.0, 0.0, 160.0)).right_m, 70.0, 1e-9));
    assert!(only.length_m().is_infinite());
    let ends = Route::loiter(at(0.0, 0.0, 0.0), point(9.0, 0.0, 0.0), 20.0, &LIMITS);
    assert!(ends.is_err());
    Ok(())
}

#[test]
fn routes_that_cannot_be_flown() {
    let home = circle(0.0, 0.0, None, true);
    let start = at(500.0, 0.0, 100.0);
    let plan = |from, steps: &[RouteStep], speed| Route::plan(from, steps, speed, &LIMITS).err();
    assert_eq!(plan(start, &[home], 20.0), None);
    let lost = at(f64::NAN, 0.0, 0.0);
    assert_eq!(plan(lost, &[home], 20.0), Some(RouteError::Start));
    for speed in [0.0, f64::INFINITY] {
        assert_eq!(plan(start, &[home], speed), Some(RouteError::Airspeed));
    }
    assert_eq!(plan(start, &[], 20.0), Some(RouteError::Empty));
}

#[test]
fn how_errors_read() {
    let shown = [
        (RouteError::Start, "the start must be finite"),
        (
            RouteError::Airspeed,
            "the airspeed must be positive and finite",
        ),
        (RouteError::Empty, "a route needs a step"),
        (
            RouteError::Step {
                index: 2,
                reason: "why",
            },
            "step 2: why",
        ),
    ];
    for (error, text) in shown {
        assert_eq!(error.to_string(), text);
    }
}

/// The step at which a route from (500, 0) m at 20 m/s is refused, and why.
fn refused_at(steps: &[RouteStep]) -> Option<(usize, &'static str)> {
    match Route::plan(at(500.0, 0.0, 100.0), steps, 20.0, &LIMITS) {
        Err(RouteError::Step { index, reason }) => Some((index, reason)),
        _ => None,
    }
}

const fn around(radius_m: f64, turns: Option<f64>, airspeed_m_s: Option<f64>) -> RouteStep {
    RouteStep::Loiter {
        center_m: at(0.0, 0.0, 100.0),
        radius_m,
        turns,
        clockwise: true,
        airspeed_m_s,
    }
}

/// Steps that no route can have.
#[test]
fn steps_refused_by_themselves() {
    let home = circle(0.0, 0.0, None, true);
    let tight = 20.0 * 20.0 / (G * libm::tan(0.7));
    assert_eq!(refused_at(&[around(tight + 0.01, None, None)]), None);
    let refused = [
        (vec![point(0.0, 0.0, 100.0)], 0, "last step must be"),
        (vec![home, home], 0, "needs turns"),
        (vec![around(tight - 0.01, None, None)], 0, "too small"),
        (vec![around(f64::INFINITY, None, None)], 0, "too small"),
        (vec![around(100.0, Some(-1.0), None), home], 0, "turns must"),
        (
            vec![around(100.0, Some(f64::NAN), None), home],
            0,
            "turns must",
        ),
        (vec![around(100.0, None, Some(0.0))], 0, "airspeed must"),
        (
            vec![around(100.0, None, Some(f64::NAN))],
            0,
            "airspeed must",
        ),
    ];
    for (steps, index, part) in refused {
        let found = refused_at(&steps).map(|(place, reason)| (place, reason.contains(part)));
        assert_eq!(found, Some((index, true)), "{steps:?}");
    }
}

/// Steps that cannot follow the one before.
#[test]
fn steps_refused_after_the_one_before() {
    let home = circle(0.0, 0.0, None, true);
    let refused = [
        (vec![point(0.0, f64::NAN, 0.0), home], 0, "place must"),
        (vec![point(500.5, 0.0, 0.0), home], 0, "more than a meter"),
        (vec![point(50.0, 0.0, 0.0), home], 1, "outside the circle"),
        (
            vec![point(0.0, 0.0, 0.0), point(400.0, 1.0, 0.0), home],
            0,
            "back on itself",
        ),
        (
            vec![point(400.0, 0.0, 0.0), point(400.0, 80.0, 0.0), home],
            1,
            "too short",
        ),
    ];
    for (steps, index, part) in refused {
        let found = refused_at(&steps).map(|(place, reason)| (place, reason.contains(part)));
        assert_eq!(found, Some((index, true)), "{steps:?}");
    }
    // Nearly straight on, toward the east.
    let onward = circle(500.0, 1500.0, None, true);
    let gentle = [point(500.0, 400.0, 0.0), point(480.0, 800.0, 0.0), onward];
    assert_eq!(refused_at(&gentle), None);
}

// ---------------------------------------------------------------- guidance

const fn moving(position_m: Vec3<World>, north: f64, east: f64) -> Motion {
    Motion {
        position_m,
        velocity_m_s: Vec3::new(north, east, 0.0),
    }
}

/// The bank is that of the arc through the point, tangent to the velocity.
#[test]
fn the_bank_flies_the_arc_to_the_point() {
    let lead = GUIDE.lead_s * 20.0;
    for angle in [-1.2_f64, -0.3, 0.0, 0.4, 1.5] {
        let motion = moving(at(10.0, 20.0, 50.0), 0.0, 20.0);
        // East is ahead and south is right.
        let aim = [
            10.0 - lead * libm::sin(angle),
            20.0 + lead * libm::cos(angle),
        ];
        let bank = bank_toward(aim, &motion, &GUIDE);
        let turning = 2.0 * 20.0 * 20.0 * libm::sin(angle) / lead;
        assert!(near(libm::tan(bank) * G, turning, 1e-9), "{angle}: {bank}");
    }
    // A point behind is turned to as sharply as one abeam.
    let motion = moving(at(0.0, 0.0, 0.0), 20.0, 0.0);
    let abeam = bank_toward([0.0, 50.0], &motion, &GUIDE);
    assert!(near(libm::tan(abeam) * G, 2.0 * 20.0 / 2.5, 1e-9));
    assert!(near(
        bank_toward([-40.0, 30.0], &motion, &GUIDE),
        abeam,
        1e-12
    ));
    assert!(near(
        bank_toward([-40.0, -30.0], &motion, &GUIDE),
        -abeam,
        1e-12
    ));
}

/// The point aimed at is the lead away, on the leg and ahead; beyond the lead it is the nearest.
#[test]
fn the_point_aimed_at_is_on_the_leg() -> Result<(), Failure> {
    let route = Route::loiter(
        at(-400.0, -100.0, 100.0),
        circle(0.0, 0.0, None, true),
        20.0,
        &LIMITS,
    )?;
    let [line, around] = [0, 1].map(|index| route.legs().get(index));
    let (line, around) = (line.ok_or("a line")?, around.ok_or("a circle")?);
    let same = |found: [f64; 2], wanted: [f64; 2]| {
        found
            .iter()
            .zip(wanted)
            .all(|(one, other)| near(*one, other, 1e-9))
    };
    assert!(same(
        line.aim(at(-300.0, -70.0, 0.0), 50.0),
        [-260.0, -100.0]
    ));
    assert!(same(line.aim(at(-300.0, 0.0, 0.0), 50.0), [-300.0, -100.0]));
    // Clockwise at the north point of the circle is eastward.
    for height in [80.0, 100.0, 130.0] {
        let [north, east] = around.aim(at(height, 0.0, 0.0), 50.0);
        assert!(near(libm::hypot(north, east), 100.0, 1e-9) && east > 0.0);
        assert!(near(libm::hypot(north - height, east), 50.0, 1e-9));
    }
    assert!(same(around.aim(at(400.0, 0.0, 0.0), 50.0), [100.0, 0.0]));
    Ok(())
}

/// A point mass that banks at once follows a route with a line, arcs, turns and climbs.
#[test]
fn a_point_mass_follows_its_route() -> Result<(), Failure> {
    let steps = [
        point(400.0, 0.0, 110.0),
        point(400.0, 400.0, 100.0),
        circle(0.0, 500.0, Some(1.25), false),
        circle(-500.0, 0.0, None, true),
    ];
    let start = at(0.0, 5.0, 100.0);
    let route = Route::plan(at(0.0, 0.0, 100.0), &steps, 20.0, &LIMITS)?;
    let legs = route.legs().len();
    let mut follower = Follower::new(route, GUIDE);
    let (mut motion, mut course) = (moving(start, 20.0, 0.0), 0.0_f64);
    assert!(near(follower.errors(start).right_m, 5.0, 1e-9));
    let (mut worst, mut flown): (f64, usize) = (0.0, 0);
    for step in 0..12_000 {
        let (bank, demand) = follower.update(&motion);
        // Along the arc of the step: half its turn, the move, and the other half.
        let half = G * libm::tan(bank) / 20.0 * 0.01;
        let velocity = |angle| Vec3::new(20.0 * libm::cos(angle), 20.0 * libm::sin(angle), 0.0);
        motion.position_m += velocity(course + half) * 0.02;
        course += 2.0 * half;
        motion.velocity_m_s = velocity(course);
        motion.position_m.z = -demand.height_m;
        let errors = follower.errors(motion.position_m);
        if step > 400 {
            worst = worst.max(errors.right_m.abs());
        }
        assert!(near(errors.above_m, 0.0, 0.05), "{step}: {errors:?}");
        assert!(near(demand.airspeed_m_s, 20.0, 1e-12));
        let slope = follower.leg().map_or(f64::NAN, Leg::slope);
        assert!(near(demand.climb_m_s, 20.0 * slope, 1e-9), "{demand:?}");
        flown = flown.max(follower.index());
    }
    assert_eq!(flown + 1, legs);
    // The next leg begins half a second early, which cuts its beginning by less than this.
    assert!(worst < 2.0, "{worst}");
    let late = follower.errors(motion.position_m).right_m;
    assert!(near(late, 0.0, 0.05), "{late}");
    Ok(())
}

/// A leg gives way to the next the switch time before its end, to the meter flown.
#[test]
fn a_leg_ends_early_by_the_switch_time() -> Result<(), Failure> {
    let steps = [point(500.0, 0.0, 100.0), circle(900.0, 100.0, None, true)];
    let route = Route::plan(at(0.0, 0.0, 100.0), &steps, 20.0, &LIMITS)?;
    let first = route.legs().first().map(Leg::length_m);
    assert_eq!(first, Some(500.0));
    for (north, index) in [(489.9, 0), (490.0, 1), (490.1, 1)] {
        let mut follower = Follower::new(route.clone(), GUIDE);
        follower.update(&moving(at(north, 0.0, 100.0), 20.0, 0.0));
        assert_eq!(follower.index(), index, "{north}");
    }
    Ok(())
}

/// How far around a circle of three turns an aircraft flies before the next leg, rad, when the
/// follower is asked `asked` times where it is in the second turn.
fn flown_around(asked: usize) -> Result<f64, Failure> {
    let steps = [
        circle(500.0, 100.0, Some(2.5), true),
        circle(1500.0, 100.0, None, true),
    ];
    let route = Route::plan(at(0.0, 0.0, 100.0), &steps, 20.0, &LIMITS)?;
    let mut follower = Follower::new(route, GUIDE);
    follower.update(&moving(at(495.0, 0.0, 100.0), 20.0, 0.0));
    assert_eq!(follower.index(), 1);
    let mut left = None;
    for step in 0..2000 {
        let angle = f64::from(step) * 0.01;
        let (sin, cos) = (libm::sin(angle), libm::cos(angle));
        let place = at(500.0 + 100.0 * sin, 100.0 - 100.0 * cos, 100.0);
        for _ in 0..if step == 1000 { asked } else { 1 } {
            follower.update(&moving(place, 20.0 * cos, 20.0 * sin));
        }
        if follower.index() == 2 {
            left = Some(angle);
            break;
        }
    }
    left.ok_or_else(|| "the circle ends".into())
}

/// A circle of three turns is flown for three turns, however often the follower is asked.
#[test]
fn turns_are_counted() -> Result<(), Failure> {
    for asked in [1, 2] {
        // Ten meters before the end is a tenth of a radian; the next step is within 0.01.
        let past = flown_around(asked)? - (3.0 * TAU - 0.1);
        assert!((0.0..0.01).contains(&past), "{asked}: {past}");
    }
    Ok(())
}

/// The autopilot asks for the guidance's bank and the energy loops' pitch and throttle.
#[test]
fn the_autopilot_joins_the_guidance_and_the_energy_loops() -> Result<(), Failure> {
    let straight = [circle(900.0, 100.0, None, true)];
    let route = Route::plan(at(0.0, 0.0, 100.0), &straight, 20.0, &LIMITS)?;
    let motion = Motion {
        position_m: at(50.0, 6.0, 99.0),
        velocity_m_s: Vec3::new(20.0, 0.0, -0.3),
    };
    let state = WingState {
        roll_rad: 0.3,
        airspeed_m_s: 21.0,
        ..WingState::default()
    };
    let mut autopilot = Autopilot::new(route.clone(), GUIDE, GAINS);
    let mut follower = Follower::new(route, GUIDE);
    let (roll_rad, wanted) = follower.update(&motion);
    let found = EnergyState {
        height_m: 99.0,
        climb_m_s: 0.3,
        airspeed_m_s: 21.0,
        roll_rad: 0.3,
    };
    let (pitch_rad, throttle) = EnergyLoops::new(GAINS).update(&wanted, &found, 0.02);
    let demand = AttitudeDemand {
        roll_rad,
        pitch_rad,
        throttle,
        ..AttitudeDemand::default()
    };
    assert!(roll_rad < -0.1 && pitch_rad > 0.05 && throttle > 0.1);
    assert_eq!(autopilot.demand(&state, &motion, 0.02), demand);
    let beside = autopilot.errors(&motion);
    assert!(near(beside.right_m, 6.0, 1e-9) && near(beside.above_m, -1.0, 1e-9));
    // Given another route, it flies that one from its start.
    let home = Route::loiter(
        at(0.0, 0.0, 100.0),
        around(200.0, None, None),
        20.0,
        &LIMITS,
    )?;
    autopilot.fly(home.clone());
    assert_eq!(autopilot.follower(), &Follower::new(home, GUIDE));
    Ok(())
}

/// An aircraft that something else flies is on the leg that its own guidance would have it on.
#[test]
fn watching_keeps_up_with_the_aircraft() -> Result<(), Failure> {
    let steps = [point(500.0, 0.0, 100.0), circle(900.0, 100.0, None, true)];
    let route = Route::plan(at(0.0, 0.0, 100.0), &steps, 20.0, &LIMITS)?;
    let mut autopilot = Autopilot::new(route.clone(), GUIDE, GAINS);
    let mut follower = Follower::new(route, GUIDE);
    for north in [100.0, 499.0, 520.0] {
        let motion = moving(at(north, 2.0, 100.0), 20.0, 0.0);
        let _bank_and_target = follower.update(&motion);
        autopilot.watch(&motion);
        assert_eq!(autopilot.follower(), &follower);
    }
    assert!(follower.index() > 0, "it is past the first leg");
    Ok(())
}

// ---------------------------------------------------------------- energy

const GAINS: EnergyGains = EnergyGains {
    trim: WingControls {
        elevator_rad: 0.0,
        aileron_rad: 0.0,
        rudder_rad: 0.0,
        throttle: 0.5,
    },
    trim_pitch_rad: 0.05,
    lift_rad: 0.1,
    throttle_per_slope: 2.0,
    height_per_s: 0.4,
    speed_per_s: 0.5,
    p: 1.0,
    i: 0.3,
    max_slope: 0.2,
    min_airspeed_m_s: 16.0,
    max_airspeed_m_s: 25.0,
    gravity_m_s2: G,
};

const LEVEL: EnergyState = EnergyState {
    height_m: 100.0,
    climb_m_s: 0.0,
    airspeed_m_s: 20.0,
    roll_rad: 0.0,
};

const fn hold(height_m: f64, airspeed_m_s: f64) -> EnergyDemand {
    EnergyDemand {
        height_m,
        climb_m_s: 0.0,
        airspeed_m_s,
    }
}

/// Height and speed asked for alike move the throttle alike, and the pitch against each other.
#[test]
fn climb_and_speed_share_the_throttle_and_part_the_pitch() {
    let first = |demand: &EnergyDemand, state: &EnergyState| {
        EnergyLoops::new(GAINS).update(demand, state, 0.02)
    };
    let (pitch, throttle) = first(&hold(100.0, 20.0), &LEVEL);
    assert!(near(pitch, 0.05, 1e-12) && near(throttle, 0.5, 1e-12));
    // A slope of 0.02, by height: 1 m · 0.4 / 20 m/s.
    let (climbing, more) = first(&hold(101.0, 20.0), &LEVEL);
    assert!(near(more, 0.5 + 2.0 * (0.02 + 0.02), 1e-12), "{more}");
    assert!(near(climbing, 0.05 + 0.02 + 0.01, 1e-12), "{climbing}");
    // An acceleration of 0.02 g.
    let faster = 20.0 + 0.02 * G / 0.5;
    let (speeding, same) = first(&hold(100.0, faster), &LEVEL);
    assert!(near(same, more, 1e-12), "{same}");
    assert!(near(speeding, 0.05 - 0.01, 1e-12), "{speeding}");
    // Fed forward, a climb needs no error of height; found, it needs no more.
    let mut rising = hold(100.0, 20.0);
    rising.climb_m_s = 0.4;
    let mut state = LEVEL;
    state.climb_m_s = 0.4;
    let (there, enough) = first(&rising, &state);
    assert!(near(there, 0.07, 1e-12) && near(enough, 0.54, 1e-12));
}

#[test]
fn turns_and_steep_climbs() {
    let first = |demand: &EnergyDemand, state: &EnergyState| {
        EnergyLoops::new(GAINS).update(demand, state, 0.02)
    };
    // Banked, the wing needs more angle for the same height.
    let mut state = LEVEL;
    state.roll_rad = 1.0;
    let (banked, _) = first(&hold(100.0, 20.0), &state);
    let lift = 0.1 * (1.0 / libm::cos(1.0) - 1.0);
    assert!(near(banked, 0.05 + lift, 1e-12), "{banked}");
    state.roll_rad = 1.5;
    let (steep, _) = first(&hold(100.0, 20.0), &state);
    assert!(near(steep, 0.05 + 0.1, 1e-12), "{steep}");
    // No more than the steepest slope is asked for, up or down.
    // The power runs out there, and speed gives 0.2 g for it.
    let (up, full) = first(&hold(900.0, 20.0), &LEVEL);
    let (down, idle) = first(&hold(0.0, 20.0), &LEVEL);
    assert!(near(up, 0.05 + 0.2 + 0.2, 1e-12), "{up}");
    assert!(near(down, 0.05 - 0.2 - 0.2, 1e-12), "{down}");
    assert_eq!((full, idle), (1.0, 0.0));
}

/// What stays wrong is integrated, except by a throttle at an end of its range.
#[test]
fn the_integrals() {
    let mut loops = EnergyLoops::new(GAINS);
    assert_eq!(loops.gains(), &GAINS);
    let ask = hold(101.0, 20.0);
    let (first, power) = loops.update(&ask, &LEVEL, 0.02);
    let (second, later) = loops.update(&ask, &LEVEL, 0.02);
    assert!(near(later - power, 2.0 * 0.3 * 0.02 * 0.02, 1e-12));
    assert!(near(second - first, 0.3 * 0.01 * 0.02, 1e-12));
    for (height, end, back) in [(120.0, 1.0, 0.5), (80.0, 0.0, 0.5)] {
        let mut cut = EnergyLoops::new(GAINS);
        for _ in 0..500 {
            let (_, throttle) = cut.update(&hold(height, 20.0), &LEVEL, 0.02);
            assert!(near(throttle, end, 1e-12));
        }
        let (_, released) = cut.update(&hold(100.0, 20.0), &LEVEL, 0.02);
        assert!(near(released, back, 1e-12), "{released}");
    }
}

/// With all the power there is, the height comes first, down to the least airspeed; with none, up
/// to the greatest.
#[test]
fn a_throttle_at_its_end_leaves_the_height_first() {
    let pitch = |demand: &EnergyDemand, state: &EnergyState| {
        EnergyLoops::new(GAINS).update(demand, state, 0.02).0
    };
    // 0.15 of slope asked for by height, 0.2 g by speed, and nothing found: the slope is kept.
    let mut state = LEVEL;
    state.height_m = 92.5;
    let climbing = pitch(&hold(100.0, 40.0), &state);
    let slowing = -0.5 * 4.0 / G; // to 16 m/s, no faster than this
    let speeding: f64 = (-0.15_f64).max(slowing);
    assert!(
        near(climbing, 0.05 + 0.15 + 0.5 * (0.15 - speeding), 1e-12),
        "{climbing}"
    );
    // At the least airspeed there is none to give, so no climb.
    state.airspeed_m_s = 16.0;
    state.height_m = 94.0;
    let spent = pitch(&hold(100.0, 40.0), &state);
    assert!(near(spent, 0.05, 1e-12), "{spent}");
    // Descending without power, the airspeed may rise to its greatest, and no further.
    let mut high = LEVEL;
    high.height_m = 107.5;
    let descending = pitch(&hold(100.0, 0.0), &high);
    assert!(
        near(descending, 0.05 - 0.15 - 0.5 * (0.15 + 0.15), 1e-12),
        "{descending}"
    );
    high.airspeed_m_s = 25.0;
    let fast = pitch(&hold(100.0, 0.0), &high);
    assert!(near(fast, 0.05, 1e-12), "{fast}");
}

/// The acceleration found is a first-order lag of half a second behind the true one.
#[test]
fn the_acceleration_is_filtered() {
    let mut loops = EnergyLoops::new(EnergyGains {
        i: 0.0,
        speed_per_s: 0.0,
        ..GAINS
    });
    let mut state = LEVEL;
    let throttle =
        |own: &mut EnergyLoops, now: &EnergyState| own.update(&hold(100.0, 20.0), now, 0.001).1;
    assert!(near(throttle(&mut loops, &state), 0.5, 1e-12));
    let rate = 0.1 * G;
    let mut found = 0.0;
    for _ in 0..500 {
        state.airspeed_m_s += rate * 0.001;
        found = 0.5 - throttle(&mut loops, &state);
    }
    // After one time constant, 1 − 1/e of 0.1 g times the throttle's gain.
    let wanted = 2.0 * 0.1 * (1.0 - libm::exp(-1.0));
    assert!(near(found, wanted, 0.002), "{found} {wanted}");
}

/// Speeding up while climbing: what is found counts in both loops, and at full throttle it is the
/// energy there is to share.
#[test]
fn an_acceleration_counts_with_the_climb() {
    let after = |demand: &EnergyDemand, climb_m_s: f64| {
        let mut loops = EnergyLoops::new(GAINS);
        loops.update(&hold(100.0, 20.0), &LEVEL, 0.5);
        let mut state = LEVEL;
        state.airspeed_m_s = 21.0;
        state.climb_m_s = climb_m_s;
        loops.update(demand, &state, 0.5)
    };
    // 1 m/s gained over the filter's half second and the step's, in units of gravity.
    let gained = 1.0 / G;
    let (pitch, throttle) = after(&hold(100.0, 21.0), 0.0);
    assert!(near(throttle, 0.5 - 2.0 * gained, 1e-12), "{throttle}");
    assert!(near(pitch, 0.05 + 0.5 * gained, 1e-12), "{pitch}");
    // At full throttle a slope of 0.2 is kept, and the speed gives what is missing for it.
    let (up, full) = after(&hold(900.0, 21.0), 0.42);
    let given = 0.2 - (0.02 + gained);
    let error = 0.5 * (0.2 - 0.02 + given + gained);
    assert!(near(full, 1.0, 1e-12), "{full}");
    assert!(near(up, 0.05 + 0.2 + error, 1e-12), "{up}");
}
