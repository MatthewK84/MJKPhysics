//! Where shapes touch: one point at a corner, up to four over a face, the same ones from step to
//! step.

use mjk_contact::{Contact, Feature, Line, Manifold, Placed, Shape, distance, manifold};
use mjk_math::{EulerAngles, Part, Rotation, Vec3, World};
use proptest::prelude::*;

type Failure = Box<dyn std::error::Error>;

fn turned(yaw_rad: f64, pitch_rad: f64, roll_rad: f64) -> Rotation<World, Part> {
    Rotation::from_euler(EulerAngles {
        yaw_rad,
        pitch_rad,
        roll_rad,
    })
}

fn placed(shape: &Shape, position_m: [f64; 3], q_wp: Rotation<World, Part>) -> Placed<'_> {
    Placed {
        shape,
        position_m: Vec3::from_array(position_m),
        q_wp,
    }
}

fn level(shape: &Shape, position_m: [f64; 3]) -> Placed<'_> {
    placed(shape, position_m, Rotation::identity())
}

/// The points' places on the map, sorted, to a micrometer.
fn places(found: &Manifold) -> Vec<[i64; 2]> {
    let micrometers = |m: f64| format!("{:.0}", m * 1e6).parse().unwrap_or(i64::MAX);
    let mut places: Vec<[i64; 2]> = found
        .contacts()
        .map(|contact| [contact.position_m.x, contact.position_m.y].map(micrometers))
        .collect();
    places.sort_unstable();
    places
}

fn features(found: &Manifold) -> Vec<Feature> {
    found.contacts().map(|contact| contact.feature).collect()
}

/// A prism 1 m tall about its axis over the hull of `points`.
fn prism(points: &[(f64, f64)]) -> Option<Shape> {
    let ends = points
        .iter()
        .flat_map(|(x, y)| [Vec3::new(*x, *y, -0.5), Vec3::new(*x, *y, 0.5)]);
    Shape::hull(&ends.collect::<Vec<_>>()).ok()
}

/// A prism over a regular polygon of radius 1 m.
fn polygon(sides: u32) -> Option<Shape> {
    let corner = |step: u32| {
        let angle = f64::from(step) * std::f64::consts::TAU / f64::from(sides);
        (libm::cos(angle), libm::sin(angle))
    };
    prism(&(0..sides).map(corner).collect::<Vec<_>>())
}

/// Two faces of 63 corners, turned by half a side, cross at 126 points: no outline has more.
#[test]
fn the_most_corners_a_face_can_have_still_fit() -> Result<(), Failure> {
    let rim = (0..63_u32).map(|step| {
        let angle = f64::from(step) * std::f64::consts::TAU / 63.0;
        Vec3::new(libm::cos(angle), libm::sin(angle), 0.0)
    });
    let cone = Shape::hull(&rim.chain([Vec3::new(0.0, 0.0, 1.0)]).collect::<Vec<_>>())?;
    let below = level(&cone, [0.0, 0.0, 0.0]);
    let half_side = std::f64::consts::PI / 63.0;
    let above = placed(
        &cone,
        [0.0, 0.0, 0.01],
        turned(half_side, 0.0, std::f64::consts::PI),
    );
    let found = manifold(&above, &below, 0.0).ok_or("contact")?;
    let points: Vec<Vec3<World>> = found.contacts().map(|contact| contact.position_m).collect();
    assert_eq!(points.len(), 4);
    // Four that stand for the whole circle lie on opposite sides of it.
    let middle = points.iter().fold(Vec3::zero(), |sum, at| sum + *at) * 0.25;
    assert!(middle.norm() < 0.1, "{points:?}");
    assert!(points.iter().all(|at| (at.norm() - 1.0).abs() < 0.01));
    Ok(())
}

#[test]
fn a_box_rests_on_a_smaller_one_at_the_smaller_ones_corners() -> Result<(), Failure> {
    let large = Shape::cuboid([1.0, 1.0, 0.5])?;
    let small = Shape::cuboid([0.3, 0.2, 0.5])?;
    let below = level(&small, [0.1, 0.0, 0.0]);
    let above = level(&large, [0.0, 0.0, -0.99]);
    for (first, second, down) in [(&above, &below, 1.0), (&below, &above, -1.0)] {
        let found = manifold(first, second, 0.0).ok_or("contact")?;
        assert_eq!(found.normal, Vec3::new(0.0, 0.0, down));
        let corners = [
            [-200_000, -200_000],
            [-200_000, 200_000],
            [400_000, -200_000],
            [400_000, 200_000],
        ];
        assert_eq!(places(&found), corners);
        for contact in found.contacts() {
            assert!((contact.distance_m + 0.01).abs() < 1e-12, "{contact:?}");
            assert!((contact.position_m.z + 0.495).abs() < 1e-12, "{contact:?}");
        }
    }
    Ok(())
}

#[test]
fn boxes_that_overlap_in_part_touch_where_their_outlines_cross() -> Result<(), Failure> {
    let cube = Shape::cuboid([0.5, 0.5, 0.5])?;
    let below = level(&cube, [0.0, 0.0, 0.0]);
    let above = level(&cube, [0.25, -0.1, -1.0]);
    let found = manifold(&above, &below, 0.0).ok_or("contact")?;
    let corners = [
        [-250_000, -500_000],
        [-250_000, 400_000],
        [500_000, -500_000],
        [500_000, 400_000],
    ];
    assert_eq!(places(&found), corners);
    // One corner is each box's own, and two are where an edge crosses a side.
    let lines = |kind: fn(&Line) -> bool| {
        let all = features(&found);
        all.iter()
            .flat_map(|feature| feature.lines)
            .filter(kind)
            .count()
    };
    assert_eq!(lines(|line| matches!(line, Line::Own(_))), 4);
    assert_eq!(lines(|line| matches!(line, Line::Side(_))), 4);
    // Shifted and lifted a little, the same things touch.
    let shifted = level(&cube, [0.251, -0.102, -1.0005]);
    let next = manifold(&shifted, &below, 0.01).ok_or("contact")?;
    assert_eq!(features(&found), features(&next));
    Ok(())
}

/// Boxes of one size on top of each other keep the same points as rounding shifts them, and
/// contact is found within the margin, not beyond.
#[test]
fn a_stack_keeps_its_points() -> Result<(), Failure> {
    let cube = Shape::cuboid([0.5, 0.5, 0.5])?;
    let below = level(&cube, [0.0, 0.0, 0.0]);
    let first = manifold(&level(&cube, [0.0, 0.0, -1.0]), &below, 0.0).ok_or("contact")?;
    assert_eq!(first.contacts().count(), 4);
    for shift in [-1e-9, -1e-12, 1e-12, 1e-9] {
        let above = level(&cube, [shift, -shift, -1.0 - shift]);
        let found = manifold(&above, &below, 1e-6).ok_or("contact")?;
        assert_eq!(features(&found), features(&first), "{shift} m");
    }
    let lifted = level(&cube, [0.0, 0.0, -1.02]);
    assert!(manifold(&lifted, &below, 0.019).is_none());
    assert_eq!(
        manifold(&lifted, &below, 0.021).map(|found| found.contacts().count()),
        Some(4)
    );
    Ok(())
}

/// Tilted on the ground, only the corners within the margin count, each at its own height.
#[test]
fn a_tilted_box_touches_the_ground_along_its_low_edge() -> Result<(), Failure> {
    let cube = Shape::cuboid([0.5, 0.5, 0.5])?;
    let ground = level(&Shape::HalfSpace, [0.0, 0.0, 0.0]);
    let low = |tilt: f64| 0.5 * (libm::cos(tilt) + libm::sin(tilt));
    let tilted = placed(&cube, [0.0, 0.0, -low(0.05)], turned(0.0, 0.05, 0.0));
    let along = manifold(&tilted, &ground, 0.01).ok_or("contact")?;
    assert_eq!(along.normal, Vec3::new(0.0, 0.0, 1.0));
    assert_eq!(along.contacts().count(), 2);
    let whole = manifold(&tilted, &ground, 0.06).ok_or("contact")?;
    let mut heights: Vec<f64> = whole.contacts().map(|contact| contact.distance_m).collect();
    heights.sort_by(f64::total_cmp);
    let high = libm::sin(0.05);
    for (height, wanted) in heights.iter().zip([0.0, 0.0, high, high]) {
        assert!((height - wanted).abs() < 1e-12, "{heights:?}");
    }
    assert_eq!(heights.len(), 4);
    Ok(())
}

/// Of the twelve corners of a round post, four that lie far apart stand for all.
#[test]
fn a_face_of_many_corners_rests_on_four() -> Result<(), Failure> {
    let post = polygon(12).ok_or("a prism")?;
    let ground = level(&Shape::HalfSpace, [0.0, 0.0, 0.0]);
    let sunk = placed(&post, [0.0, 0.0, -0.49], turned(0.3, 0.001, 0.0));
    let found = manifold(&ground, &sunk, 0.0).ok_or("contact")?;
    let points: Vec<Contact> = found.contacts().copied().collect();
    assert_eq!(points.len(), 4);
    let deepest = distance(&ground, &sunk).distance_m;
    let first = points.first().ok_or("a point")?;
    assert!((first.distance_m - deepest).abs() < 1e-12, "{points:?}");
    for (index, point) in points.iter().enumerate() {
        for other in points.iter().skip(index + 1) {
            let apart = (point.position_m - other.position_m).norm();
            assert!(apart > 1.0, "{apart} m between {point:?} and {other:?}");
        }
    }
    // The middle lies well inside, so the post does not rock.
    for side in [[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]] {
        let [x, y] = side;
        let reach = |point: &Contact| x * point.position_m.x + y * point.position_m.y;
        let farthest = points.iter().map(reach).fold(f64::NEG_INFINITY, f64::max);
        assert!(farthest > 0.4, "{farthest} m toward {side:?}");
    }
    Ok(())
}

#[test]
fn a_lying_rod_touches_at_two_points_and_a_standing_one_at_one() -> Result<(), Failure> {
    let rod = Shape::capsule(0.5, 0.1)?;
    let slab = Shape::cuboid([1.0, 1.0, 0.5])?;
    let quarter = std::f64::consts::FRAC_PI_2;
    for ground in [
        level(&Shape::HalfSpace, [0.0; 3]),
        level(&slab, [0.0, 0.0, 0.5]),
    ] {
        let lying = placed(&rod, [0.2, 0.0, -0.09], turned(0.0, quarter, 0.0));
        let found = manifold(&lying, &ground, 0.0).ok_or("contact")?;
        assert_eq!(places(&found), [[-300_000, 0], [700_000, 0]]);
        assert!(
            found
                .contacts()
                .all(|contact| (contact.distance_m + 0.01).abs() < 1e-9)
        );
        assert!((found.normal.z - 1.0).abs() < 1e-9);
        let standing = level(&rod, [0.2, 0.0, -0.59]);
        let below = manifold(&standing, &ground, 0.0).ok_or("contact")?;
        assert_eq!(places(&below), [[200_000, 0]]);
        let ball = Shape::sphere(0.1)?;
        let resting = manifold(&level(&ball, [0.2, 0.0, -0.09]), &ground, 0.0);
        assert_eq!(places(&resting.ok_or("contact")?), [[200_000, 0]]);
    }
    // Half over the rim, it touches up to the rim.
    let over = placed(&rod, [1.1, 0.0, -0.099], turned(0.0, quarter, 0.0));
    let found = manifold(&over, &level(&slab, [0.0, 0.0, 0.5]), 0.0).ok_or("contact")?;
    assert_eq!(places(&found), [[600_000, 0], [1_000_000, 0]]);
    let back = placed(&rod, [-1.1, 0.0, -0.099], turned(0.0, quarter, 0.0));
    let found_back = manifold(&back, &level(&slab, [0.0, 0.0, 0.5]), 0.0).ok_or("contact")?;
    assert_eq!(places(&found_back), [[-1_000_000, 0], [-600_000, 0]]);
    Ok(())
}

#[test]
fn crossed_edges_touch_at_one_point() -> Result<(), Failure> {
    let cube = Shape::cuboid([0.5, 0.5, 0.5])?;
    let eighth = std::f64::consts::FRAC_PI_4;
    let half = 0.5_f64.sqrt();
    // One with an edge up along east, the other with an edge down along north.
    let below = placed(&cube, [0.0, 0.0, 0.0], turned(0.0, eighth, 0.0));
    let above = placed(
        &cube,
        [0.1, 0.2, -2.0 * half + 0.01],
        turned(0.0, 0.0, eighth),
    );
    let found = manifold(&above, &below, 0.0).ok_or("contact")?;
    assert_eq!(places(&found), [[0, 200_000]]);
    assert!((found.normal.z - 1.0).abs() < 1e-9, "{found:?}");
    let contact = found.contacts().next().ok_or("a point")?;
    assert!((contact.distance_m + 0.01).abs() < 1e-9, "{contact:?}");
    assert_eq!(contact.feature, Feature::default());
    let flipped = found.flipped();
    assert_eq!(flipped.normal, -found.normal);
    for (own, other) in features(&found).iter().zip(features(&flipped)) {
        assert_eq!(own.lines, other.lines);
        assert_ne!(own.on_second, other.on_second);
    }
    Ok(())
}

/// How far a point lies outside a prism of `prism`, m.
fn outside_m(shape: &Placed<'_>, point: Vec3<World>) -> f64 {
    let Shape::Hull(hull) = shape.shape else {
        return f64::NAN;
    };
    let own = shape.q_wp.inverse().rotate(point - shape.position_m);
    let heights = hull
        .faces()
        .iter()
        .map(|face| face.normal.dot(own) - face.offset_m);
    heights.fold(f64::NEG_INFINITY, f64::max)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(2000))]

    /// Prisms stacked with a turn between them: every point lies in both outlines, no corner that
    /// lies in both is much nearer the other's side than the four, and the order does not matter.
    #[test]
    fn stacked_prisms_touch_where_both_are(
        lower in prop::collection::vec((-1.0..1.0_f64, -1.0..1.0_f64), 3..12),
        upper in prop::collection::vec((-1.0..1.0_f64, -1.0..1.0_f64), 3..12),
        (yaw, x, y, gap) in (-3.0..3.0_f64, -0.5..0.5_f64, -0.5..0.5_f64, -0.01..0.01_f64),
    ) {
        let (Some(lower), Some(upper)) = (prism(&lower), prism(&upper)) else {
            return Ok(());
        };
        let below = level(&lower, [0.0, 0.0, 0.0]);
        let above = placed(&upper, [x, y, -1.0 - gap], turned(yaw, 0.0, 0.0));
        let Some(found) = manifold(&above, &below, 0.02) else {
            return Ok(());
        };
        // Face to face, and not just past each other.
        if found.normal.z < 1.0 - 1e-9 {
            return Ok(());
        }
        let turned = manifold(&below, &above, 0.02).ok_or_else(|| TestCaseError::fail("contact"))?;
        prop_assert!((turned.normal + found.normal).norm() < 1e-9);
        for contact in found.contacts().chain(turned.contacts()) {
            prop_assert!((contact.distance_m - gap).abs() < 1e-9, "{contact:?}");
            for shape in [&below, &above] {
                let outside = outside_m(shape, contact.position_m);
                prop_assert!(outside < 0.5 * gap.abs() + 2e-6, "{outside} m out: {contact:?}");
            }
        }
        // A corner that grazes a side may count from one side only.
        let counts = [&found, &turned].map(|one| one.contacts().count());
        prop_assert!(counts.iter().all(|count| (1..=4).contains(count)));
        prop_assert!(counts[0].abs_diff(counts[1]) <= 1, "{:?}", counts);
    }
}
