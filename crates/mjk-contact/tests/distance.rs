//! The distance between shapes against closed forms, separating axes and a proof of its own.

use mjk_contact::{ConvexHull, Placed, Separation, Shape, distance, general_distance};
use mjk_math::{Part, Quat, Rotation, UnitQuat, Vec3, World};
use proptest::prelude::*;

/// A position or direction within `reach` of the origin along each axis.
fn within(reach: f64) -> impl Strategy<Value = Vec3<World>> {
    let along = -reach..reach;
    (along.clone(), along.clone(), along).prop_map(|(x, y, z)| Vec3::new(x, y, z))
}

fn turned() -> impl Strategy<Value = Rotation<World, Part>> {
    let part = -1.0..1.0_f64;
    (part.clone(), part.clone(), part.clone(), part)
        .prop_filter_map("a rotation", |(w, x, y, z)| {
            UnitQuat::new(Quat::new(w, x, y, z)).map(Rotation::from_unit_quat)
        })
}

/// Boxes and hulls of 4 to 14 points.
fn hulls() -> impl Strategy<Value = Shape> {
    let size = 0.05..1.0_f64;
    let boxes = (size.clone(), size.clone(), size)
        .prop_filter_map("a box", |(x, y, z)| Shape::cuboid([x, y, z]).ok());
    let point = within(1.0).prop_map(|at| Vec3::<Part>::from_array(at.to_array()));
    let others = prop::collection::vec(point, 4..15)
        .prop_filter_map("a hull", |points| Shape::hull(&points).ok());
    prop_oneof![boxes, others]
}

fn rounds() -> impl Strategy<Value = Shape> {
    let size = 0.05..1.0_f64;
    let spheres = size
        .clone()
        .prop_filter_map("a sphere", |radius| Shape::sphere(radius).ok());
    let capsules = (size.clone(), size).prop_filter_map("a capsule", |(half, radius)| {
        Shape::capsule(half, radius).ok()
    });
    prop_oneof![spheres, capsules]
}

const fn at(shape: &Shape, position_m: Vec3<World>, q_wp: Rotation<World, Part>) -> Placed<'_> {
    Placed {
        shape,
        position_m,
        q_wp,
    }
}

/// The highest point of a shape along a direction, m.
fn reach_m(placed: &Placed<'_>, along: Vec3<World>) -> f64 {
    let own = placed.q_wp.inverse().rotate(along);
    let core = placed.q_wp.rotate(placed.shape.core_support_m(own));
    along.dot(placed.position_m + core) + placed.shape.radius_m()
}

/// How far the second shape lies beyond the first along a direction, m: never more than their
/// distance, or minus their depth.
fn gap_m(a: &Placed<'_>, b: &Placed<'_>, along: Vec3<World>) -> f64 {
    -reach_m(b, -along) - reach_m(a, along)
}

/// How far a point lies outside a hull's faces, or a round shape's surface, m.
fn outside_m(placed: &Placed<'_>, point: Vec3<World>) -> f64 {
    let own = placed.q_wp.inverse().rotate(point - placed.position_m);
    match placed.shape {
        Shape::Hull(hull) => {
            let heights = hull
                .faces()
                .iter()
                .map(|face| face.normal.dot(own) - face.offset_m);
            heights.fold(f64::NEG_INFINITY, f64::max)
        }
        Shape::Round(round) => {
            let nearest = Vec3::new(0.0, 0.0, own.z.clamp(-round.half_m(), round.half_m()));
            (own - nearest).norm() - round.radius_m()
        }
        Shape::HalfSpace => -own.z,
    }
}

/// Fails unless `found` holds together: its points lie on their shapes, as far apart as it says
/// along its normal, and nothing of the shapes reaches past them. For shapes that are apart this
/// proves the distance: the points show it is no more, the planes through them that it is no less.
fn holds(a: &Placed<'_>, b: &Placed<'_>, found: &Separation) -> Result<(), TestCaseError> {
    let least = 1e-9;
    prop_assert!((found.normal.norm() - 1.0).abs() < least, "{found:?}");
    let between = found.on_b_m - found.on_a_m;
    let along = found.normal * found.distance_m;
    prop_assert!((between - along).norm() < least, "{found:?}");
    let gap = gap_m(a, b, found.normal);
    prop_assert!((gap - found.distance_m).abs() < least, "{gap} m, {found:?}");
    let (one, other) = (outside_m(a, found.on_a_m), outside_m(b, found.on_b_m));
    prop_assert!(one.abs() < least, "{one} m from the first, {found:?}");
    prop_assert!(other.abs() < least, "{other} m from the second, {found:?}");
    Ok(())
}

/// The directions of a hull's faces and edges, in the world.
fn directions(placed: &Placed<'_>, hull: &ConvexHull) -> [Vec<Vec3<World>>; 2] {
    let world = |own: Vec3<Part>| placed.q_wp.rotate(own);
    let faces = hull.faces().iter().map(|face| world(face.normal)).collect();
    let corner = |index: usize| hull.corners_m().get(index).copied().unwrap_or_default();
    let mut edges = Vec::new();
    for face in hull.faces() {
        let next = face.corners.iter().cycle().skip(1);
        for (from, to) in face.corners.iter().zip(next) {
            edges.push(world(corner(*to) - corner(*from)));
        }
    }
    [faces, edges]
}

/// The widest gap between two hulls along any axis that can hold it when they overlap: a face's
/// normal or the line across two edges.
fn widest_gap_m(a: &Placed<'_>, b: &Placed<'_>) -> Option<f64> {
    let (Shape::Hull(one), Shape::Hull(other)) = (a.shape, b.shape) else {
        return None;
    };
    let [faces_a, edges_a] = directions(a, one);
    let [faces_b, edges_b] = directions(b, other);
    let across = edges_a
        .iter()
        .flat_map(|edge| edges_b.iter().map(|other_edge| edge.cross(*other_edge)))
        .filter(|axis| axis.norm() > 1e-9)
        .filter_map(Vec3::normalized);
    let axes = faces_a.into_iter().chain(faces_b).chain(across);
    axes.flat_map(|axis| [axis, -axis])
        .map(|axis| gap_m(a, b, axis))
        .reduce(f64::max)
}

/// The distance of a point from a segment's points `from + s·along`, `s` in 0..=1, m.
fn from_segment_m(point: Vec3<World>, from: Vec3<World>, along: Vec3<World>) -> f64 {
    let share = (point - from).dot(along) / along.norm_squared();
    let nearest = if share.is_finite() {
        share.clamp(0.0, 1.0)
    } else {
        0.0
    };
    (point - from - along * nearest).norm()
}

/// The distance between the segments of two round shapes, m: at a segment's end, or where the line
/// across both meets both.
fn between_segments_m(a: &Placed<'_>, b: &Placed<'_>) -> f64 {
    let ends = |placed: &Placed<'_>| {
        let half = placed
            .q_wp
            .rotate(placed.shape.core_support_m(Vec3::new(0.0, 0.0, 1.0)));
        (placed.position_m - half, half * 2.0)
    };
    let ((from_a, along_a), (from_b, along_b)) = (ends(a), ends(b));
    let at_ends = [
        from_segment_m(from_a, from_b, along_b),
        from_segment_m(from_a + along_a, from_b, along_b),
        from_segment_m(from_b, from_a, along_a),
        from_segment_m(from_b + along_b, from_a, along_a),
    ];
    let across = along_a.cross(along_b);
    let apart = from_b - from_a;
    let share_a = apart.cross(along_b).dot(across) / across.norm_squared();
    let share_b = apart.cross(along_a).dot(across) / across.norm_squared();
    let meets = (0.0..=1.0).contains(&share_a) && (0.0..=1.0).contains(&share_b);
    let middle = if meets {
        (apart.dot(across) / across.norm()).abs()
    } else {
        f64::INFINITY
    };
    at_ends.into_iter().fold(middle, f64::min)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(2000))]

    #[test]
    fn hulls_are_as_far_apart_as_their_points_and_planes_prove(
        (one, other) in (hulls(), hulls()),
        (place, turn_a, turn_b) in (within(2.5), turned(), turned()),
    ) {
        let (a, b) = (at(&one, Vec3::zero(), turn_a), at(&other, place, turn_b));
        let found = distance(&a, &b);
        holds(&a, &b, &found)?;
        if found.distance_m < 0.0 {
            let widest = widest_gap_m(&a, &b).unwrap_or(f64::NAN);
            prop_assert!((found.distance_m - widest).abs() < 1e-8, "{widest} m, {found:?}");
        }
    }

    #[test]
    fn round_shapes_meet_hulls(
        (round, hull) in (rounds(), hulls()),
        (place, turn_a, turn_b) in (within(2.0), turned(), turned()),
    ) {
        let (a, b) = (at(&round, place, turn_a), at(&hull, Vec3::zero(), turn_b));
        let found = distance(&a, &b);
        holds(&a, &b, &found)?;
        if matches!(&round, Shape::Round(core) if core.half_m() == 0.0) && found.distance_m < -round.radius_m() {
            // The sphere's center is inside: the way out is through the nearest face.
            let exact = outside_m(&b, place) - round.radius_m();
            prop_assert!((found.distance_m - exact).abs() < 1e-9, "{exact} m, {found:?}");
        }
    }

    #[test]
    fn round_shapes_are_as_far_apart_as_their_segments(
        (one, other) in (rounds(), rounds()),
        (place, turn_a, turn_b) in (within(2.0), turned(), turned()),
    ) {
        let (a, b) = (at(&one, Vec3::zero(), turn_a), at(&other, place, turn_b));
        let found = distance(&a, &b);
        holds(&a, &b, &found)?;
        let exact = between_segments_m(&a, &b) - one.radius_m() - other.radius_m();
        prop_assert!((found.distance_m - exact).abs() < 1e-9, "{exact} m, {found:?}");
        let general = general_distance(&a, &b);
        prop_assert!((general.distance_m - exact).abs() < 1e-9, "{exact} m, {general:?}");
    }

    #[test]
    fn the_ground_meets_a_shape_at_its_lowest_point(
        shape in prop_oneof![hulls(), rounds()],
        (place, turn_a, turn_g) in (within(2.0), turned(), turned()),
    ) {
        let (a, ground) = (at(&shape, place, turn_a), at(&Shape::HalfSpace, Vec3::zero(), turn_g));
        let down = turn_g.rotate(Vec3::new(0.0, 0.0, 1.0));
        let found = distance(&a, &ground);
        prop_assert!((found.distance_m + reach_m(&a, down)).abs() < 1e-12, "{found:?}");
        prop_assert!((found.normal - down).norm() < 1e-12, "{found:?}");
        prop_assert!(outside_m(&a, found.on_a_m).abs() < 1e-9, "{found:?}");
        prop_assert!(outside_m(&ground, found.on_b_m).abs() < 1e-9, "{found:?}");
        let between = found.on_b_m - found.on_a_m - found.normal * found.distance_m;
        prop_assert!(between.norm() < 1e-12, "{found:?}");
        prop_assert_eq!(distance(&ground, &a), found.flipped());
    }

    #[test]
    fn it_matters_little_which_comes_first_or_where_they_are(
        (one, other) in (hulls(), prop_oneof![hulls(), rounds()]),
        (place, turn_a, turn_b) in (within(2.0), turned(), turned()),
    ) {
        let (a, b) = (at(&one, Vec3::zero(), turn_a), at(&other, place, turn_b));
        let found = distance(&a, &b);
        prop_assert!((distance(&b, &a).distance_m - found.distance_m).abs() < 1e-9);
        let far = Vec3::new(5e4, -3e4, 2e3);
        let (far_a, far_b) = (at(&one, far, turn_a), at(&other, far + place, turn_b));
        prop_assert!((distance(&far_a, &far_b).distance_m - found.distance_m).abs() < 1e-9);
    }
}
