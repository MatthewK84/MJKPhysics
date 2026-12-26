//! Shapes and hulls, and the distance in the arrangements that chance does not find: faces in one
//! plane, centers in one place, surfaces that touch.

use mjk_contact::{
    ConvexHull, MAX_HULL_POINTS, Placed, Shape, ShapeError, distance, general_distance,
};
use mjk_math::{EulerAngles, Part, Rotation, Vec3, World};

type Failure = Box<dyn std::error::Error>;

fn placed(shape: &Shape, position_m: [f64; 3]) -> Placed<'_> {
    Placed {
        shape,
        position_m: Vec3::from_array(position_m),
        q_wp: Rotation::identity(),
    }
}

/// `shape` pitched by a quarter turn, so that its `z` axis lies along north.
fn lying(shape: &Shape, position_m: [f64; 3]) -> Placed<'_> {
    let quarter = EulerAngles {
        yaw_rad: 0.0,
        pitch_rad: std::f64::consts::FRAC_PI_2,
        roll_rad: 0.0,
    };
    Placed {
        q_wp: Rotation::from_euler(quarter),
        ..placed(shape, position_m)
    }
}

fn hull_of(shape: Shape) -> Result<ConvexHull, Failure> {
    match shape {
        Shape::Hull(hull) => Ok(hull),
        Shape::Round(_) | Shape::HalfSpace => Err("not a hull".into()),
    }
}

/// Fails unless every face is flat, faces out, and turns counterclockwise as seen from outside.
fn well_formed(hull: &ConvexHull) -> Result<(), Failure> {
    for face in hull.faces() {
        let corner = |index: &usize| hull.corners_m().get(*index).copied();
        let corners: Option<Vec<Vec3<Part>>> = face.corners.iter().map(corner).collect();
        let corners = corners.ok_or("a corner of the hull")?;
        let turns = |step: usize| corners.iter().cycle().skip(step).take(corners.len());
        for ((a, b), c) in turns(0).zip(turns(1)).zip(turns(2)) {
            let turn = (*b - *a).cross(*c - *b).dot(face.normal);
            let height = (face.normal.dot(*a) - face.offset_m).abs();
            if turn <= 0.0 || height > 1e-9 {
                return Err(format!("{face:?} turns {turn}, {height} m off").into());
            }
        }
        let above = |other: &Vec3<Part>| face.normal.dot(*other) - face.offset_m > 1e-9;
        if hull.corners_m().iter().any(above) {
            return Err(format!("{face:?} is not outside").into());
        }
    }
    Ok(())
}

#[test]
fn a_box_has_eight_corners_and_six_faces_of_four() {
    let hull = hull_of(Shape::cuboid([1.0, 2.0, 3.0]).expect("a box")).expect("a hull");
    assert_eq!(hull.corners_m().len(), 8);
    assert_eq!(hull.faces().len(), 6);
    assert!(hull.faces().iter().all(|face| face.corners.len() == 4));
    well_formed(&hull).expect("a hull");
    let mut offsets: Vec<f64> = hull.faces().iter().map(|face| face.offset_m).collect();
    offsets.sort_by(f64::total_cmp);
    assert_eq!(offsets, [1.0, 1.0, 2.0, 2.0, 3.0, 3.0]);
}

#[test]
fn a_hull_keeps_only_its_corners() {
    // A prism over a hexagon, with a point inside, points amid its faces and edges, one corner given
    // twice and others again a tenth of a nanometer off.
    let mut points = vec![Vec3::new(0.2, 0.1, 0.5), Vec3::new(-0.1, 0.3, -0.5)];
    for step in 0..6_u32 {
        let angle = f64::from(step) * std::f64::consts::FRAC_PI_3;
        let (x, y) = (libm::cos(angle), libm::sin(angle));
        points.extend([
            Vec3::new(x + 1e-10, y - 1e-10, -0.5),
            Vec3::new(x, y, -0.5),
            Vec3::new(x, y, 0.5),
            Vec3::new(x, y, 0.1),
        ]);
    }
    points.extend([Vec3::zero(), Vec3::new(1.0, 0.0, 0.5)]);
    let hull = ConvexHull::new(&points).expect("a hull");
    assert_eq!(hull.corners_m().len(), 12);
    let mut sides: Vec<usize> = hull.faces().iter().map(|face| face.corners.len()).collect();
    sides.sort_unstable();
    assert_eq!(sides, [4, 4, 4, 4, 4, 4, 6, 6]);
    well_formed(&hull).expect("a hull");
    let top = hull.support_m(Vec3::new(1.0, 0.2, 0.3));
    assert!((top - Vec3::new(1.0, 0.0, 0.5)).norm() < 1e-12, "{top:?}");
}

#[test]
fn a_small_hull_far_from_its_origin_is_found_as_well() {
    let small = [
        [0.0, 0.0, 0.0],
        [1e-3, 0.0, 0.0],
        [0.0, 1e-3, 0.0],
        [0.0, 0.0, 1e-3],
    ];
    let points = small.map(|point| Vec3::from_array(point) + Vec3::new(3.0, -2.0, 1.0));
    let hull = ConvexHull::new(&points).expect("a hull");
    assert_eq!((hull.corners_m().len(), hull.faces().len()), (4, 4));
    well_formed(&hull).expect("a hull");
}

#[test]
fn a_shape_without_a_size_is_refused() {
    let size = |name: &'static str, value_m: f64| Err(ShapeError::Size { name, value_m });
    assert_eq!(Shape::sphere(0.0), size("radius", 0.0));
    assert_eq!(Shape::capsule(-1.0, 1.0), size("half-length", -1.0));
    assert_eq!(
        Shape::capsule(1.0, f64::INFINITY),
        size("radius", f64::INFINITY)
    );
    assert_eq!(Shape::cuboid([1.0, 0.0, 1.0]), size("half-size", 0.0));
    assert!(Shape::sphere(f64::NAN).is_err());
}

#[test]
fn a_hull_needs_enough_points_with_a_volume() {
    let corner = |x: f64, y: f64, z: f64| Vec3::<Part>::new(x, y, z);
    let flat = [
        corner(0.0, 0.0, 0.0),
        corner(1.0, 0.0, 0.0),
        corner(0.0, 1.0, 0.0),
        corner(1.0, 1.0, 0.0),
    ];
    assert_eq!(ConvexHull::new(&flat), Err(ShapeError::Flat));
    assert_eq!(
        ConvexHull::new(&flat[..3]),
        Err(ShapeError::Points { found: 3 })
    );
    let line = [0.0, 1.0, 2.0, 3.0].map(|x| corner(x, x, x));
    assert_eq!(ConvexHull::new(&line), Err(ShapeError::Flat));
    let mut points = vec![corner(0.0, 0.0, 1.0); MAX_HULL_POINTS - 3];
    points.extend(&flat[..3]);
    assert!(ConvexHull::new(&points).is_ok());
    points.push(corner(0.0, 0.0, f64::NAN));
    let found = MAX_HULL_POINTS + 1;
    assert_eq!(ConvexHull::new(&points), Err(ShapeError::Points { found }));
    assert_eq!(ConvexHull::new(&points[5..]), Err(ShapeError::Infinite));
}

#[test]
fn a_refusal_says_what_is_wrong() {
    let says = |error: ShapeError, text: &str| assert_eq!(error.to_string(), text);
    let size = ShapeError::Size {
        name: "radius",
        value_m: -1.0,
    };
    says(size, "the radius must be positive and finite; found -1 m");
    says(
        ShapeError::Points { found: 3 },
        "a hull takes 4 to 64 points; found 3",
    );
    says(ShapeError::Infinite, "a hull's points must be finite");
    says(
        ShapeError::Flat,
        "a hull's points must not lie in one plane",
    );
}

#[test]
fn boxes_with_faces_in_one_plane_part_along_them() {
    let cube = Shape::cuboid([0.5, 0.5, 0.5]).expect("a box");
    let below = placed(&cube, [0.0, 0.0, 0.0]);
    for gap in [-0.3, -1e-3, -1e-6, 1e-6, 1e-3, 0.3] {
        for aside in [0.0, 0.25] {
            let found = distance(&placed(&cube, [aside, 0.0, -1.0 - gap]), &below);
            assert!((found.distance_m - gap).abs() < 1e-9, "{gap} m: {found:?}");
            assert!((found.normal.z - 1.0).abs() < 1e-9, "{gap} m: {found:?}");
        }
    }
    // Faces that touch are zero apart, whichever way the search takes.
    let touching = distance(&placed(&cube, [0.25, 0.0, -1.0]), &below);
    assert!(touching.distance_m.abs() < 1e-9, "{touching:?}");
}

#[test]
fn shapes_about_one_point_part_by_the_shortest_way() {
    let slab = Shape::cuboid([3.0, 2.0, 0.5]).expect("a box");
    let ball = Shape::sphere(0.25).expect("a sphere");
    let rod = Shape::capsule(1.0, 0.25).expect("a capsule");
    let origin = [0.0, 0.0, 0.0];
    let found = distance(&placed(&slab, origin), &placed(&slab, origin));
    assert!((found.distance_m + 1.0).abs() < 1e-9, "{found:?}");
    let within_slab = distance(&placed(&ball, origin), &placed(&slab, origin));
    assert!(
        (within_slab.distance_m + 0.75).abs() < 1e-9,
        "{within_slab:?}"
    );
    assert!(
        (within_slab.normal.z.abs() - 1.0).abs() < 1e-9,
        "{within_slab:?}"
    );
    let same = distance(&placed(&ball, origin), &placed(&ball, origin));
    assert!((same.distance_m + 0.5).abs() < 1e-12, "{same:?}");
    assert!((same.normal.norm() - 1.0).abs() < 1e-12, "{same:?}");
    // Rods in line with each other part sideways, and crossed ones along the line across both.
    let along = distance(&placed(&rod, origin), &placed(&rod, [0.0, 0.0, 0.5]));
    assert!((along.distance_m + 0.5).abs() < 1e-12, "{along:?}");
    assert!(along.normal.z.abs() < 1e-12, "{along:?}");
    let crossed = distance(&placed(&rod, origin), &lying(&rod, origin));
    assert!((crossed.distance_m + 0.5).abs() < 1e-12, "{crossed:?}");
    assert!((crossed.normal.y.abs() - 1.0).abs() < 1e-12, "{crossed:?}");
}

#[test]
fn parallel_rods_are_as_far_apart_as_their_axes() {
    let rod = Shape::capsule(1.0, 0.1).expect("a capsule");
    let one = placed(&rod, [0.0, 0.0, 0.0]);
    let beside = distance(&one, &placed(&rod, [0.5, 0.0, 0.7]));
    assert!((beside.distance_m - 0.3).abs() < 1e-12, "{beside:?}");
    let beyond = distance(&one, &placed(&rod, [0.0, 3.0, 6.0]));
    assert!(
        (beyond.distance_m - (5.0 - 0.2)).abs() < 1e-12,
        "{beyond:?}"
    );
}

#[test]
fn shapes_of_very_different_sizes_meet() {
    // A 1 cm ball on a wall 100 m wide and 0.1 m thick, near its rim.
    let wall = Shape::cuboid([0.05, 50.0, 50.0]).expect("a box");
    let ball = Shape::sphere(0.005).expect("a sphere");
    let stands = placed(&wall, [0.0, 0.0, 0.0]);
    for height in [-0.02, -0.004, 0.0, 0.02] {
        let found = distance(&placed(&ball, [0.055 + height, 49.0, -48.0]), &stands);
        assert!(
            (found.distance_m - height).abs() < 1e-9,
            "{height} m: {found:?}"
        );
        assert!((found.normal.x + 1.0).abs() < 1e-6, "{height} m: {found:?}");
    }
}

#[test]
fn a_ball_below_ground_is_pushed_up() {
    let ball = Shape::sphere(0.5).expect("a sphere");
    let sunk = placed(&ball, [1.0, 2.0, 2.6]);
    let ground = placed(&Shape::HalfSpace, [5.0, -1.0, 3.0]);
    let down = Vec3::<World>::new(0.0, 0.0, 1.0);
    let (found, turned) = (distance(&sunk, &ground), distance(&ground, &sunk));
    assert!((found.distance_m + 0.1).abs() < 1e-12, "{found:?}");
    assert_eq!((found.normal, turned.normal), (down, -down));
    assert_eq!(turned.distance_m.to_bits(), found.distance_m.to_bits());
    assert_eq!((turned.on_a_m, turned.on_b_m), (found.on_b_m, found.on_a_m));
    assert!((found.on_a_m - Vec3::new(1.0, 2.0, 3.1)).norm() < 1e-12);
    assert!((found.on_b_m - Vec3::new(1.0, 2.0, 3.0)).norm() < 1e-12);
}

#[test]
fn half_spaces_never_meet() {
    let ground = placed(&Shape::HalfSpace, [0.0, 0.0, 0.0]);
    let found = distance(&ground, &ground);
    assert!(found.distance_m.is_infinite() && found.distance_m > 0.0);
    assert_eq!(found.normal, Vec3::<World>::new(0.0, 0.0, 1.0));
}

#[test]
fn the_general_way_has_no_answer_for_two_points_in_one_place() {
    // Their difference has no volume, so no side shows the way out; the closed form chooses one.
    let ball = Shape::sphere(0.25).expect("a sphere");
    let one = placed(&ball, [1.0, 2.0, 3.0]);
    assert!(general_distance(&one, &one).distance_m.is_infinite());
    assert!((distance(&one, &one).distance_m + 0.5).abs() < 1e-12);
}
