//! What rays and moving shapes meet first
//! ([#56](https://github.com/MatthewK84/MJKPhysics/issues/56)).

use mjk_contact::{HeightField, Hit, Placed, Ray, Shape, distance, ray_cast, shape_cast};
use mjk_math::{EulerAngles, Part, Rotation, Vec3, World};
use proptest::prelude::*;

type Failure = Box<dyn std::error::Error>;

/// How small a ball stands for a point, m.
const POINT_M: f64 = 1e-6;

fn shapes() -> impl Strategy<Value = Shape> {
    let size = || 0.1..1.0_f64;
    prop_oneof![
        size().prop_filter_map("a sphere", |r| Shape::sphere(r).ok()),
        (size(), size()).prop_filter_map("a capsule", |(half, r)| Shape::capsule(half, r).ok()),
        prop::array::uniform3(size()).prop_filter_map("a box", |half| Shape::cuboid(half).ok()),
        prop::collection::vec(prop::array::uniform3(-1.0..1.0_f64), 6..16)
            .prop_map(|points| points.into_iter().map(Vec3::from_array).collect::<Vec<_>>())
            .prop_filter_map("a hull", |points| Shape::hull(&points).ok()),
        Just(Shape::HalfSpace),
    ]
}

fn turn() -> impl Strategy<Value = Rotation<World, Part>> {
    prop::array::uniform3(-3.0..3.0_f64).prop_map(|[yaw_rad, pitch_rad, roll_rad]| {
        Rotation::from_euler(EulerAngles {
            yaw_rad,
            pitch_rad,
            roll_rad,
        })
    })
}

fn along(origin: [f64; 3], direction: [f64; 3], length_m: f64) -> Option<Ray> {
    Some(Ray {
        origin_m: Vec3::from_array(origin),
        direction: Vec3::from_array(direction).normalized()?,
        length_m,
    })
}

fn at(shape: &Shape, position_m: Vec3<World>) -> Placed<'_> {
    Placed {
        shape,
        position_m,
        q_wp: Rotation::identity(),
    }
}

/// How far `point` is from the surface of `solid`, m; negative inside.
fn apart_m(solid: &Placed<'_>, point: Vec3<World>) -> Option<f64> {
    let dot = Shape::sphere(POINT_M).ok()?;
    Some(distance(solid, &at(&dot, point)).distance_m + POINT_M)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(2_000))]

    /// A hit lies on the surface, with nothing before it and the solid behind; a miss has nothing
    /// at all.
    #[test]
    fn a_ray_stops_where_the_shape_begins(
        shape in shapes(),
        q_wp in turn(),
        origin in prop::array::uniform3(-3.0..3.0_f64),
        aim in prop::array::uniform3(-1.0..1.0_f64),
        length_m in 0.0..8.0_f64,
    ) {
        let solid = Placed { shape: &shape, position_m: Vec3::new(0.2, -0.1, 0.3), q_wp };
        let toward = [0, 1, 2].map(|axis: usize| {
            aim.get(axis).copied().unwrap_or_default() - origin.get(axis).copied().unwrap_or_default()
        });
        let Some(ray) = along(origin, toward, length_m) else {
            return Ok(());
        };
        let apart = |way_m: f64| apart_m(&solid, ray.at_m(way_m)).unwrap_or(f64::NAN);
        let hit = ray_cast(&ray, &solid);
        // Nothing to look at before a hit at once.
        let reach_m = hit.map_or(ray.length_m, |found| found.distance_m);
        for step in 0..20_u32 {
            let way_m = reach_m * f64::from(step) / 20.0;
            prop_assert!(reach_m <= 0.0 || apart(way_m) > -1e-7, "{:?} {}", hit, way_m);
        }
        let Some(Hit { distance_m, normal }) = hit else {
            return Ok(());
        };
        let start_m = apart(0.0);
        if start_m < 1e-7 {
            // Inside; on the surface itself, rounding decides.
            prop_assert!(distance_m < 1e-7);
            prop_assert!(start_m > -1e-7 || normal == -ray.direction);
            return Ok(());
        }
        prop_assert!((0.0..=length_m).contains(&distance_m));
        prop_assert!(apart(distance_m).abs() < 1e-7, "{}", apart(distance_m));
        prop_assert!(normal.dot(ray.direction) <= 1e-9);
        // The surface is a millimeter below a point a millimeter out along the normal.
        let out = apart_m(&solid, ray.at_m(distance_m) + normal * 1e-3).unwrap_or(f64::NAN);
        prop_assert!((out - 1e-3).abs() < 1e-7, "{}", out);
    }

    /// A ball that moves meets a shape where a ray meets the shape as much larger.
    #[test]
    fn a_ball_that_moves_stops_where_it_touches(
        shape in shapes(),
        q_wp in turn(),
        origin in prop::array::uniform3(-3.0..3.0_f64),
    ) {
        let solid = Placed { shape: &shape, position_m: Vec3::zero(), q_wp };
        let Some(ray) = along(origin, origin.map(|x| -x), 9.0) else {
            return Ok(());
        };
        let ball = Shape::sphere(0.25).expect("a radius");
        let start = at(&ball, ray.origin_m);
        let apart = |way_m: f64| apart_m(&solid, ray.at_m(way_m)).unwrap_or(f64::NAN) - 0.25;
        let meeting = shape_cast(&start, ray.direction, 9.0, &solid);
        let reach_m = meeting.map_or(9.0, |(way_m, _)| way_m);
        for step in 0..20_u32 {
            prop_assert!(apart(reach_m * f64::from(step) / 20.0) > 0.0 || reach_m <= 0.0);
        }
        if let Some((way_m, met)) = meeting.filter(|(way_m, _)| *way_m > 0.0) {
            prop_assert!((0.0..1.1e-5).contains(&met.distance_m), "{:?}", met);
            prop_assert!((apart(way_m) - met.distance_m).abs() < 1e-7);
            prop_assert!(shape_cast(&start, ray.direction, 0.99 * way_m, &solid).is_none());
        }
    }

    /// On rough ground a ray stops at the height the map gives, and never passes below it before.
    #[test]
    fn a_ray_stops_at_uneven_ground(
        heights in prop::collection::vec(-0.4..0.4_f64, 81),
        origin in prop::array::uniform3(-1.0..1.0_f64),
        direction in prop::array::uniform3(-1.0..1.0_f64),
    ) {
        let corner = Vec3::new(-2.0, -2.0, 0.0);
        let ground = HeightField::new(corner, 0.5, [9, 9], &heights).expect("a grid");
        let Some(ray) = along(origin, direction, 1.7) else {
            return Ok(());
        };
        let above = |way_m: f64| {
            let point = ray.at_m(way_m);
            ground.height_m(point.x, point.y).map(|height_m| -point.z - height_m)
        };
        let hit = ground.ray_cast(&ray);
        let reach_m = hit.map_or(ray.length_m, |found| found.distance_m);
        for step in 0..50_u32 {
            let height_m = above(reach_m * f64::from(step) / 50.0);
            let is_above = height_m.is_none_or(|height| height > -1e-6);
            prop_assert!(reach_m <= 0.0 || is_above, "{:?}", hit);
        }
        if let Some(found) = hit {
            let height_m = above(found.distance_m).unwrap_or(f64::NAN);
            prop_assert!(found.distance_m == 0.0 || height_m.abs() < 1e-6, "{}", height_m);
            prop_assert!(found.normal.dot(ray.direction) < 0.0);
            prop_assert!((found.normal.norm() - 1.0).abs() < 1e-12);
        }
    }
}

/// A rangefinder 1.5 m above the ground, tilted 60°, reads 3 m.
#[test]
fn a_tilted_rangefinder_reads_the_slant_range() -> Result<(), Failure> {
    let down = libm::cos(std::f64::consts::FRAC_PI_3);
    let beam = |length_m: f64| {
        along(
            [0.0, 0.0, -1.5],
            [(1.0 - down * down).sqrt(), 0.0, down],
            length_m,
        )
    };
    let flat = at(&Shape::HalfSpace, Vec3::zero());
    let hit = ray_cast(&beam(3.1).ok_or("a ray")?, &flat).ok_or("a hit")?;
    assert!((hit.distance_m - 3.0).abs() < 1e-12);
    assert_eq!(hit.normal, Vec3::new(0.0, 0.0, -1.0));
    assert_eq!(ray_cast(&beam(2.9).ok_or("a ray")?, &flat), None);
    // The same over level ground given as a grid; beyond its edge there is none.
    let ground = HeightField::new(Vec3::new(-1.0, -1.0, 0.0), 1.0, [5, 3], &[0.0; 15])?;
    let grid = ground.ray_cast(&beam(3.1).ok_or("a ray")?).ok_or("a hit")?;
    assert!((grid.distance_m - 3.0).abs() < 1e-12);
    assert_eq!(ground.ray_cast(&beam(2.9).ok_or("a ray")?), None);
    let short = HeightField::new(Vec3::new(-1.0, -1.0, 0.0), 1.0, [3, 3], &[0.0; 9])?;
    assert_eq!(short.ray_cast(&beam(9.0).ok_or("a ray")?), None);
    // From below the ground, at once.
    let buried = along([0.1, 0.0, 0.5], [1.0, 0.0, 0.0], 1.0).ok_or("a ray")?;
    let inside = ground.ray_cast(&buried).ok_or("a hit")?;
    assert_eq!(
        inside,
        Hit {
            distance_m: 0.0,
            normal: Vec3::new(-1.0, 0.0, 0.0)
        }
    );
    Ok(())
}

/// Rays along and beside a capsule's axis and a box's faces.
#[test]
fn rays_along_an_axis_or_a_face() -> Result<(), Failure> {
    let capsule = Shape::capsule(0.5, 0.2)?;
    let rod = at(&capsule, Vec3::zero());
    let down = |x: f64| along([x, 0.0, -2.0], [0.0, 0.0, 1.0], 5.0).ok_or("a ray");
    let end = ray_cast(&down(0.0)?, &rod).ok_or("a hit")?;
    assert!((end.distance_m - 1.3).abs() < 1e-12);
    assert_eq!(ray_cast(&down(0.21)?, &rod), None);
    let block = Shape::cuboid([0.2, 0.3, 0.4])?;
    let brick = at(&block, Vec3::zero());
    let top = ray_cast(&down(0.19)?, &brick).ok_or("a hit")?;
    assert!((top.distance_m - 1.6).abs() < 1e-12);
    assert_eq!(top.normal, Vec3::new(0.0, 0.0, -1.0));
    assert_eq!(ray_cast(&down(0.21)?, &brick), None);
    // Away from both, and short of both.
    let away = along([0.0, 0.0, -2.0], [0.0, 0.0, -1.0], 5.0).ok_or("a ray")?;
    let short = along([0.0, 0.0, -2.0], [0.0, 0.0, 1.0], 1.2).ok_or("a ray")?;
    for ray in [away, short] {
        assert_eq!(ray_cast(&ray, &rod), None);
        assert_eq!(ray_cast(&ray, &brick), None);
    }
    Ok(())
}
