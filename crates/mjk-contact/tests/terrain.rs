//! Uneven ground: its height, and that nothing catches on the seams between its triangles.

use mjk_contact::{HeightField, Manifold, Placed, Prism, Ray, Shape, TerrainError, distance};
use mjk_math::{EulerAngles, Part, Rotation, Vec3, World};
use proptest::prelude::*;

type Failure = Box<dyn std::error::Error>;

const SPACING_M: f64 = 0.5;

fn placed(shape: &Shape, position_m: Vec3<World>, q_wp: Rotation<World, Part>) -> Placed<'_> {
    Placed {
        shape,
        position_m,
        q_wp,
    }
}

/// Ground 4 m square whose height at each point is `height_m` of its north and east.
fn ground(height_m: impl Fn(f64, f64) -> f64) -> Result<HeightField, TerrainError> {
    let along = |step: u32| f64::from(step) * SPACING_M - 2.0;
    let heights = (0..9).flat_map(|n| (0..9).map(move |e| (along(n), along(e))));
    let heights: Vec<f64> = heights.map(|(north, east)| height_m(north, east)).collect();
    HeightField::new(Vec3::new(-2.0, -2.0, 0.0), SPACING_M, [9, 9], &heights)
}

fn manifolds(ground: &HeightField, shape: &Placed<'_>, margin_m: f64) -> Vec<Manifold> {
    let mut room = Prism::default();
    let found = ground.manifolds(shape, margin_m, &mut room);
    found.map(|(_, manifold)| manifold).collect()
}

fn deepest_m(found: &[Manifold]) -> f64 {
    let contacts = found.iter().flat_map(Manifold::contacts);
    contacts
        .map(|contact| contact.distance_m)
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn a_grid_must_be_whole() {
    let origin = Vec3::zero();
    let refused = |spacing_m: f64, points: [usize; 2], heights: &[f64]| {
        HeightField::new(origin, spacing_m, points, heights).err()
    };
    let four = [0.0; 4];
    assert_eq!(
        refused(0.0, [2, 2], &four),
        Some(TerrainError::Spacing(0.0))
    );
    assert_eq!(
        refused(f64::INFINITY, [2, 2], &four),
        Some(TerrainError::Spacing(f64::INFINITY))
    );
    assert_eq!(
        refused(1.0, [1, 4], &four),
        Some(TerrainError::Grid { north: 1, east: 4 })
    );
    assert_eq!(
        refused(1.0, [4, 0], &four),
        Some(TerrainError::Grid { north: 4, east: 0 })
    );
    assert_eq!(
        refused(1.0, [2002, 2001], &four),
        Some(TerrainError::Grid {
            north: 2002,
            east: 2001
        })
    );
    let wrong = TerrainError::Heights {
        found: 4,
        points: 4_004_001,
    };
    assert_eq!(refused(1.0, [2001, 2001], &four), Some(wrong));
    assert_eq!(
        refused(1.0, [2, 2], &[0.0, 0.0, f64::NAN, 0.0]),
        Some(TerrainError::Height)
    );
    assert_eq!(refused(1.0, [2, 2], &four), None);
}

/// Ground so steep or so fine that a triangle's normal has no numbers is refused.
#[test]
fn a_grid_must_have_normals() {
    let refused = |spacing_m: f64, heights: [f64; 4]| {
        HeightField::new(Vec3::zero(), spacing_m, [2, 2], &heights).err()
    };
    // The square of 1.2e154 is still a number, and the sum of two of them is not.
    let steep_m = 0.6e154;
    let ridge = [-steep_m, steep_m, steep_m, -steep_m];
    assert_eq!(refused(1.0, ridge), Some(TerrainError::Height));
    assert_eq!(refused(1.0, ridge.map(|own| 0.5 * own)), None);
    // Too fine for a level triangle, though not for a steep one.
    let heights = [0.0, 1e190, 0.0, 1e190];
    assert_eq!(refused(1e-200, heights), Some(TerrainError::Height));
}

/// A ray meets the first ground in its way, whichever way it goes.
#[test]
fn a_ray_meets_the_first_hill_in_every_direction() -> Result<(), Failure> {
    // Hills 1 m high at 1 m from the middle to the four sides, and more behind them.
    let field = ground(|north, east| {
        if north.abs().max(east.abs()) < 0.9 {
            0.0
        } else {
            1.0
        }
    })?;
    for (north, east) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
        let ray = Ray {
            origin_m: Vec3::new(0.05, 0.02, -0.5),
            direction: Vec3::new(north, east, 0.0),
            // To within the slope of the first hill, so it is in the last of the cells on the way.
            length_m: 0.9,
        };
        let hit = field.ray_cast(&ray).ok_or("a hit")?;
        // Halfway up the slope between the heights at 0.5 m and at 1 m.
        assert!((hit.distance_m - 0.75).abs() < 0.06, "{hit:?}");
        assert!(hit.normal.x * north + hit.normal.y * east < 0.0, "{hit:?}");
    }
    Ok(())
}

/// A ray along a ridge meets the slope on its southern side, always the same one of the two.
#[test]
fn a_ray_along_a_ridge_meets_its_southern_side() -> Result<(), Failure> {
    let ridge = ground(|north, _| 1.0 - north.abs())?;
    let ray = Ray {
        origin_m: Vec3::new(0.0, -1.2, -1.5),
        direction: Vec3::new(0.0, 0.8, 0.6),
        length_m: 3.0,
    };
    let hit = ridge.ray_cast(&ray).ok_or("a hit")?;
    assert!((hit.distance_m - 0.5 / 0.6).abs() < 1e-9, "{hit:?}");
    assert!(hit.normal.x < 0.0, "{hit:?}");
    Ok(())
}

#[test]
fn a_refusal_says_what_is_wrong() {
    let says = |error: TerrainError, text: &str| assert_eq!(error.to_string(), text);
    says(
        TerrainError::Spacing(-1.0),
        "the spacing must be positive and finite; found -1 m",
    );
    says(
        TerrainError::Grid { north: 1, east: 4 },
        "a grid needs 2 points or more each way and at most 4000000 cells; found 1 by 4 points",
    );
    says(
        TerrainError::Heights {
            found: 4,
            points: 6,
        },
        "the grid has 6 points; found 4 heights",
    );
    says(TerrainError::Height, "every height must be finite");
}

#[test]
fn the_height_runs_straight_between_the_points() -> Result<(), Failure> {
    let origin = Vec3::new(10.0, 20.0, -3.0);
    let field = HeightField::new(origin, 2.0, [2, 3], &[0.0, 1.0, 2.0, 4.0, 3.0, 8.0])?;
    let height = |north: f64, east: f64| field.height_m(10.0 + north, 20.0 + east);
    let near = |found: Option<f64>, wanted: f64| found.is_some_and(|m| (m - wanted).abs() < 1e-12);
    // The corners, in rows from the south.
    for (north, east, wanted) in [
        (0.0, 0.0, 3.0),
        (0.0, 2.0, 4.0),
        (0.0, 4.0, 5.0),
        (2.0, 0.0, 7.0),
        (2.0, 2.0, 6.0),
        (2.0, 4.0, 11.0),
    ] {
        assert!(
            near(height(north, east), wanted),
            "{north}, {east}: {:?}",
            height(north, east)
        );
    }
    // On either side of the way northeast, and on it.
    assert!(near(height(0.5, 1.5), 3.0 + 0.75 + 0.25 * 2.0));
    assert!(near(height(1.5, 0.5), 3.0 + 0.75 * 4.0 - 0.25));
    assert!(near(height(1.0, 3.0), 4.0 + 3.5));
    for (north, east) in [(-0.1, 1.0), (2.1, 1.0), (1.0, -0.1), (1.0, 4.1)] {
        assert_eq!(height(north, east), None);
    }
    Ok(())
}

/// What a picture of the ground is drawn from. `viewer/tests/unit/terrain.test.ts` has the same field.
#[test]
fn a_field_tells_its_heights_above_the_origin() -> Result<(), Failure> {
    let origin = Vec3::new(10.0, 20.0, -3.0);
    let field = HeightField::new(origin, 2.0, [2, 3], &[0.0, 1.0, 2.0, 4.0, 3.0, 8.0])?;
    let [north_m, east_m] = field.southwest_m();
    assert!((north_m - 10.0).abs() < 1e-12 && (east_m - 20.0).abs() < 1e-12);
    assert!((field.spacing_m() - 2.0).abs() < 1e-12);
    assert_eq!(field.points(), [2, 3]);
    let heights: Vec<f64> = field.heights_m().collect();
    let wanted = [3.0, 4.0, 5.0, 7.0, 6.0, 11.0];
    assert_eq!(heights.len(), wanted.len());
    assert!(
        heights
            .iter()
            .zip(wanted)
            .all(|(own, wanted_m)| (own - wanted_m).abs() < 1e-12)
    );
    Ok(())
}

/// A ball in a gutter touches both sides, and one on a ridge pushes straight up.
#[test]
fn a_ball_rests_in_a_gutter_and_on_a_ridge() -> Result<(), Failure> {
    let ball = Shape::sphere(0.3)?;
    let half = 0.5_f64.sqrt();
    let gutter = ground(|north, _| north.abs())?;
    let low = placed(
        &ball,
        Vec3::new(0.0, 0.1, -0.3 / half + 0.01),
        Rotation::identity(),
    );
    let sides = manifolds(&gutter, &low, 0.0);
    let mut leans: Vec<f64> = sides.iter().map(|found| found.normal.x).collect();
    leans.sort_by(f64::total_cmp);
    leans.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    assert_eq!(leans.len(), 2, "{sides:?}");
    assert!(
        leans
            .iter()
            .zip([-half, half])
            .all(|(found, wanted)| (found - wanted).abs() < 1e-9)
    );
    let ridge = ground(|north, _| -north.abs())?;
    let high = placed(&ball, Vec3::new(0.0, 0.1, -0.29), Rotation::identity());
    let top = manifolds(&ridge, &high, 0.0);
    assert!(!top.is_empty());
    for found in &top {
        assert!(
            (found.normal + Vec3::new(0.0, 0.0, 1.0)).norm() < 1e-9,
            "{found:?}"
        );
    }
    assert!((deepest_m(&top) + 0.01).abs() < 1e-9);
    Ok(())
}

/// A box across a ridge is held by the ridge along its own face.
#[test]
fn a_box_balances_on_a_ridge() -> Result<(), Failure> {
    let ridge = ground(|north, _| -0.5 * north.abs())?;
    let slab = Shape::cuboid([0.8, 0.6, 0.1])?;
    let above = placed(&slab, Vec3::new(0.1, 0.05, -0.09), Rotation::identity());
    let found = manifolds(&ridge, &above, 0.0);
    assert!(!found.is_empty());
    assert!((deepest_m(&found) + 0.01).abs() < 1e-9, "{found:#?}");
    for manifold in &found {
        assert!((manifold.normal.z + 1.0).abs() < 1e-9, "{manifold:?}");
    }
    let ends = found.iter().flat_map(Manifold::contacts);
    let along: Vec<f64> = ends
        .filter(|contact| contact.position_m.x.abs() < 1e-9)
        .map(|contact| contact.position_m.y)
        .collect();
    let (low, high) = along.iter().fold((0.0_f64, 0.0_f64), |(low, high), y| {
        (low.min(*y), high.max(*y))
    });
    assert!(
        (low + 0.55).abs() < 1e-9 && (high - 0.65).abs() < 1e-9,
        "{along:?}"
    );
    Ok(())
}

/// A ball over a ridge near its end is pushed by the ridge, and by the slopes past the end along
/// their own normals, but not back along the ridge by the hidden sides of those slopes.
#[test]
fn a_ball_does_not_catch_on_the_end_of_a_ridge() -> Result<(), Failure> {
    let ball = Shape::sphere(0.31)?;
    for (north, east) in [(0, 1), (1, 1), (1, 0), (0, -1), (-1, -1), (-1, 0)] {
        let way = Vec3::<World>::new(f64::from(north), f64::from(east), 0.0);
        let peaks: Vec<Vec3<World>> = (0..5).map(|step| way * (0.5 * f64::from(step))).collect();
        let ridge = ground(|x, y| {
            let at = Vec3::new(x, y, 0.0);
            let is_peak = peaks.iter().any(|peak| (*peak - at).norm() < 1e-9);
            if is_peak { 0.0 } else { -1.0 }
        })?;
        let center = way * (0.05 / way.norm()) - Vec3::new(0.0, 0.0, 0.3);
        let found = manifolds(&ridge, &placed(&ball, center, Rotation::identity()), 0.0);
        assert!((deepest_m(&found) + 0.01).abs() < 1e-9, "{found:?}");
        for manifold in &found {
            assert!(manifold.normal.dot(way) < 1e-9, "{way:?}: {manifold:?}");
        }
    }
    Ok(())
}

/// A ball over level ground is near the slope that rises beside it, in the next cell to each side,
/// though its box does not reach that cell.
#[test]
fn a_slope_in_the_next_cell_is_near() -> Result<(), Failure> {
    let rise = |past_m: f64| 4.0 * past_m.max(0.0);
    let ball = Shape::sphere(0.3)?;
    for (north, east) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
        let valley = ground(|n, e| rise(n * north + e * east - 0.5))?;
        let at = Vec3::new(0.19 * north, 0.19 * east, -1.0);
        let found = manifolds(&valley, &placed(&ball, at, Rotation::identity()), 0.3);
        assert!(!found.is_empty(), "{north} {east}");
    }
    Ok(())
}

/// A ball beside a ridge far from the world's origin is pushed by the slope below it alone, and not by
/// the one that faces away on the other side.
#[test]
fn the_far_side_of_a_ridge_does_not_push() -> Result<(), Failure> {
    let along = (0..5).flat_map(|n| [f64::from(n); 5]);
    let heights: Vec<f64> = along.map(|n| -(n - 2.0).abs()).collect();
    let ridge = HeightField::new(Vec3::new(100.0, 50.0, 0.0), 0.5, [5, 5], &heights)?;
    let up = Vec3::new(-2.0, 0.0, -1.0) / 5.0_f64.sqrt();
    // 0.2 m from the southern slope, and 0.22 m from the ridge.
    let foot = Vec3::new(100.96, 51.1, 0.08);
    let ball = Shape::sphere(0.1)?;
    let beside = placed(&ball, foot + up * 0.2, Rotation::identity());
    let found = manifolds(&ridge, &beside, 0.2);
    assert!((deepest_m(&found) - 0.1).abs() < 1e-9, "{found:?}");
    for manifold in &found {
        assert!((manifold.normal - up).norm() < 1e-9, "{manifold:?}");
    }
    Ok(())
}

/// The grid may start anywhere on the map.
#[test]
fn a_ball_touches_ground_far_from_the_origin() -> Result<(), Failure> {
    let ball = Shape::sphere(0.3)?;
    for corner_m in [-30.0, 30.0] {
        let origin_m = Vec3::new(corner_m, 2.0 * corner_m, 0.0);
        let flat = HeightField::new(origin_m, SPACING_M, [9, 9], &[0.0; 81])?;
        let at = placed(
            &ball,
            origin_m + Vec3::new(1.1, 1.3, -0.2),
            Rotation::identity(),
        );
        assert!((deepest_m(&manifolds(&flat, &at, 0.0)) + 0.1).abs() < 1e-9);
    }
    Ok(())
}

/// Something wider than the grid touches each of its triangles once.
#[test]
fn a_wide_slab_touches_every_triangle_once() -> Result<(), Failure> {
    let flat = HeightField::new(Vec3::zero(), 1.0, [3, 4], &[0.0; 12])?;
    let slab = Shape::cuboid([5.0, 5.0, 0.1])?;
    let above = placed(&slab, Vec3::new(1.0, 1.5, -0.09), Rotation::identity());
    let mut room = Prism::default();
    let numbers = flat
        .manifolds(&above, 0.0, &mut room)
        .map(|(number, _)| number);
    assert_eq!(numbers.collect::<Vec<_>>(), (0..12).collect::<Vec<_>>());
    Ok(())
}

/// Nothing is there beyond the grid or far above it.
#[test]
fn a_shape_away_from_the_ground_touches_nothing() -> Result<(), Failure> {
    let flat = ground(|_, _| 0.0)?;
    let ball = Shape::sphere(0.3)?;
    for (x, y, z) in [(5.0, 0.0, 0.0), (0.0, -5.0, 0.0), (0.0, 0.0, -0.31)] {
        let away = placed(&ball, Vec3::new(x, y, z), Rotation::identity());
        assert!(manifolds(&flat, &away, 0.0).is_empty());
    }
    let near = placed(&ball, Vec3::new(0.0, 0.0, -0.31), Rotation::identity());
    assert!((deepest_m(&manifolds(&flat, &near, 0.02)) - 0.01).abs() < 1e-12);
    // Sunk by more than a cell's width, it is still pushed up.
    let sunk = placed(&ball, Vec3::new(0.05, 0.1, 0.6), Rotation::identity());
    let found = manifolds(&flat, &sunk, 0.0);
    assert!((deepest_m(&found) + 0.9).abs() < 1e-9, "{found:?}");
    assert!(
        found
            .iter()
            .all(|manifold| (manifold.normal.z + 1.0).abs() < 1e-9)
    );
    Ok(())
}

/// The distance of a point from a triangle, m, by the triangle as a thin plate would give it: the
/// least over its corners, edges and side.
fn from_triangle_m(point: Vec3<World>, [a, b, c]: [Vec3<World>; 3]) -> f64 {
    let to_edge = |from: Vec3<World>, to: Vec3<World>| {
        let along = to - from;
        let share = ((point - from).dot(along) / along.norm_squared()).clamp(0.0, 1.0);
        (point - from - along * share).norm()
    };
    let edges = [(a, b), (b, c), (c, a)].map(|(from, to)| to_edge(from, to));
    let normal = (b - a).cross(c - a);
    let inside = [(a, b), (b, c), (c, a)]
        .into_iter()
        .all(|(from, to)| normal.dot((to - from).cross(point - from)) >= 0.0);
    let side = if inside {
        ((point - a).dot(normal) / normal.norm()).abs()
    } else {
        f64::INFINITY
    };
    edges.into_iter().fold(side, f64::min)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(500))]

    /// On an even slope the grid is a plane: a box meets it everywhere along the slope's normal, as
    /// deep as the plane, wherever it lies over the seams.
    #[test]
    fn a_box_does_not_catch_on_seams(
        (north_slope, east_slope) in (-0.8..0.8_f64, -0.8..0.8_f64),
        (x, y, height) in (-0.8..0.8_f64, -0.8..0.8_f64, -0.1..0.02_f64),
        (yaw, tilt) in (-3.0..3.0_f64, -0.3..0.3_f64),
    ) {
        let slope = ground(|north, east| north_slope * north + east_slope * east)
            .map_err(|error| TestCaseError::fail(error.to_string()))?;
        let shape = Shape::cuboid([0.6, 0.3, 0.1])
            .map_err(|error| TestCaseError::fail(error.to_string()))?;
        let up = Vec3::<World>::new(-north_slope, -east_slope, -1.0);
        let up = up / up.norm();
        let turned = EulerAngles { yaw_rad: yaw, pitch_rad: tilt, roll_rad: 0.1 };
        let q_wp = Rotation::from_euler(turned);
        let mut above = placed(&shape, Vec3::new(x, y, 0.0), q_wp);
        // Put its lowest corner at `height` along the normal.
        let plane = Placed {
            shape: &Shape::HalfSpace,
            position_m: Vec3::zero(),
            q_wp: Rotation::from_matrix(frame(up)).ok_or_else(|| TestCaseError::fail("a frame"))?,
        };
        above.position_m += up * (height - distance(&plane, &above).distance_m);
        let found = manifolds(&slope, &above, 0.03);
        prop_assert!((deepest_m(&found) - height).abs() < 1e-9, "{found:?}");
        for manifold in &found {
            prop_assert!((manifold.normal - up).norm() < 1e-6, "{manifold:?} for {up:?}");
        }
    }

    /// Over rough ground a ball whose center is above it is as far from it as from the nearest of
    /// its triangles.
    #[test]
    fn a_ball_meets_the_nearest_of_the_ground(
        heights in prop::collection::vec(-0.3..0.3_f64, 81),
        (x, y, above) in (-1.0..1.0_f64, -1.0..1.0_f64, 0.02..0.5_f64),
    ) {
        let origin = Vec3::new(-2.0, -2.0, 0.0);
        let rough = HeightField::new(origin, SPACING_M, [9, 9], &heights)
            .map_err(|error| TestCaseError::fail(error.to_string()))?;
        let ball = Shape::sphere(0.4).map_err(|error| TestCaseError::fail(error.to_string()))?;
        let level_m = rough.height_m(x, y).ok_or_else(|| TestCaseError::fail("a height"))?;
        let center = Vec3::new(x, y, -level_m - above);
        let point = |n: usize, e: usize| {
            let along = |step: usize| f64::from(u32::try_from(step).unwrap_or(0)) * SPACING_M - 2.0;
            let height = heights.get(n * 9 + e).copied().unwrap_or(f64::NAN);
            Vec3::new(along(n), along(e), -height)
        };
        let cells = (0..8).flat_map(|n| (0..8).map(move |e| (n, e)));
        let triangles = cells.flat_map(|(n, e)| {
            let (sw, se) = (point(n, e), point(n, e + 1));
            let (nw, ne) = (point(n + 1, e), point(n + 1, e + 1));
            [[sw, se, ne], [sw, ne, nw]]
        });
        let nearest = triangles.map(|corners| from_triangle_m(center, corners));
        let wanted = nearest.fold(f64::INFINITY, f64::min) - 0.4;
        let found = manifolds(&rough, &placed(&ball, center, Rotation::identity()), 0.2);
        prop_assert!((deepest_m(&found) - wanted).abs() < 1e-9, "{wanted} m, {found:?}");
    }
}

/// A rotation whose `z` axis points against `up`, by rows.
fn frame(up: Vec3<World>) -> [[f64; 3]; 3] {
    let z = -up;
    let side = z.cross(Vec3::new(1.0, 0.0, 0.0));
    let y = side / side.norm();
    let x = y.cross(z);
    [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]]
}

/// Ground 10 km wide with a height every 10 m, as the import makes it.
fn wide() -> Result<HeightField, TerrainError> {
    let heights: Vec<f64> = (0..1001_u32)
        .flat_map(|row| (0..1001_u32).map(move |column| hill_m(row, column)))
        .collect();
    HeightField::new(
        Vec3::new(-5000.0, -5000.0, 0.0),
        10.0,
        [1001, 1001],
        &heights,
    )
}

/// Rough hills: up to 190 m, and no two cells alike.
fn hill_m(row: u32, column: u32) -> f64 {
    let (north, east) = (f64::from(row), f64::from(column));
    100.0 + 60.0 * libm::sin(north / 40.0) * libm::cos(east / 55.0) + 30.0 * libm::sin(north * east)
}

/// Every height of a large field is where it was given, and none is beyond its edge.
#[test]
fn a_large_field_has_its_heights_where_they_were_given() -> Result<(), Failure> {
    let ground = wide()?;
    for step in 0..=1000_u32 {
        let (row, column) = (step, (step * 387) % 1001);
        let at = |index: u32| 10.0 * f64::from(index) - 5000.0;
        let height_m = ground.height_m(at(row), at(column)).ok_or("a height")?;
        assert!(
            (height_m - hill_m(row, column)).abs() < 1e-9,
            "{row} {column}"
        );
    }
    assert_eq!(ground.height_m(5000.001, 0.0), None);
    assert_eq!(ground.height_m(0.0, -5000.001), None);
    Ok(())
}

/// A ray over kilometers of hills stops on the ground, and was above it all the way.
#[test]
fn a_long_ray_stops_at_the_first_hill() -> Result<(), Failure> {
    let ground = wide()?;
    let mut met = 0;
    for step in 0..64_u32 {
        let heading = f64::from(step) * std::f64::consts::TAU / 64.0;
        let fall = 0.02;
        let direction = Vec3::new(libm::cos(heading), libm::sin(heading), fall);
        let ray = Ray {
            origin_m: Vec3::new(3.0, 7.0, -250.0),
            direction: direction.normalized().ok_or("a direction")?,
            length_m: 9000.0,
        };
        let hit = ground.ray_cast(&ray);
        let reach_m = hit.map_or(4900.0, |found| found.distance_m);
        for part in 0..5000_u32 {
            let point = ray.at_m(reach_m * f64::from(part) / 5000.0);
            let height_m = ground.height_m(point.x, point.y);
            assert!(height_m.is_none_or(|height| -point.z - height > -1e-6));
        }
        if let Some(found) = hit {
            let point = ray.at_m(found.distance_m);
            let height_m = ground.height_m(point.x, point.y).ok_or("a height")?;
            assert!((-point.z - height_m).abs() < 1e-6);
            met += 1;
        }
    }
    assert!(met > 32, "{met} rays met the ground");
    Ok(())
}

/// A ball on a large field touches it as on a small one cut out of it.
#[test]
fn a_large_field_pushes_as_a_small_one_does() -> Result<(), Failure> {
    let large = wide()?;
    let ball = Shape::sphere(0.4)?;
    for step in 0..50_u32 {
        let (row, column) = (20 * step, 1000 - 20 * step - 1);
        let corner = |index: u32| 10.0 * f64::from(index) - 5000.0;
        let heights: Vec<f64> = [(0, 0), (0, 1), (1, 0), (1, 1)]
            .map(|(up, right)| hill_m(row + up, column + right))
            .to_vec();
        let origin = Vec3::new(corner(row), corner(column), 0.0);
        let small = HeightField::new(origin, 10.0, [2, 2], &heights)?;
        let (north, east) = (origin.x + 3.0, origin.y + 6.0);
        let height_m = small.height_m(north, east).ok_or("a height")?;
        let place = Vec3::new(north, east, -height_m - 0.3);
        let shape = placed(&ball, place, Rotation::identity());
        let (one, other) = (
            manifolds(&large, &shape, 0.01),
            manifolds(&small, &shape, 0.01),
        );
        assert!(!one.is_empty());
        assert_eq!(one, other);
    }
    Ok(())
}
