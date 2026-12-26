//! The trees find exactly what trying every box finds, after any moves, and the work grows far more
//! slowly than the number of boxes ([#56](https://github.com/MatthewK84/MJKPhysics/issues/56)).

use mjk_contact::{Bounds, FixedTree, Leaf, MovingTree, Ray};
use mjk_math::{Vec3, World, Xoshiro256StarStar};
use proptest::prelude::*;

/// A box about `middle` that reaches `half` to every side.
fn cube(middle: [f64; 3], half: [f64; 3]) -> Bounds {
    let (middle, half) = (Vec3::<World>::from_array(middle), Vec3::from_array(half));
    Bounds {
        low_m: middle - half,
        high_m: middle + half,
    }
}

fn boxes(most: usize) -> impl Strategy<Value = Vec<Bounds>> {
    let one = (
        prop::array::uniform3(-5.0..5.0_f64),
        prop::array::uniform3(0.0..1.0_f64),
    );
    prop::collection::vec(one.prop_map(|(middle, half)| cube(middle, half)), 0..most)
}

fn ray() -> impl Strategy<Value = Ray> {
    let directions = prop_oneof![
        prop::array::uniform3(-1.0..1.0_f64),
        prop::sample::select(vec![[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]]),
    ];
    let parts = (
        prop::array::uniform3(-6.0..6.0_f64),
        directions,
        0.0..12.0_f64,
    );
    parts.prop_filter_map("a direction", |(origin, direction, length_m)| {
        Some(Ray {
            origin_m: Vec3::from_array(origin),
            direction: Vec3::<World>::from_array(direction).normalized()?,
            length_m,
        })
    })
}

/// The boxes, by number, that `near` accepts, each tried.
fn every(bodies: &[Option<Bounds>], near: impl Fn(&Bounds) -> bool) -> Vec<usize> {
    let numbered = bodies.iter().enumerate();
    let accepted = numbered.filter(|(_, bounds)| bounds.as_ref().is_some_and(&near));
    accepted.map(|(number, _)| number).collect()
}

fn every_pair(bodies: &[Option<Bounds>]) -> Vec<[usize; 2]> {
    let numbered = bodies.iter().enumerate();
    let pairs = numbered.flat_map(|(number, bounds)| {
        let near = every(bodies, |other| {
            bounds.is_some_and(|own| own.overlaps(other))
        });
        near.into_iter().map(move |other| [number, other])
    });
    pairs.filter(|[one, other]| one < other).collect()
}

fn sorted<T: Ord>(mut items: Vec<T>) -> Vec<T> {
    items.sort_unstable();
    items
}

/// Bodies in a tree, and beside it.
struct Scene {
    tree: MovingTree<usize>,
    leaves: Vec<Leaf>,
    bodies: Vec<Option<Bounds>>,
}

impl Scene {
    fn new(margin_m: f64, bodies: &[Bounds]) -> Self {
        let mut tree = MovingTree::new(margin_m);
        let numbered = bodies.iter().zip(0..);
        Self {
            leaves: numbered
                .map(|(bounds, number)| tree.insert(*bounds, number))
                .collect(),
            tree,
            bodies: bodies.iter().copied().map(Some).collect(),
        }
    }

    /// Moves a body, or takes it away.
    fn change(&mut self, number: usize, new: Option<Bounds>) {
        let (Some(leaf), Some(body)) = (self.leaves.get(number), self.bodies.get_mut(number))
        else {
            return;
        };
        match new {
            Some(bounds) if body.is_some() => {
                self.tree.update(*leaf, &bounds);
                *body = Some(bounds);
            }
            Some(_) => {}
            None => {
                let gone = self.tree.remove(*leaf);
                assert_eq!(gone, body.take().map(|_| number));
            }
        }
    }

    fn pairs(&self) -> Vec<[usize; 2]> {
        let mut found = Vec::new();
        let tried = self
            .tree
            .pairs(|one, other| found.push([one.min(other), one.max(other)]));
        // Each leaf's own box is tried at least.
        assert!(tried >= self.count(), "{tried}");
        sorted(found)
    }

    fn touching(&self, [one, other]: [usize; 2]) -> bool {
        let body = |number: usize| self.bodies.get(number).copied().flatten();
        let both = body(one).zip(body(other));
        both.is_some_and(|(own, second)| own.overlaps(&second))
    }

    fn count(&self) -> usize {
        self.bodies.iter().flatten().count()
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(500))]

    /// The first criterion of #56.
    #[test]
    fn a_moving_tree_finds_the_pairs_that_trying_all_finds(
        bodies in boxes(60),
        moves in prop::collection::vec((0..60_usize, prop::option::weighted(0.8, boxes(2))), 0..80),
        margin_m in prop::sample::select(vec![0.0, 0.3]),
        query in boxes(2),
        ray in ray(),
    ) {
        let mut scene = Scene::new(margin_m, &bodies);
        // A box that shrinks inside its old one leaves the tree as it was.
        let is_exact = margin_m <= 0.0 && moves.is_empty();
        for (number, new) in moves {
            let bounds = new.map(|found| found.first().copied().unwrap_or_default());
            scene.change(number, bounds);
        }
        // The larger boxes find more, but never miss a pair, and never name one twice.
        let mut found = scene.pairs();
        let count = found.len();
        found.dedup();
        prop_assert_eq!(found.len(), count);
        prop_assert!(!is_exact || found.iter().all(|pair| scene.touching(*pair)));
        found.retain(|pair| scene.touching(*pair));
        prop_assert_eq!(found, every_pair(&scene.bodies));

        let near = query.first().copied().unwrap_or_default();
        let mut hits = Vec::new();
        scene.tree.near(&near, |number| hits.push(number));
        let wanted = every(&scene.bodies, |bounds| bounds.overlaps(&near));
        prop_assert!(wanted.iter().all(|number| hits.contains(number)));
        prop_assert!(!is_exact || hits.len() == wanted.len());

        let mut met = Vec::new();
        scene.tree.along(&ray, |number| met.push(number));
        let crossed = every(&scene.bodies, |bounds| bounds.meets(&ray));
        prop_assert!(crossed.iter().all(|number| met.contains(number)));
        prop_assert!(!is_exact || met.len() == crossed.len());

        // A tree that keeps its balance has at most 1.44 log2(n) levels, rounded up.
        let leaves = u32::try_from(scene.count()).unwrap_or_default();
        let most = 1.45 * libm::log2(f64::from(leaves.max(1))) + 1.0;
        let levels = f64::from(u32::try_from(scene.tree.height()).unwrap_or(u32::MAX));
        prop_assert!(levels <= most && levels >= libm::log2(f64::from(leaves.max(1))));
    }

    #[test]
    fn a_fixed_tree_finds_what_trying_all_finds(
        bodies in boxes(200),
        query in boxes(2),
        ray in ray(),
    ) {
        let tree = FixedTree::new(bodies.iter().copied().zip(0..).collect::<Vec<(Bounds, usize)>>());
        let kept: Vec<Option<Bounds>> = bodies.into_iter().map(Some).collect();
        let near = query.first().copied().unwrap_or_default();
        let mut hits = Vec::new();
        tree.near(&near, |number| hits.push(number));
        prop_assert_eq!(sorted(hits), every(&kept, |bounds| bounds.overlaps(&near)));
        let mut met = Vec::new();
        tree.along(&ray, |number| met.push(number));
        prop_assert_eq!(sorted(met), every(&kept, |bounds| bounds.meets(&ray)));
    }

    /// A ray meets a box if a point of it lies inside.
    #[test]
    fn a_ray_meets_the_boxes_it_crosses(ray in ray(), bodies in boxes(8)) {
        for bounds in &bodies {
            let inside = |step: u32| {
                let at = ray.at_m(ray.length_m * f64::from(step) / 400.0);
                bounds.overlaps(&Bounds { low_m: at, high_m: at })
            };
            let grown = bounds.grown(Vec3::new(0.04, 0.04, 0.04));
            let steps = (0..=400).any(inside);
            prop_assert!(!steps || bounds.meets(&ray));
            // Points 3 cm apart may jump over a corner, but not over one 4 cm wider.
            let near = |step: u32| {
                let at = ray.at_m(ray.length_m * f64::from(step) / 400.0);
                grown.overlaps(&Bounds { low_m: at, high_m: at })
            };
            prop_assert!(!bounds.meets(&ray) || (0..=400).any(near));
        }
    }
}

#[test]
fn boxes_know_their_size() {
    let own = cube([1.0, 2.0, 3.0], [0.5, 1.0, 1.5]);
    assert_eq!(own.size_m(), Vec3::new(1.0, 2.0, 3.0));
    assert_eq!(own.middle_m(), Vec3::new(1.0, 2.0, 3.0));
    // 1·2 + 2·3 + 3·1.
    assert!((own.half_surface_m2() - 11.0).abs() < 1e-15);
    let inner = cube([1.0, 2.0, 3.0], [0.5, 0.2, 0.2]);
    assert!(own.holds(&inner) && !inner.holds(&own));
    assert_eq!(own.union(&inner), own);
    // Boxes that share only a side still overlap.
    assert!(own.overlaps(&cube([2.0, 2.0, 3.0], [0.5, 0.5, 0.5])));
    assert!(!own.overlaps(&cube([2.0, 2.0, 3.0], [0.4, 0.5, 0.5])));
}

#[test]
fn a_body_that_stays_in_its_larger_box_does_not_change_the_tree() {
    let mut tree = MovingTree::new(0.1);
    let leaf = tree.insert(cube([0.0; 3], [1.0; 3]), 'a');
    assert!(!tree.update(leaf, &cube([0.05, -0.05, 0.0], [1.0; 3])));
    assert!(tree.update(leaf, &cube([0.15, 0.0, 0.0], [1.0; 3])));
    assert!(!tree.update(leaf, &cube([0.2, 0.0, 0.0], [1.0; 3])));
    assert_eq!(tree.remove(leaf), Some('a'));
    assert_eq!(tree.remove(leaf), None);
    assert!(!tree.update(leaf, &cube([9.0, 0.0, 0.0], [1.0; 3])));
    assert_eq!(tree.near(&cube([0.0; 3], [9.0; 3]), |_| {}), 0);
}

/// `count` boxes at random, as dense as they always are.
fn spread(count: u32) -> Vec<Bounds> {
    let mut random = Xoshiro256StarStar::named(56, "test/spread");
    let side_m = libm::cbrt(f64::from(count));
    let mut place = || [0; 3].map(|_| random.next_f64() * side_m);
    (0..count).map(|_| cube(place(), [0.3; 3])).collect()
}

/// The mean number of boxes tried by a search for what is near one body: in each kind of tree.
fn tried(count: u32) -> [f64; 2] {
    let bodies = spread(count);
    let scene = Scene::new(0.0, &bodies);
    let fixed = FixedTree::new(
        bodies
            .iter()
            .copied()
            .zip(0..)
            .collect::<Vec<(Bounds, usize)>>(),
    );
    let moving_tried: usize = bodies.iter().map(|own| scene.tree.near(own, |_| {})).sum();
    let fixed_tried: usize = bodies.iter().map(|own| fixed.near(own, |_| {})).sum();
    [moving_tried, fixed_tried]
        .map(|sum| f64::from(u32::try_from(sum).unwrap_or(u32::MAX)) / f64::from(count))
}

/// The second criterion of #56: with 64 times the boxes a search takes twice the work in a fixed
/// tree, and less than a sixth of 64 times in a moving one.
#[test]
fn the_work_of_a_search_grows_more_slowly_than_the_scene() {
    let [[few_moving, few_fixed], [many_moving, many_fixed]] = [60, 3_840].map(tried);
    assert!(many_fixed < 2.0 * few_fixed, "{few_fixed} {many_fixed}");
    assert!(
        many_moving < 10.0 * few_moving,
        "{few_moving} {many_moving}"
    );
}
