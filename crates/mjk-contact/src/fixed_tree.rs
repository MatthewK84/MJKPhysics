//! A tree of boxes around things that stay where they are
//! ([#56](https://github.com/MatthewK84/MJKPhysics/issues/56)): obstacles and the triangles of the
//! ground.
//!
//! It is built once, from the top down: each group is split where the two halves cost least to
//! search, Eq. (COL-14). The nodes lie in the order of the walk, and each knows where the walk goes on
//! if its box is missed, so that searching needs no stack.

use crate::bounds::{Bounds, Ray};

#[derive(Clone, Copy, Debug, PartialEq)]
struct Node<T> {
    bounds: Bounds,
    /// What a leaf stands for.
    item: Option<T>,
    /// The first node after this one and all below it.
    after: usize,
}

/// The tree. `T` is what a leaf stands for.
#[derive(Clone, Debug, PartialEq)]
pub struct FixedTree<T> {
    nodes: Vec<Node<T>>,
}

/// The least box around `items`.
fn around<T>(items: &[(Bounds, T)]) -> Bounds {
    let all = items.iter().map(|(bounds, _)| *bounds);
    all.reduce(|one, other| one.union(&other))
        .unwrap_or_default()
}

/// The least boxes around the first item, the first two, and so on.
fn growing<'a, T: 'a>(items: impl Iterator<Item = &'a (Bounds, T)>) -> Vec<f64> {
    let boxes = items.scan(None, |whole: &mut Option<Bounds>, (bounds, _)| {
        let next = whole.map_or(*bounds, |held| held.union(bounds));
        *whole = Some(next);
        Some(next.half_surface_m2())
    });
    boxes.collect()
}

/// Sorts `items` by their middles along `axis`.
fn sort<T>(items: &mut [(Bounds, T)], axis: usize) {
    let place = |bounds: &Bounds| bounds.middle_m().to_array().into_iter().nth(axis);
    let key = |(bounds, _): &(Bounds, T)| place(bounds).unwrap_or_default();
    items.sort_by(|one, other| key(one).total_cmp(&key(other)));
}

/// The least cost of splitting `items`, in the order they are in, and how many go first.
fn split<T>(items: &[(Bounds, T)]) -> (f64, usize) {
    let ahead = growing(items.iter());
    let behind = growing(items.iter().rev());
    let counts = (1..items.len()).zip(1_u32..);
    let costs = counts.filter_map(|(first, count)| {
        let last = items.len() - first;
        let share = |surfaces: &[f64], held: usize| surfaces.get(held - 1).copied();
        let rest = f64::from(u32::try_from(last).ok()?);
        let cost = share(&ahead, first)? * f64::from(count) + share(&behind, last)? * rest;
        Some((cost, first))
    });
    costs
        .min_by(|(one, _), (other, _)| one.total_cmp(other))
        .unwrap_or((f64::INFINITY, 1))
}

/// Sorts `items` along the axis whose best split costs least, and gives how many go first.
fn part<T>(items: &mut [(Bounds, T)]) -> usize {
    let splits = [0, 1, 2].map(|axis| {
        sort(items, axis);
        (split(items), axis)
    });
    let best = splits
        .into_iter()
        .min_by(|((one, _), _), ((other, _), _)| one.total_cmp(other));
    let ((_, first), axis) = best.unwrap_or(((0.0, 1), 0));
    sort(items, axis);
    first
}

impl<T: Copy> FixedTree<T> {
    /// The tree over `items`.
    #[must_use]
    pub fn new(mut items: Vec<(Bounds, T)>) -> Self {
        let most = (2 * items.len()).saturating_sub(1);
        let mut nodes = Vec::with_capacity(most);
        // Groups still to be placed: each from its start in `items`, the next one on top.
        let mut waiting = vec![(0, items.len())];
        for _ in 0..most {
            let Some((start, count)) = waiting.pop() else {
                break;
            };
            let Some(group) = items.get_mut(start..start + count) else {
                break;
            };
            let bounds = around(group);
            let alone = group.first().filter(|_| count == 1);
            nodes.push(Node {
                bounds,
                item: alone.map(|(_, item)| *item),
                after: nodes.len() + 2 * count - 1,
            });
            if count > 1 {
                let first = part(group);
                waiting.push((start + first, count - first));
                waiting.push((start, first));
            }
        }
        Self { nodes }
    }

    /// Calls `found` with every item whose box `near` accepts, going down only where it accepts the
    /// box around them. Gives the number of boxes tried.
    fn walk(&self, near: impl Fn(&Bounds) -> bool, mut found: impl FnMut(T)) -> usize {
        let mut index = 0;
        let mut tried = 0;
        for _ in 0..self.nodes.len() {
            let Some(node) = self.nodes.get(index) else {
                break;
            };
            tried += 1;
            if near(&node.bounds) {
                index += 1;
                node.item.into_iter().for_each(&mut found);
            } else {
                index = node.after;
            }
        }
        tried
    }

    /// Calls `found` with every item whose box shares a point with `bounds`. Gives the number of
    /// boxes tried.
    pub fn near(&self, bounds: &Bounds, found: impl FnMut(T)) -> usize {
        self.walk(|other| other.overlaps(bounds), found)
    }

    /// Calls `found` with every item whose box `ray` meets. Gives the number of boxes tried.
    pub fn along(&self, ray: &Ray, found: impl FnMut(T)) -> usize {
        self.walk(|other| other.meets(ray), found)
    }
}

#[cfg(test)]
mod tests {
    use super::{Bounds, split};
    use mjk_math::Vec3;

    /// Cubes of 1 m along north, the first at each place in `starts`.
    fn row(starts: [f64; 4]) -> Vec<(Bounds, ())> {
        let cube = |north: f64| Bounds {
            low_m: Vec3::new(north, 0.0, 0.0),
            high_m: Vec3::new(north + 1.0, 1.0, 1.0),
        };
        starts.map(|north| (cube(north), ())).to_vec()
    }

    #[test]
    fn a_split_leaves_the_least_surface_for_each_item() {
        // Three cubes in a row have half a surface of 7 m², and one of 3 m²: 7·3 + 3·1.
        assert_eq!(split(&row([0.0, 1.0, 2.0, 10.0])), (24.0, 3));
        assert_eq!(split(&row([0.0, 8.0, 9.0, 10.0])), (24.0, 1));
        // Two and two: 5·2 + 5·2.
        assert_eq!(split(&row([0.0, 1.0, 9.0, 10.0])), (20.0, 2));
    }
}
