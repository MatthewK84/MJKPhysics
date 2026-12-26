//! A tree of boxes around moving bodies ([#56](https://github.com/MatthewK84/MJKPhysics/issues/56)),
//! which finds those near each other without trying every pair.
//!
//! Each body has a leaf whose box is a little larger than the body, so that the tree changes only
//! once the body leaves it. A new leaf goes down to where it adds little surface, Eq. (COL-14), and
//! turning a branch wherever one side grows two levels taller than the other keeps the height within
//! about one and a half times that of a perfect tree.

use mjk_math::{Vec3, World};

use crate::bounds::{Bounds, Ray};

/// The deepest the walk down goes. A balanced tree this tall would have more leaves than there is
/// memory.
const MAX_HEIGHT: usize = 64;

/// A leaf's name.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Leaf(usize);

#[derive(Clone, Copy, Debug, PartialEq)]
struct Node<T> {
    bounds: Bounds,
    parent: Option<usize>,
    children: Option<[usize; 2]>,
    item: Option<T>,
    height: usize,
}

impl<T> Node<T> {
    const EMPTY: Self = Self {
        bounds: Bounds {
            low_m: Vec3::zero(),
            high_m: Vec3::zero(),
        },
        parent: None,
        children: None,
        item: None,
        height: 0,
    };
}

/// Nodes still to be visited. Going down one level takes one away and adds two, so there are never
/// more than one for each level and one.
struct Waiting {
    nodes: [usize; MAX_HEIGHT + 1],
    count: usize,
}

impl Default for Waiting {
    fn default() -> Self {
        Self {
            nodes: [0; MAX_HEIGHT + 1],
            count: 0,
        }
    }
}

impl Waiting {
    fn push(&mut self, node: usize) {
        if let Some(slot) = self.nodes.get_mut(self.count) {
            *slot = node;
            self.count += 1;
        }
    }

    fn pop(&mut self) -> Option<usize> {
        self.count = self.count.checked_sub(1)?;
        self.nodes.get(self.count).copied()
    }
}

/// The tree. `T` is what a leaf stands for.
#[derive(Clone, Debug, PartialEq)]
pub struct MovingTree<T> {
    nodes: Vec<Node<T>>,
    free: Vec<usize>,
    root: Option<usize>,
    margin: Vec3<World>,
}

impl<T: Copy> MovingTree<T> {
    /// An empty tree whose leaves are `margin_m` larger than their bodies on every side.
    #[must_use]
    pub const fn new(margin_m: f64) -> Self {
        Self {
            nodes: Vec::new(),
            free: Vec::new(),
            root: None,
            margin: Vec3::new(margin_m, margin_m, margin_m),
        }
    }

    fn at(&self, index: usize) -> Node<T> {
        self.nodes.get(index).copied().unwrap_or(Node::EMPTY)
    }

    fn edit(&mut self, index: usize, change: impl FnOnce(&mut Node<T>)) {
        if let Some(node) = self.nodes.get_mut(index) {
            change(node);
        }
    }

    /// Keeps `node` in a free place, and gives its number. Only this grows the tree's memory.
    fn keep(&mut self, node: Node<T>) -> usize {
        if let Some(index) = self.free.pop() {
            self.edit(index, |place| *place = node);
            return index;
        }
        self.nodes.push(node);
        // Room for every node to be freed, so that taking leaves out allocates nothing.
        self.free.reserve(self.nodes.len());
        self.nodes.len() - 1
    }

    fn release(&mut self, index: usize) {
        self.edit(index, |place| *place = Node::EMPTY);
        self.free.push(index);
    }

    /// Makes `children` those of `parent`, and its box and height theirs.
    fn link(&mut self, parent: usize, children: [usize; 2]) {
        let [one, other] = children.map(|child| self.at(child));
        for child in children {
            self.edit(child, |node| node.parent = Some(parent));
        }
        self.edit(parent, |node| {
            node.children = Some(children);
            node.bounds = one.bounds.union(&other.bounds);
            node.height = one.height.max(other.height) + 1;
        });
    }

    /// Puts `new` in the place of `old` under `parent`, or at the top.
    fn replace(&mut self, parent: Option<usize>, old: usize, new: usize) {
        let above = parent.and_then(|index| Some((index, self.at(index).children?)));
        if let Some((index, children)) = above {
            self.link(
                index,
                children.map(|child| if child == old { new } else { child }),
            );
        } else {
            self.root = Some(new);
            self.edit(new, |node| node.parent = None);
        }
    }

    /// Adds a leaf around `bounds`.
    pub fn insert(&mut self, bounds: Bounds, item: T) -> Leaf {
        let leaf = self.keep(Node {
            bounds: bounds.grown(self.margin),
            item: Some(item),
            ..Node::EMPTY
        });
        self.hang(leaf);
        Leaf(leaf)
    }

    /// Hangs a loose leaf into the tree, beside another.
    fn hang(&mut self, leaf: usize) {
        let Some(root) = self.root else {
            self.root = Some(leaf);
            return;
        };
        let sibling = self.sibling(root, &self.at(leaf).bounds);
        let parent = self.at(sibling).parent;
        let branch = self.keep(Node::EMPTY);
        self.link(branch, [sibling, leaf]);
        // The link has changed the sibling's parent, not the parent's child.
        self.replace(parent, sibling, branch);
        self.settle(parent);
    }

    /// The leaf beside which one with `bounds` adds little surface: down from `root`, always to the
    /// child that grows less. Beside a leaf, no branch gains more than one level, which is what
    /// keeps the tree's balance.
    fn sibling(&self, root: usize, bounds: &Bounds) -> usize {
        let mut best = root;
        for _ in 0..MAX_HEIGHT {
            let Some(children) = self.at(best).children else {
                break;
            };
            let [one, other] = children.map(|child| {
                let below = self.at(child);
                let joined = below.bounds.union(bounds).half_surface_m2();
                // A leaf becomes a new branch; a branch only grows.
                let had = below.children.map(|_| below.bounds.half_surface_m2());
                (joined - had.unwrap_or_default(), child)
            });
            let is_other = other.0.total_cmp(&one.0).is_lt();
            best = if is_other { other.1 } else { one.1 };
        }
        best
    }

    /// Fits every branch from `index` up to its children, and turns those that lean.
    fn settle(&mut self, index: Option<usize>) {
        let mut next = index;
        for _ in 0..MAX_HEIGHT {
            let Some(branch) = next else {
                break;
            };
            let top = self.balance(branch);
            next = self.at(top).parent;
        }
    }

    /// Turns the branch if one of its children is two levels taller than the other: the taller one
    /// takes its place, and gives it its own lower child. Gives the node now in that place.
    fn balance(&mut self, branch: usize) -> usize {
        let Some([one, other]) = self.at(branch).children else {
            return branch;
        };
        self.link(branch, [one, other]);
        let (tall, low) = if self.at(one).height.cmp(&self.at(other).height).is_gt() {
            (one, other)
        } else {
            (other, one)
        };
        let leans = self.at(tall).height > self.at(low).height + 1;
        let Some([first, second]) = self.at(tall).children.filter(|_| leans) else {
            return branch;
        };
        let (stays, moves) = if self.at(first).height.cmp(&self.at(second).height).is_gt() {
            (first, second)
        } else {
            (second, first)
        };
        let parent = self.at(branch).parent;
        self.link(branch, [low, moves]);
        self.link(tall, [branch, stays]);
        self.replace(parent, branch, tall);
        tall
    }

    /// Takes a leaf out of the tree but keeps its node.
    fn unhook(&mut self, leaf: usize) {
        let Some(parent) = self.at(leaf).parent else {
            self.root = self.root.filter(|root| *root != leaf);
            return;
        };
        let branch = self.at(parent);
        let mut siblings = branch.children.into_iter().flatten();
        let sibling = siblings.rfind(|child| *child != leaf);
        self.edit(leaf, |node| node.parent = None);
        if let Some(sibling) = sibling {
            self.replace(branch.parent, parent, sibling);
        }
        self.release(parent);
        self.settle(branch.parent);
    }

    /// Takes a leaf away, and gives what it stood for; none if it is gone already.
    pub fn remove(&mut self, leaf: Leaf) -> Option<T> {
        let item = self.at(leaf.0).item?;
        self.unhook(leaf.0);
        self.release(leaf.0);
        Some(item)
    }

    /// Moves a leaf to `bounds`. True if it had left its larger box, so that the tree changed.
    pub fn update(&mut self, leaf: Leaf, bounds: &Bounds) -> bool {
        let node = self.at(leaf.0);
        if node.item.is_none() || node.bounds.holds(bounds) {
            return false;
        }
        self.unhook(leaf.0);
        let fat = bounds.grown(self.margin);
        self.edit(leaf.0, |own| own.bounds = fat);
        self.hang(leaf.0);
        true
    }

    /// The number of levels above the leaves.
    #[must_use]
    pub fn height(&self) -> usize {
        self.root.map_or(0, |root| self.at(root).height)
    }

    /// Calls `found` with every leaf that `near` accepts, going down only where it accepts the box.
    /// Gives the number of boxes tried.
    fn walk(&self, near: impl Fn(&Bounds) -> bool, mut found: impl FnMut(Leaf, T)) -> usize {
        let mut waiting = Waiting::default();
        if let Some(root) = self.root {
            waiting.push(root);
        }
        let mut tried = 0;
        for _ in 0..self.nodes.len() {
            let Some(index) = waiting.pop() else {
                break;
            };
            let node = self.at(index);
            tried += 1;
            if near(&node.bounds) {
                node.item
                    .into_iter()
                    .for_each(|item| found(Leaf(index), item));
                let children = node.children.into_iter().flatten();
                children.for_each(|child| waiting.push(child));
            }
        }
        tried
    }

    /// Calls `found` with every item whose larger box shares a point with `bounds`. Gives the number
    /// of boxes tried.
    pub fn near(&self, bounds: &Bounds, mut found: impl FnMut(T)) -> usize {
        self.walk(|other| other.overlaps(bounds), |_, item| found(item))
    }

    /// Calls `found` with every item whose larger box `ray` meets. Gives the number of boxes tried.
    pub fn along(&self, ray: &Ray, mut found: impl FnMut(T)) -> usize {
        self.walk(|other| other.meets(ray), |_, item| found(item))
    }

    /// Calls `found` once with each two items whose larger boxes share a point. Gives the number
    /// of boxes tried.
    pub fn pairs(&self, mut found: impl FnMut(T, T)) -> usize {
        let mut tried = 0;
        for (index, node) in self.nodes.iter().enumerate() {
            let Some(item) = node.item else {
                continue;
            };
            let near = |other: &Bounds| other.overlaps(&node.bounds);
            tried += self.walk(near, after(Leaf(index), |second| found(item, second)));
        }
        tried
    }
}

/// Passes on only the leaves after `first`, so that each pair is found from one side.
fn after<T>(first: Leaf, mut found: impl FnMut(T)) -> impl FnMut(Leaf, T) {
    move |leaf, item| {
        if leaf.cmp(&first).is_gt() {
            found(item);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Bounds, MovingTree};
    use mjk_math::Vec3;

    /// A cube of 1 m, `north_m` away.
    fn cube(north_m: f64) -> Bounds {
        Bounds {
            low_m: Vec3::new(north_m, 0.0, 0.0),
            high_m: Vec3::new(north_m + 1.0, 1.0, 1.0),
        }
    }

    /// The first branch joins what came first, so the new leaf has to choose the second.
    #[test]
    fn a_leaf_hangs_beside_the_one_it_is_near() {
        let mut tree = MovingTree::new(0.0);
        tree.insert(cube(0.0), 0);
        let near = tree.insert(cube(20.0), 1);
        let new = tree.insert(cube(21.0), 2);
        assert_eq!(tree.at(near.0).parent, tree.at(new.0).parent);
        assert_eq!(tree.height(), 2);
    }
}
