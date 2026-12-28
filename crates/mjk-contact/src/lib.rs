//! Collision detection and the contact and joint solver.
//!
//! Builds on [`mjk_dynamics`]. It holds collision [`shape`]s, the [`distance()`] between two of
//! them, the [`manifold()`] of points where they touch, uneven ground ([`HeightField`]) and the
//! time at which moving bodies meet ([`impact()`]) ([#55](https://github.com/MatthewK84/MJKPhysics/issues/55));
//! trees that find what is near ([`MovingTree`], [`FixedTree`]), and what a ray meets
//! ([`ray_cast`]) ([#56](https://github.com/MatthewK84/MJKPhysics/issues/56)); and the
//! [`ContactWorld`], which finds the impulses that keep bodies out of each other
//! ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)). Will hold joints
//! ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)).

mod body;
pub mod bounds;
pub mod cast;
mod clip;
pub mod distance;
mod epa;
pub mod fixed_tree;
pub mod fixture;
mod gather;
mod gjk;
mod hull;
pub mod joint;
mod link;
pub mod manifold;
mod point;
mod rest;
pub mod scene;
pub mod shape;
mod simplex;
pub mod sweep;
pub mod terrain;
pub mod tree;

pub use bounds::{Bounds, Ray};
pub use cast::{Hit, ray_cast, shape_cast};
pub use distance::{Placed, Separation, distance, general_distance};
pub use fixed_tree::FixedTree;
pub use fixture::Fixture;
pub use hull::{ConvexHull, Face, MAX_HULL_POINTS};
pub use joint::{Joint, JointEnd, JointId, MAX_JOINTS};
pub use manifold::{Contact, Feature, Line, MAX_CONTACTS, Manifold, manifold};
pub use scene::{BodyId, ContactWorld, Material, SceneError, SolveReport, Spring, Touch};
pub use shape::{Shape, ShapeError};
pub use sweep::{Impact, impact};
pub use terrain::{HeightField, Prism, TerrainError};
pub use tree::{Leaf, MovingTree};
