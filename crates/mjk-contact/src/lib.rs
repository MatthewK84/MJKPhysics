//! Collision detection and the contact and joint solver.
//!
//! Builds on [`mjk_dynamics`]. It holds collision [`shape`]s and the [`distance()`] between two of
//! them ([#55](https://github.com/MatthewK84/MJKPhysics/issues/55)). Will hold the broadphase and
//! ray queries ([#56](https://github.com/MatthewK84/MJKPhysics/issues/56)), the
//! sequential-impulse solver ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)) and
//! joints ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)).

pub mod distance;
mod epa;
mod gjk;
mod hull;
pub mod shape;
mod simplex;

pub use distance::{Placed, Separation, distance, general_distance};
pub use hull::{ConvexHull, Face, MAX_HULL_POINTS};
pub use shape::{Shape, ShapeError};
