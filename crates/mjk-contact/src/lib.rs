//! Collision detection and the contact and joint solver.
//!
//! Builds on [`mjk_dynamics`]. It holds collision [`shape`]s, the [`distance()`] between two of
//! them, the [`manifold()`] of points where they touch, uneven ground ([`HeightField`]) and the
//! time at which moving bodies meet ([`impact`]) ([#55](https://github.com/MatthewK84/MJKPhysics/issues/55)).
//! Will hold the broadphase and ray queries ([#56](https://github.com/MatthewK84/MJKPhysics/issues/56)), the
//! sequential-impulse solver ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)) and
//! joints ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)).

mod clip;
pub mod distance;
mod epa;
pub mod fixture;
mod gjk;
mod hull;
pub mod manifold;
pub mod shape;
mod simplex;
pub mod sweep;
pub mod terrain;

pub use distance::{Placed, Separation, distance, general_distance};
pub use fixture::Fixture;
pub use hull::{ConvexHull, Face, MAX_HULL_POINTS};
pub use manifold::{Contact, Feature, Line, MAX_CONTACTS, Manifold, manifold};
pub use shape::{Shape, ShapeError};
pub use sweep::{Impact, impact};
pub use terrain::{HeightField, TerrainError};
