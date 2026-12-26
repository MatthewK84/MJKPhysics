//! Frame-tagged linear algebra and quaternions.
//!
//! Lowest math layer of the engine, hand-written with no third-party math crates (ADR 0001).
//! Every vector, matrix and rotation carries its reference frame in its type, so mixing frames
//! is a compile error rather than a wrong answer:
//!
//! - [`Vec3<F>`] — a vector resolved in frame `F`.
//! - [`Mat3<F>`] — a linear operator on `Vec3<F>`, such as an inertia tensor.
//! - [`Rotation<To, From>`] — maps `Vec3<From>` to `Vec3<To>`; `Rotation<World, Body>` is the
//!   attitude $`\mathbf{q}_{WB}`$.
//! - [`Quat`] and [`UnitQuat`] — Hamilton quaternions, scalar first, without frames.
//!
//! Frame markers are [`World`], [`Body`], [`Stability`] and [`Wind`]. Conventions follow the
//! book's conventions page; code comments cite its equations, such as Eq. (CONV-8).
//!
//! Arithmetic and `sqrt` are rounded exactly by IEEE 754, and every transcendental function
//! (`sin`, `cos`, `atan2`) goes through `libm`, so results are bit-identical on every platform.
//! The SO(3) maps are in [`so3`]; Euler angles, for input and output only, are [`EulerAngles`].
//!
//! For reproducible runs, [`Xoshiro256StarStar`] gives seeded random numbers in named streams, and
//! [`StateHasher`] fingerprints a state's exact bits. [`Cholesky`] solves the small symmetric
//! positive definite systems set up before a run, such as a minimum-snap trajectory's.

mod dense;
mod eigen;
mod euler;
mod frame;
mod hash;
mod mat3;
mod order;
mod quat;
mod random;
mod rotation;
pub mod so3;
mod vec3;

pub use dense::{Cholesky, DenseError, DenseMatrix};
pub use eigen::{
    Complex, JACOBI_TOLERANCE, MAX_JACOBI_SWEEPS, MAX_QR_STEPS_EACH, SymmetricEigen, eigenvalues,
};
pub use euler::{EulerAngles, GIMBAL_LOCK_COS};
pub use frame::{Body, Frame, Part, Stability, Wind, World};
pub use hash::{StateHash, StateHasher, state_hash};
pub use mat3::Mat3;
pub use order::{larger, smaller};
pub use quat::{Quat, UnitQuat};
pub use random::{SplitMix64, Xoshiro256StarStar};
pub use rotation::Rotation;
pub use vec3::Vec3;
