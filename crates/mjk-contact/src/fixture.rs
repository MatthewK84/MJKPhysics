//! Shapes fixed to a body ([#55](https://github.com/MatthewK84/MJKPhysics/issues/55)). A body with a
//! hollow, such as an aircraft, is several of them.

use mjk_dynamics::RigidBodyState;
use mjk_math::{Body, Part, Rotation, Vec3};

use crate::distance::Placed;
use crate::shape::Shape;

/// A shape and its place on a body.
#[derive(Clone, Debug, PartialEq)]
pub struct Fixture {
    /// The shape.
    pub shape: Shape,
    /// Its origin from the center of mass, body axes, m.
    pub position_m: Vec3<Body>,
    /// Its part axes on the body.
    pub q_bp: Rotation<Body, Part>,
}

impl Fixture {
    /// Where the shape is while the body is at `state`, Eq. (COL-11).
    #[must_use]
    pub fn placed(&self, state: &RigidBodyState) -> Placed<'_> {
        Placed {
            shape: &self.shape,
            position_m: state.position_m + state.q_wb.rotate(self.position_m),
            q_wp: state.q_wb * self.q_bp,
        }
    }

    /// How far the shape reaches from the center of mass, m.
    #[must_use]
    pub fn reach_m(&self) -> f64 {
        self.shape
            .reach_m(self.q_bp.inverse().rotate(-self.position_m))
    }
}
