//! Joints between two bodies, or a body and the world
//! ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)): a rope, a ball joint and a hinge,
//! Eqs. (JNT-1) to (JNT-8).

use mjk_math::{Body, Rotation, Vec3};

use crate::scene::{BodyId, SceneError};

/// The most joints in a scene.
pub const MAX_JOINTS: usize = 32;

/// One end of a joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointEnd {
    /// The body it is on; the world if none.
    pub body: Option<BodyId>,
    /// Where on the body, from its center of mass, m. On the world, world axes.
    pub at_m: Vec3<Body>,
}

/// How the two ends of a joint hold each other.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Joint {
    /// A rope without mass that does not stretch: it pulls once it is taut, and never pushes.
    Rope {
        /// Its length, m.
        length_m: f64,
    },
    /// The ends stay together, and the bodies turn as they like.
    Ball,
    /// The ends stay together, and the bodies turn about one axis only.
    Hinge {
        /// The axis, a unit vector on the first body.
        axis: Vec3<Body>,
        /// The second body's axes as seen from the first at the angle zero.
        q_rest: Rotation<Body, Body>,
        /// The least and the greatest angle, rad, within half a turn of zero; any angle if none.
        limits_rad: Option<[f64; 2]>,
    },
}

/// A joint's name in its scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct JointId(pub(crate) usize);

impl Joint {
    /// Refuses a joint that cannot be.
    pub(crate) fn check(&self) -> Result<(), SceneError> {
        match *self {
            Self::Rope { length_m } if !(length_m.is_finite() && length_m > 0.0) => {
                Err(SceneError::RopeLength)
            }
            Self::Hinge { axis, .. } if !(-1e-9..=1e-9).contains(&(axis.norm() - 1.0)) => {
                Err(SceneError::HingeAxis)
            }
            Self::Hinge {
                limits_rad: Some([low, high]),
                ..
            } if !(-core::f64::consts::PI < low && low <= high && high < core::f64::consts::PI) => {
                Err(SceneError::HingeLimits)
            }
            Self::Rope { .. } | Self::Ball | Self::Hinge { .. } => Ok(()),
        }
    }
}
