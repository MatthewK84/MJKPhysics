//! Elevator, aileron and rudder to surfaces and back
//! ([#45](https://github.com/MatthewK84/MJKPhysics/issues/45)), Eqs. (ACT-6) and (ACT-7).

use mjk_math::{Body, Mat3, Vec3};

use super::ActuatorError;
use crate::fixed_wing::Deflections;

/// The most control surfaces an aircraft may have.
pub const MAX_SURFACES: usize = 8;

/// Two controls can be told apart if the directions they move the surfaces in are more than a
/// thousandth of a radian apart: `1/sin²` of the angle whose tangent is 1/1000.
const MOST_ALIKE: f64 = 1_000_001.0;

/// How far each surface moves for one of elevator, aileron and rudder, and the way back.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mixer {
    /// Shares of elevator, aileron and rudder, per surface; zero for a surface there is not.
    forward: [Vec3<Body>; MAX_SURFACES],
    /// The controls one of each surface amounts to.
    backward: [Vec3<Body>; MAX_SURFACES],
    count: usize,
}

impl Mixer {
    /// A mixer whose surface `i` moves by `rows[i]` for one of elevator, aileron and rudder.
    ///
    /// # Errors
    ///
    /// [`ActuatorError`] for no surface or more than [`MAX_SURFACES`], a share that is not
    /// finite, or two controls that move the same surfaces in the same proportions.
    pub fn new(rows: &[[f64; 3]]) -> Result<Self, ActuatorError> {
        if !(1..=MAX_SURFACES).contains(&rows.len()) {
            return Err(ActuatorError::Surfaces { count: rows.len() });
        }
        if let Some(value) = rows.iter().flatten().find(|share| !share.is_finite()) {
            return Err(ActuatorError::Parameter {
                name: "a share of a control",
                value: *value,
            });
        }
        let mut forward = [Vec3::zero(); MAX_SURFACES];
        for (slot, row) in forward.iter_mut().zip(rows) {
            *slot = Vec3::from_array(*row);
        }
        let inverse = normal_inverse(&forward).ok_or(ActuatorError::Ambiguous)?;
        Ok(Self {
            backward: forward.map(|row| inverse * row),
            forward,
            count: rows.len(),
        })
    }

    /// How many surfaces there are.
    #[must_use]
    pub const fn count(&self) -> usize {
        self.count
    }

    /// The deflection of each surface for `controls`, rad, before any limit; zero past the last,
    /// Eq. (ACT-6).
    #[must_use]
    pub fn surfaces(&self, controls: &Deflections) -> [f64; MAX_SURFACES] {
        let wanted: Vec3<Body> = Vec3::new(
            controls.elevator_rad,
            controls.aileron_rad,
            controls.rudder_rad,
        );
        self.forward.map(|row| row.dot(wanted))
    }

    /// The controls that `surfaces` amount to, rad: the ones that would move the surfaces there,
    /// or nearest to it in the least-squares sense, Eq. (ACT-7).
    #[must_use]
    pub fn controls(&self, surfaces: &[f64; MAX_SURFACES]) -> Deflections {
        let sum = self
            .backward
            .iter()
            .zip(surfaces)
            .fold(Vec3::<Body>::zero(), |sum, (row, angle)| {
                sum + *row * *angle
            });
        Deflections {
            elevator_rad: sum.x,
            aileron_rad: sum.y,
            rudder_rad: sum.z,
        }
    }
}

/// The inverse of `MᵀM` for the matrix `M` whose rows are `rows`; none if two controls cannot be
/// told apart. A control that moves nothing gets a one on the diagonal, so it always comes back
/// as zero.
fn normal_inverse(rows: &[Vec3<Body>; MAX_SURFACES]) -> Option<Mat3<Body>> {
    let normal = rows
        .iter()
        .fold(Mat3::zero(), |sum, row| sum + Mat3::outer(*row, *row));
    let unmoved = normal
        .diagonal()
        .map(|square| if square > 0.0 { 0.0 } else { 1.0 });
    let filled = normal + Mat3::from_diagonal(unmoved);
    let scale: f64 = filled.diagonal().iter().product();
    if filled.determinant() * MOST_ALIKE > scale {
        return filled.inverse();
    }
    None
}
