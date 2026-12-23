//! Built-in airfoil polars ([#23](https://github.com/MatthewK84/MJKPhysics/issues/23)), which an
//! airframe file names for its propellers' blades, such as `airfoil = "e63"`.
//!
//! Each airfoil is a set of polar rows with the source of every value kept beside it in the
//! repository. Polars are too long to write into airframe files.

pub mod e63;

use mjk_aero::rotor::PolarRow;

/// The names an airframe file may give.
pub const NAMES: [&str; 1] = ["e63"];

/// The polar rows of the airfoil named `name`, if it is built in.
#[must_use]
pub fn rows(name: &str) -> Option<Vec<PolarRow<'static>>> {
    match name {
        "e63" => Some(e63::rows().to_vec()),
        _ => None,
    }
}

/// The outline of the airfoil named `name`, in chords, if it is built in: from the trailing edge over
/// the upper surface to the leading edge and back, the first number pointing aft.
#[must_use]
pub fn outline(name: &str) -> Option<&'static [[f64; 2]]> {
    match name {
        "e63" => Some(&e63::OUTLINE),
        _ => None,
    }
}
