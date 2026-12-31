//! Built-in airfoil polars ([#23](https://github.com/MatthewK84/MJKPhysics/issues/23)), which an
//! airframe file names for its propellers' blades, such as `airfoil = "e63"`.
//!
//! Each airfoil is a set of polar rows with the source of every value kept beside it in the
//! repository. Polars are too long to write into airframe files.

pub mod e63;
mod naca;
pub mod sda1075;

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

/// True if `name` is a wing section: `naca` and four digits with some thickness, or built in.
#[must_use]
pub fn is_section(name: &str) -> bool {
    let digits = name.strip_prefix("naca").unwrap_or_default();
    let four = digits.len() == 4 && digits.bytes().all(|digit| digit.is_ascii_digit());
    (four && !digits.ends_with("00")) || NAMES.contains(&name)
}

/// The outline of the wing section named `name`, as [`outline`]: a built-in one or a four-digit
/// NACA one.
#[must_use]
pub fn section(name: &str) -> Option<Vec<[f64; 2]>> {
    let built_in = outline(name).map(<[[f64; 2]]>::to_vec);
    built_in.or_else(|| naca::outline(name))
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
