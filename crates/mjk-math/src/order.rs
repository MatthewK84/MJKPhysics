//! The larger and the smaller of two numbers, with one answer for equal ones.
//!
//! The standard library's `f64::max` and `f64::min` leave open which of 0 and −0 they return, and
//! the answer changes with the optimization. Where the sign of a zero goes on to decide something, as in
//! a comparison by `total_cmp`, two builds then part ways (#14).

/// The larger of two numbers. The first if they are equal, 0 and −0 included, and the other if one is
/// not a number.
#[must_use]
pub fn larger(first: f64, second: f64) -> f64 {
    if second > first || first.is_nan() {
        second
    } else {
        first
    }
}

/// The smaller of two numbers, as [`larger`].
#[must_use]
pub fn smaller(first: f64, second: f64) -> f64 {
    if second < first || first.is_nan() {
        second
    } else {
        first
    }
}
