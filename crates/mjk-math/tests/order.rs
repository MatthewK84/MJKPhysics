//! The larger and smaller of two numbers (#14): as in the standard library, with one answer where
//! that has two.

use mjk_math::{larger, smaller};

fn bits(numbers: [f64; 4]) -> [u64; 4] {
    numbers.map(f64::to_bits)
}

#[test]
fn different_numbers_are_ordered() {
    let found = [
        larger(1.0, 2.0),
        larger(2.0, 1.0),
        larger(-1.0, -2.0),
        larger(-0.0, 1.0),
    ];
    assert_eq!(bits(found), bits([2.0, 2.0, -1.0, 1.0]));
    let lower = [
        smaller(1.0, 2.0),
        smaller(2.0, 1.0),
        smaller(-1.0, -2.0),
        smaller(-0.0, 1.0),
    ];
    assert_eq!(bits(lower), bits([1.0, 1.0, -2.0, -0.0]));
}

#[test]
fn the_first_of_two_zeros_is_kept() {
    let found = [
        larger(0.0, -0.0),
        larger(-0.0, 0.0),
        smaller(0.0, -0.0),
        smaller(-0.0, 0.0),
    ];
    assert_eq!(bits(found), bits([0.0, -0.0, 0.0, -0.0]));
}

#[test]
fn what_is_not_a_number_gives_way() {
    let nan = f64::NAN;
    let found = [
        larger(nan, 1.0),
        larger(1.0, nan),
        smaller(nan, 1.0),
        smaller(1.0, nan),
    ];
    assert_eq!(bits(found), bits([1.0; 4]));
    assert!(larger(nan, nan).is_nan() && smaller(nan, nan).is_nan());
}
