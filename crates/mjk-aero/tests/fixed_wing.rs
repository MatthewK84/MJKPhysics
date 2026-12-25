//! The fixed-wing coefficients' own rules (#43): the aspect ratio and the names of the axes.

use mjk_aero::fixed_wing::{ForceAxes, Reference};

#[test]
fn aspect_ratio_is_span_squared_over_area() {
    let reference = Reference {
        area_m2: 0.5,
        chord_m: 0.25,
        span_m: 3.0,
    };
    assert!((reference.aspect_ratio() - 18.0).abs() < 1e-12);
}

#[test]
fn axes_are_named_as_files_write_them() {
    assert_eq!(ForceAxes::ALL.map(ForceAxes::name), ["stability", "wind"]);
    assert_eq!(ForceAxes::named("stability"), Some(ForceAxes::Stability));
    assert_eq!(ForceAxes::named("wind"), Some(ForceAxes::Wind));
    assert_eq!(ForceAxes::named("body"), None);
}
