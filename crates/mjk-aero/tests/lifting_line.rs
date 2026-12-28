//! The spread of a wing's lift (#68): Prandtl's exact answers for an elliptic wing, a
//! straight one's order, and sums that give back the lift and the moment.

use core::f64::consts::PI;

use mjk_aero::fixed_wing::{LiftSpread, STRIPS};

const SPAN_M: f64 = 3.0;
const ROOT_M: f64 = 0.4;

fn close(found: f64, expected: f64, tolerance: f64) -> bool {
    (found - expected).abs() <= tolerance
}

/// How wide an elliptic wing's chord is over its root's, `right_m` from the middle.
fn ellipse(right_m: f64) -> f64 {
    let share = right_m / (0.5 * SPAN_M);
    (1.0 - share * share).max(0.0).sqrt()
}

/// Lift per meter in newtons for 1 Pa, 10 N and −4 N·m, over the strips' middles.
fn sums(spread: &LiftSpread, strips: &[f64; STRIPS]) -> [f64; 2] {
    let width_m = spread.width_m();
    let lift: f64 = strips.iter().sum::<f64>() * width_m;
    let places = spread.places_m();
    let moment: f64 = strips.iter().zip(places).map(|(own, y)| own * y).sum();
    [lift, -moment * width_m]
}

#[test]
fn the_strips_give_back_the_lift_and_the_moment() {
    let spread = LiftSpread::new(SPAN_M, |right_m| {
        let out = right_m.abs() / (0.5 * SPAN_M);
        (ROOT_M * (1.0 - 0.5 * out), 0.05 - 0.04 * out)
    });
    for (pressure_pa, lift_n, roll_n_m) in
        [(200.0, 90.0, 0.0), (150.0, -20.0, 7.0), (0.0, 0.0, -3.0)]
    {
        let strips = spread.lift_n_m(pressure_pa, lift_n, roll_n_m);
        let [lift, roll] = sums(&spread, &strips);
        assert!(close(lift, lift_n, 1e-10), "{lift} N, not {lift_n}");
        assert!(close(roll, roll_n_m, 1e-10), "{roll} N·m, not {roll_n_m}");
    }
}

#[test]
fn the_strips_are_equal_and_go_from_left_to_right() {
    let spread = LiftSpread::new(SPAN_M, |_| (ROOT_M, 0.0));
    assert!(close(spread.span_m(), 3.0, 0.0));
    assert!(close(spread.width_m(), 0.125, 1e-15));
    let places = spread.places_m();
    let expected = (0..24_u32).map(|index| -1.4375 + 0.125 * f64::from(index));
    for (place, own) in places.iter().zip(expected) {
        assert!(close(*place, own, 1e-14), "{place}, not {own}");
    }
}

#[test]
fn an_elliptic_wing_has_elliptic_lift_and_the_twist_and_roll_of_theory() {
    // This twist drives the third harmonic alone: 4η² − 1 is sin 3θ / sin θ.
    let twist = |right_m: f64| {
        let share = right_m / (0.5 * SPAN_M);
        0.03 * (4.0 * share * share - 1.0)
    };
    let spread = LiftSpread::new(SPAN_M, |right_m| {
        (ROOT_M * ellipse(right_m), twist(right_m))
    });
    let even = spread.lift_n_m(0.0, 1.0, 0.0);
    let rolling = spread.lift_n_m(0.0, 0.0, -1.0);
    let twisted = spread.lift_n_m(1.0, 0.0, 0.0);
    let mu = 0.25 * 2.0 * PI * ROOT_M / SPAN_M;
    let third = 0.03 * mu / (1.0 + 3.0 * mu);
    for (index, right_m) in spread.places_m().into_iter().enumerate() {
        let (share, height) = (right_m / (0.5 * SPAN_M), ellipse(right_m));
        let at = |strips: &[f64; STRIPS]| strips.get(index).copied().unwrap_or(f64::NAN);
        // The ellipse's area, and its first moment, over the strips' middles are these within 1%.
        let lift = 4.0 / (PI * SPAN_M) * height;
        assert!(
            close(at(&even), lift, 0.01 * lift),
            "{right_m}: {} 1/m",
            at(&even)
        );
        let roll = 32.0 / (PI * SPAN_M * SPAN_M) * share * height;
        assert!(
            close(at(&rolling), roll, 0.012 * roll.abs()),
            "{right_m}: {}",
            at(&rolling)
        );
        let turned = 4.0 * SPAN_M * third * (4.0 * share * share - 1.0) * height;
        assert!(
            close(at(&twisted), turned, 5e-4),
            "{right_m}: {} m",
            at(&twisted)
        );
    }
}

#[test]
fn a_straight_wing_carries_less_toward_its_tips() {
    // Of the same lift, more in the middle than an even spread's 1 and less than an ellipse's 4/π.
    let spread = LiftSpread::new(SPAN_M, |_| (SPAN_M / (2.0 * PI), 0.0));
    let strips = spread.lift_n_m(0.0, SPAN_M, 0.0);
    let middle = strips.get(STRIPS / 2).copied().unwrap_or(f64::NAN);
    assert!(middle > 1.1 && middle < 4.0 / PI, "{middle}");
    let right = strips.iter().skip(STRIPS / 2);
    let pairs = right.clone().zip(right.skip(1));
    assert!(pairs.clone().count() == 11 && pairs.into_iter().all(|(own, next)| own > next));
    for (own, other) in strips.iter().zip(strips.iter().rev()) {
        assert!(close(*own, *other, 1e-12), "{own} and {other}");
    }
}

#[test]
fn a_twist_of_one_side_lifts_that_side() {
    // Without lift or roll in all, what is left of a twist that grows toward the tips lifts the
    // right one.
    let spread = LiftSpread::new(SPAN_M, |right_m| {
        let out = right_m / (0.5 * SPAN_M);
        (ROOT_M, 0.1 * out * out * out)
    });
    let strips = spread.lift_n_m(200.0, 0.0, 0.0);
    let [left, right] = [strips.first(), strips.last()].map(|own| own.copied().unwrap_or(f64::NAN));
    assert!(right > 0.5, "{right} N/m");
    assert!(close(left, -right, 1e-9), "{left} N/m, not {}", -right);
}
