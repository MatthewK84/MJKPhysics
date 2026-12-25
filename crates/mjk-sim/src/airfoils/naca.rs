//! The four-digit NACA sections ([#52](https://github.com/MatthewK84/MJKPhysics/issues/52)), from
//! their equations in NACA Report 460 (Jacobs, Ward and Pinkerton, 1933).
//!
//! In `naca2412` the camber is 2% of the chord, highest at 40% of it, and the thickness 12%. The
//! last coefficient of the thickness is the usual −0.1036, which closes the trailing edge.

use libm::{atan, cos, sin, sqrt};

/// Points on each side, without the leading edge.
const POINTS: u32 = 20;

/// A section, as shares of the chord.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Shape {
    camber: f64,
    highest: f64,
    thickness: f64,
}

impl Shape {
    /// The shape of `naca` and four digits.
    fn named(name: &str) -> Option<Self> {
        let digits = name.strip_prefix("naca")?;
        let mut values = digits
            .chars()
            .map(|digit| digit.to_digit(10).map(f64::from));
        let [camber, highest, tens, ones] = [
            values.next()??,
            values.next()??,
            values.next()??,
            values.next()??,
        ];
        values.next().is_none().then_some(Self {
            camber: camber / 100.0,
            highest: highest / 10.0,
            thickness: (10.0 * tens + ones) / 100.0,
        })
    }

    /// The camber line's height and slope at `aft`; none without a place for its highest point.
    fn line(&self, aft: f64) -> [f64; 2] {
        let peak = self.highest;
        if peak <= 0.0 {
            return [0.0, 0.0];
        }
        let from_peak = aft - peak;
        let ahead = from_peak.is_sign_negative();
        let length = if ahead { peak } else { 1.0 - peak };
        let scale = self.camber / (length * length);
        [
            scale * (length * length - from_peak * from_peak),
            -2.0 * scale * from_peak,
        ]
    }

    /// Half the thickness at `aft`.
    fn half(&self, aft: f64) -> f64 {
        let series =
            0.2969 * sqrt(aft) + aft * (-0.1260 + aft * (-0.3516 + aft * (0.2843 - aft * 0.1036)));
        5.0 * self.thickness * series
    }

    /// The point at `aft` on the camber line, moved to the `side` of it: 1 for up, −1 for down.
    fn point(&self, aft: f64, side: f64) -> [f64; 2] {
        let [height, slope] = self.line(aft);
        let lean = atan(slope);
        let half = self.half(aft).copysign(side);
        [aft - half * sin(lean), height + half * cos(lean)]
    }
}

/// The outline of the section `name`, in chords, in the order of
/// [`outline`](super::outline); none if it is not a four-digit one.
#[must_use]
pub fn outline(name: &str) -> Option<Vec<[f64; 2]>> {
    let shape = Shape::named(name)?;
    // Closer together at the edges, where the outline turns.
    let place = |index: u32| {
        let turn = core::f64::consts::PI * f64::from(index) / f64::from(POINTS);
        0.5 * (1.0 - cos(turn))
    };
    let over = (0..=POINTS)
        .rev()
        .map(|index| shape.point(place(index), 1.0));
    let under = (1..=POINTS).map(|index| shape.point(place(index), -1.0));
    Some(over.chain(under).collect())
}
