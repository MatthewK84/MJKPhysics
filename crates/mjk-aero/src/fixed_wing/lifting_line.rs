//! Where along a wing its lift is ([#68](https://github.com/MatthewK84/MJKPhysics/issues/68)),
//! Eqs. (LOAD-5) to (LOAD-8).
//!
//! The coefficients say how much lift and rolling moment there is. Prandtl's lifting line says how a
//! wing of this chord and twist spreads them along its span. The strips' lift adds up to the lift
//! given, and its moment to the moment given: nothing here feeds back into the flight.

use core::f64::consts::PI;

/// The strips a wing is divided into, all of one width, from the left tip to the right.
pub const STRIPS: usize = 24;

/// The harmonics of the circulation, and the places at which they are fitted.
const HARMONICS: usize = 24;

/// The right-hand sides solved for at once: an even angle of attack, one that rises along the
/// span, and the wing's twist.
const SIDES: usize = 3;

/// A row of the equations with its right-hand sides.
type Row = [f64; HARMONICS + SIDES];

/// The lift slope of a thin section, 1/rad.
const SECTION_SLOPE: f64 = 2.0 * PI;

/// The spread of a wing's lift, for any flight of it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiftSpread {
    span_m: f64,
    /// Lift per meter of span for each newton of lift, 1/m.
    even: [f64; STRIPS],
    /// Lift per meter for each newton-meter that lifts the right wing, 1/m².
    rolling: [f64; STRIPS],
    /// Lift per meter for each pascal of dynamic pressure that the twist gives with no lift in all, m.
    twisted: [f64; STRIPS],
}

/// `index` as a number.
fn count(index: usize) -> f64 {
    u32::try_from(index).map_or(f64::NAN, f64::from)
}

/// The place of strip `index`'s middle along the span, from −1 at the left tip to 1 at the right.
fn middle(index: usize) -> f64 {
    (count(index) + 0.5) * 2.0 / count(STRIPS) - 1.0
}

/// Eq. (LOAD-6) at the angle `theta`, for a chord that is `ratio` of the span and the angles of
/// attack `angles`.
fn row(theta: f64, ratio: f64, angles: [f64; SIDES]) -> Row {
    let mu = 0.25 * SECTION_SLOPE * ratio;
    let sin = libm::sin(theta);
    let mut row = [0.0; HARMONICS + SIDES];
    let (left, right) = row.split_at_mut(HARMONICS);
    for (index, slot) in left.iter_mut().enumerate() {
        let n = count(index + 1);
        *slot = libm::sin(n * theta) * (sin + n * mu);
    }
    for (slot, angle) in right.iter_mut().zip(angles) {
        *slot = mu * sin * angle;
    }
    row
}

/// `row` less `factor` times `other`.
fn less(mut row: Row, other: &Row, factor: f64) -> Row {
    for (value, own) in row.iter_mut().zip(other) {
        *value -= factor * own;
    }
    row
}

/// Gauss and Jordan's elimination, largest pivot first: leaves each solution in the last columns.
fn eliminate(rows: &mut [Row; HARMONICS]) {
    for column in 0..HARMONICS {
        let size = |row: &Row| row.get(column).copied().unwrap_or_default().abs();
        let largest = rows
            .iter()
            .enumerate()
            .skip(column)
            .max_by(|(_, one), (_, other)| size(one).total_cmp(&size(other)))
            .map_or(column, |(index, _)| index);
        rows.swap(column, largest);
        let Some(pivot) = rows.get(column).copied() else {
            return;
        };
        let scale = pivot.get(column).copied().unwrap_or(f64::NAN);
        let unit = pivot.map(|value| value / scale);
        for (index, row) in rows.iter_mut().enumerate() {
            let factor = row.get(column).copied().unwrap_or_default();
            *row = if index == column {
                unit
            } else {
                less(*row, &unit, factor)
            };
        }
    }
}

/// The circulation of the solution in column `side` at the middle of each strip, over `2bV`.
fn circulation(rows: &[Row; HARMONICS], side: usize) -> [f64; STRIPS] {
    let mut strips = [0.0; STRIPS];
    for (index, slot) in strips.iter_mut().enumerate() {
        let theta = libm::acos(-middle(index));
        *slot = rows
            .iter()
            .filter_map(|row| row.get(HARMONICS + side))
            .enumerate()
            .map(|(n, strength)| strength * libm::sin(count(n + 1) * theta))
            .sum();
    }
    strips
}

impl LiftSpread {
    /// The spread along a wing `span_m` wide whose chord and incidence, m and rad, are those of
    /// `section` at a distance `y` to the right of its middle, m.
    #[must_use]
    pub fn new(span_m: f64, section: impl Fn(f64) -> (f64, f64)) -> Self {
        let mut rows = [[0.0; HARMONICS + SIDES]; HARMONICS];
        for (index, slot) in rows.iter_mut().enumerate() {
            let theta = PI * (count(index) + 0.5) / count(HARMONICS);
            let place = -libm::cos(theta);
            let (chord_m, incidence_rad) = section(0.5 * span_m * place);
            *slot = row(theta, chord_m / span_m, [1.0, place, incidence_rad]);
        }
        eliminate(&mut rows);
        let width_m = span_m / count(STRIPS);
        let [flat, sloped, turned] = [0, 1, 2].map(|side| circulation(&rows, side));
        let lift: f64 = flat.iter().sum::<f64>() * width_m;
        let moment: f64 = sloped
            .iter()
            .enumerate()
            .map(|(index, own)| own * 0.5 * span_m * middle(index) * width_m)
            .sum();
        let even = flat.map(|own| own / lift);
        let mut twisted = turned.map(|own| 4.0 * span_m * own);
        let twisted_lift: f64 = twisted.iter().sum::<f64>() * width_m;
        for (own, share) in twisted.iter_mut().zip(even) {
            *own -= twisted_lift * share;
        }
        Self {
            span_m,
            even,
            rolling: sloped.map(|own| own / moment),
            twisted,
        }
    }

    /// The wing's span, m.
    #[must_use]
    pub const fn span_m(&self) -> f64 {
        self.span_m
    }

    /// The width of each strip, m.
    #[must_use]
    pub fn width_m(&self) -> f64 {
        self.span_m / count(STRIPS)
    }

    /// Where the strips' middles are, to the right of the wing's middle, m.
    #[must_use]
    pub fn places_m(&self) -> [f64; STRIPS] {
        let mut places = [0.0; STRIPS];
        for (index, place) in places.iter_mut().enumerate() {
            *place = 0.5 * self.span_m * middle(index);
        }
        places
    }

    /// The lift per meter of span on each strip, N/m, at the dynamic pressure `pressure_pa`, when the
    /// lift is `lift_n` in all and its moment `roll_n_m` about the forward axis, positive with
    /// the right wing down, Eq. (LOAD-7).
    #[must_use]
    pub fn lift_n_m(&self, pressure_pa: f64, lift_n: f64, roll_n_m: f64) -> [f64; STRIPS] {
        let mut strips = [0.0; STRIPS];
        let shares = self.even.iter().zip(&self.rolling).zip(&self.twisted);
        for (slot, ((even, rolling), twisted)) in strips.iter_mut().zip(shares) {
            *slot = even * lift_n - rolling * roll_n_m + twisted * pressure_pa;
        }
        strips
    }
}
