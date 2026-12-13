//! Airfoil polars ([#21](https://github.com/MatthewK84/MJKPhysics/issues/21)): lift and drag
//! coefficients against angle of attack and Reynolds number, from tables, with the Viterna
//! extension past the tables' ends, Eqs. (BEMT-9) to (BEMT-13).
//!
//! Each row of a polar is one Reynolds number, sampled at evenly spaced angles of attack. Within
//! a row the coefficients are linear between samples; between rows they are linear in Reynolds
//! number, Eq. (BEMT-8). Past either end of a row the Viterna–Janetzke flat-plate extension takes
//! over, anchored at that row's end point, so the polar covers every angle from −180° to 180°.

use core::f64::consts::{FRAC_PI_2, PI};

use super::RotorError;

/// The most Reynolds numbers a polar holds.
pub const MAX_POLAR_ROWS: usize = 8;

/// The most angles of attack a polar row holds.
pub const MAX_POLAR_POINTS: usize = 96;

/// The fraction of the extended lift kept when the flow meets the airfoil from behind,
/// Eq. (BEMT-12).
const REVERSED_LIFT_FRACTION: f64 = 0.7;

/// The aspect ratio above which Viterna's drag correlation stops growing, Eq. (BEMT-9).
const MAX_VITERNA_ASPECT_RATIO: f64 = 50.0;

/// One Reynolds number's coefficients, as given to [`Polar::new`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PolarRow<'a> {
    /// The Reynolds number.
    pub reynolds: f64,
    /// The first angle of attack, rad.
    pub first_alpha_rad: f64,
    /// The spacing of the angles of attack, rad.
    pub alpha_step_rad: f64,
    /// Lift coefficients, one per angle.
    pub lift: &'a [f64],
    /// Drag coefficients, one per angle.
    pub drag: &'a [f64],
}

/// The coefficients at one angle of attack and Reynolds number.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Coefficients {
    /// Lift coefficient.
    pub lift: f64,
    /// Drag coefficient.
    pub drag: f64,
    /// True if the Reynolds number is outside the polar's rows, so the nearest row was used.
    pub reynolds_out_of_range: bool,
}

/// Where Viterna's extension starts on one side of a row, and its constants, Eq. (BEMT-10).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Viterna {
    /// The anchor angle, rad, positive: the row's last angle, or minus its first.
    alpha_rad: f64,
    /// Lift at the anchor, with the sign of the side.
    lift: f64,
    /// Drag at the anchor.
    drag: f64,
    a2: f64,
    b2: f64,
}

/// A row in fixed storage.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Row {
    reynolds: f64,
    first_alpha_rad: f64,
    alpha_step_rad: f64,
    len: usize,
    lift: [f64; MAX_POLAR_POINTS],
    drag: [f64; MAX_POLAR_POINTS],
    above: Viterna,
    below: Viterna,
}

/// An airfoil's lift and drag against angle of attack and Reynolds number.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Polar {
    rows: [Row; MAX_POLAR_ROWS],
    len: usize,
    max_drag: f64,
}

/// Viterna's largest drag coefficient, at 90°, for a blade of `aspect_ratio`, Eq. (BEMT-9).
fn max_drag(aspect_ratio: f64) -> f64 {
    1.11 + 0.018 * aspect_ratio.min(MAX_VITERNA_ASPECT_RATIO)
}

impl Viterna {
    /// The constants for an anchor at `alpha_rad` (positive) with `lift` and `drag`,
    /// Eq. (BEMT-10).
    fn new(alpha_rad: f64, lift: f64, drag: f64, max_drag: f64) -> Self {
        let (sin, cos) = (libm::sin(alpha_rad), libm::cos(alpha_rad));
        Self {
            alpha_rad,
            lift,
            drag,
            a2: (lift - max_drag * sin * cos) * sin / (cos * cos),
            b2: (drag - max_drag * sin * sin) / cos,
        }
    }

    /// Lift and drag at `alpha_rad`, from the anchor to 90°, Eq. (BEMT-11).
    fn flat_plate(&self, alpha_rad: f64, max_drag: f64) -> (f64, f64) {
        let (sin, cos) = (libm::sin(alpha_rad), libm::cos(alpha_rad));
        let lift = 0.5 * max_drag * libm::sin(2.0 * alpha_rad) + self.a2 * cos * cos / sin;
        let drag = max_drag * sin * sin + self.b2 * cos;
        (lift, drag)
    }

    /// Lift and drag at `alpha_rad`, from the anchor to 180°, Eqs. (BEMT-11) and (BEMT-12).
    fn extend(&self, alpha_rad: f64, max_drag: f64) -> (f64, f64) {
        if alpha_rad <= FRAC_PI_2 {
            return self.flat_plate(alpha_rad, max_drag);
        }
        let mirrored = PI - alpha_rad;
        if mirrored >= self.alpha_rad {
            let (lift, drag) = self.flat_plate(mirrored, max_drag);
            return (-REVERSED_LIFT_FRACTION * lift, drag);
        }
        let fraction = mirrored / self.alpha_rad;
        (-REVERSED_LIFT_FRACTION * self.lift * fraction, self.drag)
    }
}

impl Row {
    const EMPTY: Self = Self {
        reynolds: 0.0,
        first_alpha_rad: 0.0,
        alpha_step_rad: 0.0,
        len: 0,
        lift: [0.0; MAX_POLAR_POINTS],
        drag: [0.0; MAX_POLAR_POINTS],
        above: Viterna {
            alpha_rad: 0.0,
            lift: 0.0,
            drag: 0.0,
            a2: 0.0,
            b2: 0.0,
        },
        below: Viterna {
            alpha_rad: 0.0,
            lift: 0.0,
            drag: 0.0,
            a2: 0.0,
            b2: 0.0,
        },
    };

    fn sample(&self, index: usize) -> (f64, f64) {
        let lift = self.lift.get(index).copied().unwrap_or(f64::NAN);
        let drag = self.drag.get(index).copied().unwrap_or(f64::NAN);
        (lift, drag)
    }

    fn last_alpha_rad(&self) -> f64 {
        self.first_alpha_rad + self.alpha_step_rad * count(self.len.saturating_sub(1))
    }

    /// Lift and drag at `alpha_rad`, from −π to π: the table, or Viterna past its ends,
    /// Eqs. (BEMT-7) and (BEMT-11) to (BEMT-13).
    fn coefficients(&self, alpha_rad: f64, max_drag: f64) -> (f64, f64) {
        if alpha_rad > self.last_alpha_rad() {
            return self.above.extend(alpha_rad, max_drag);
        }
        if alpha_rad < self.first_alpha_rad {
            let (lift, drag) = self.below.extend(-alpha_rad, max_drag);
            return (-lift, drag);
        }
        let position = (alpha_rad - self.first_alpha_rad) / self.alpha_step_rad;
        let last_segment = self.len.saturating_sub(2);
        let segment = whole(position).min(last_segment);
        let fraction = position - count(segment);
        let (lift_0, drag_0) = self.sample(segment);
        let (lift_1, drag_1) = self.sample(segment + 1);
        (
            lift_0 + (lift_1 - lift_0) * fraction,
            drag_0 + (drag_1 - drag_0) * fraction,
        )
    }
}

/// `n` as a float; exact for every count a polar or blade holds.
pub(crate) fn count(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

/// The whole part of `position`, as an index: 0 below 1, and at most [`MAX_POLAR_POINTS`].
///
/// The conversion decodes the double's bits, so it needs no `as` cast: a whole number `n ≥ 1`
/// is `1.m × 2^e`, and `n` is the significand shifted right by `52 − e`.
fn whole(position: f64) -> usize {
    let floor = libm::floor(position.min(count(MAX_POLAR_POINTS)));
    if floor.is_nan() || floor < 1.0 {
        return 0;
    }
    let bits = floor.to_bits();
    let exponent = ((bits >> 52) & 0x7ff).saturating_sub(1023);
    let significand = (bits & 0x000f_ffff_ffff_ffff) + 0x0010_0000_0000_0000;
    let shift = 52_u64.saturating_sub(exponent);
    usize::try_from(significand >> shift).unwrap_or(0)
}

fn check_row(index: usize, row: &PolarRow<'_>) -> Result<(), RotorError> {
    let finite = |value: f64| value.is_finite();
    // A Reynolds number not above 0 is refused by `Polar::new`, which needs each row's to be
    // above the one before, starting from 0.
    let usable = row.reynolds.is_finite()
        && finite(row.first_alpha_rad)
        && row.alpha_step_rad.is_finite()
        && row.alpha_step_rad > 0.0
        && row.lift.len() == row.drag.len()
        && (2..=MAX_POLAR_POINTS).contains(&row.lift.len())
        && row.lift.iter().copied().all(finite)
        && row.drag.iter().all(|drag| drag.is_finite() && *drag >= 0.0);
    if !usable {
        return Err(RotorError::PolarRow { index });
    }
    let last = row.first_alpha_rad + row.alpha_step_rad * count(row.lift.len() - 1);
    if !(row.first_alpha_rad < 0.0
        && last > 0.0
        && last < FRAC_PI_2
        && -row.first_alpha_rad < FRAC_PI_2)
    {
        return Err(RotorError::PolarRange { index });
    }
    Ok(())
}

fn store_row(row: &PolarRow<'_>, max_drag: f64) -> Row {
    let mut stored = Row {
        reynolds: row.reynolds,
        first_alpha_rad: row.first_alpha_rad,
        alpha_step_rad: row.alpha_step_rad,
        len: row.lift.len(),
        ..Row::EMPTY
    };
    for (slot, value) in stored.lift.iter_mut().zip(row.lift) {
        *slot = *value;
    }
    for (slot, value) in stored.drag.iter_mut().zip(row.drag) {
        *slot = *value;
    }
    let (first_lift, first_drag) = stored.sample(0);
    let (last_lift, last_drag) = stored.sample(stored.len - 1);
    stored.above = Viterna::new(stored.last_alpha_rad(), last_lift, last_drag, max_drag);
    stored.below = Viterna::new(-stored.first_alpha_rad, -first_lift, first_drag, max_drag);
    stored
}

impl Polar {
    /// A polar from `rows`, in rising Reynolds number, for a blade of `aspect_ratio` (its radius
    /// over a representative chord), which sets the drag of the Viterna extension.
    ///
    /// # Errors
    ///
    /// A [`RotorError`] for no rows or more than [`MAX_POLAR_ROWS`]; Reynolds numbers that do not
    /// rise strictly; a row with a non-positive Reynolds number or step, 2 to
    /// [`MAX_POLAR_POINTS`] points not matched in lift and drag, a coefficient that is not finite
    /// or a negative drag; a row whose angles do not run from below 0 to above 0 within ±90°; or
    /// an aspect ratio that is not positive and finite.
    pub fn new(rows: &[PolarRow<'_>], aspect_ratio: f64) -> Result<Self, RotorError> {
        if !(1..=MAX_POLAR_ROWS).contains(&rows.len()) {
            return Err(RotorError::PolarRows { rows: rows.len() });
        }
        if !(aspect_ratio.is_finite() && aspect_ratio > 0.0) {
            return Err(RotorError::Parameter {
                name: "the aspect ratio",
                value: aspect_ratio,
            });
        }
        let max_drag = max_drag(aspect_ratio);
        let mut polar = Self {
            rows: [Row::EMPTY; MAX_POLAR_ROWS],
            len: rows.len(),
            max_drag,
        };
        let mut previous = 0.0;
        for (index, (row, slot)) in rows.iter().zip(polar.rows.iter_mut()).enumerate() {
            check_row(index, row)?;
            if row.reynolds <= previous {
                return Err(RotorError::PolarRow { index });
            }
            *slot = store_row(row, max_drag);
            previous = row.reynolds;
        }
        Ok(polar)
    }

    /// Viterna's drag coefficient at 90°, Eq. (BEMT-9).
    #[must_use]
    pub const fn max_drag(&self) -> f64 {
        self.max_drag
    }

    fn row(&self, index: usize) -> &Row {
        self.rows.get(index).unwrap_or(&Row::EMPTY)
    }

    /// Lift and drag at `alpha_rad`, wrapped to −π to π, and `reynolds`, Eqs. (BEMT-7) and
    /// (BEMT-8). Outside the rows' Reynolds numbers the nearest row is used, and flagged.
    #[must_use]
    pub fn coefficients(&self, alpha_rad: f64, reynolds: f64) -> Coefficients {
        let alpha = wrap(alpha_rad);
        let first = self.row(0);
        let last = self.row(self.len - 1);
        let out_of_range = self.len > 1 && !(first.reynolds..=last.reynolds).contains(&reynolds);
        let upper = self
            .rows
            .iter()
            .take(self.len)
            .position(|row| reynolds < row.reynolds)
            .unwrap_or(self.len);
        if upper == 0 || upper == self.len {
            let nearest = if upper == 0 { first } else { last };
            let (lift, drag) = nearest.coefficients(alpha, self.max_drag);
            return Coefficients {
                lift,
                drag,
                reynolds_out_of_range: out_of_range,
            };
        }
        let below = self.row(upper - 1);
        let above = self.row(upper);
        let fraction = (reynolds - below.reynolds) / (above.reynolds - below.reynolds);
        let (lift_0, drag_0) = below.coefficients(alpha, self.max_drag);
        let (lift_1, drag_1) = above.coefficients(alpha, self.max_drag);
        Coefficients {
            lift: lift_0 + (lift_1 - lift_0) * fraction,
            drag: drag_0 + (drag_1 - drag_0) * fraction,
            reynolds_out_of_range: out_of_range,
        }
    }
}

/// `alpha_rad` wrapped to −π to π.
fn wrap(alpha_rad: f64) -> f64 {
    libm::remainder(alpha_rad, 2.0 * PI)
}
