//! Rotor fidelity tiers ([#23](https://github.com/MatthewK84/MJKPhysics/issues/23)),
//! Eqs. (ROTT-1) to (ROTT-6): one call for a rotor's loads, whatever model stands behind it.
//!
//! - Tier 0, [`RotorModel::Coefficients`]: thrust and torque proportional to the speed squared.
//! - Tier 1, [`RotorModel::Table`]: thrust and power coefficients against advance ratio.
//! - Tier 2, [`RotorModel::Bemt`]: blade element momentum theory in axial flow, Eqs. (BEMT-1)
//!   to (BEMT-16).
//! - Tier 3, [`RotorModel::BemtOblique`]: the same in oblique flow, with flapping blades if the
//!   propeller has a hinge, Eqs. (ROTF-1) to (ROTF-11).
//!
//! Tiers 0 to 2 see only the axial part of the wind; tiers 0 and 1 have no blades, so their
//! in-plane forces, hub moments and flapping are zero. Tiers 0 and 1 can be generated from a
//! propeller's blades at a calibration point, [`calibrate`] and [`advance_table`], so that
//! every tier gives the same thrust and torque there.

use core::f64::consts::PI;

use mjk_env::Air;

use super::RotorError;
use super::airfoil::count;
use super::bemt::{Performance, Propeller};
use super::flapping::Flapping;
use super::oblique::{ObliqueValidity, RelativeWind, RotorLoads, Spin};

/// The most points an advance-ratio table holds.
pub const MAX_TABLE_POINTS: usize = 64;

/// Doublings of the rotor speed, from 1 rad/s, in search of the calibration thrust, Eq. (ROTT-5).
pub const CALIBRATION_DOUBLINGS: u32 = 40;

/// Halvings of the calibration speed's bracket, Eq. (ROTT-5).
pub const CALIBRATION_HALVINGS: u32 = 60;

/// A rotor model's fidelity, from the simplest.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum RotorTier {
    /// Tier 0: thrust and torque coefficients, Eq. (ROTT-1).
    Coefficients,
    /// Tier 1: an advance-ratio table, Eqs. (ROTT-2) to (ROTT-4).
    Table,
    /// Tier 2: blade element momentum theory in axial flow.
    Bemt,
    /// Tier 3: blade element momentum theory in oblique flow, with flapping.
    BemtOblique,
}

impl RotorTier {
    /// Every tier, from the simplest.
    pub const ALL: [Self; 4] = [
        Self::Coefficients,
        Self::Table,
        Self::Bemt,
        Self::BemtOblique,
    ];

    /// The tier's number, 0 to 3.
    #[must_use]
    pub const fn number(self) -> u32 {
        match self {
            Self::Coefficients => 0,
            Self::Table => 1,
            Self::Bemt => 2,
            Self::BemtOblique => 3,
        }
    }

    /// The tier's name, as an airframe file writes it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Coefficients => "coefficients",
            Self::Table => "table",
            Self::Bemt => "bemt",
            Self::BemtOblique => "bemt-oblique",
        }
    }

    /// The tier an airframe file names `name`, if any.
    #[must_use]
    pub fn named(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|tier| tier.name() == name)
    }
}

/// Tier 0's coefficients, Eq. (ROTT-1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QuadraticCoefficients {
    thrust_n_s2: f64,
    torque_n_m_s2: f64,
}

impl QuadraticCoefficients {
    /// Thrust `k_T·ω²` and torque `k_Q·ω²`, with `k_T` in N·s² and `k_Q` in N·m·s².
    ///
    /// # Errors
    ///
    /// A [`RotorError`] if either coefficient is not positive and finite.
    pub fn new(thrust_n_s2: f64, torque_n_m_s2: f64) -> Result<Self, RotorError> {
        for (name, value) in [
            ("the thrust coefficient k_T", thrust_n_s2),
            ("the torque coefficient k_Q", torque_n_m_s2),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(RotorError::Parameter { name, value });
            }
        }
        Ok(Self {
            thrust_n_s2,
            torque_n_m_s2,
        })
    }

    /// `k_T`, N·s².
    #[must_use]
    pub const fn thrust_n_s2(&self) -> f64 {
        self.thrust_n_s2
    }

    /// `k_Q`, N·m·s².
    #[must_use]
    pub const fn torque_n_m_s2(&self) -> f64 {
        self.torque_n_m_s2
    }
}

/// One point of an advance-ratio table.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AdvancePoint {
    /// The advance ratio `J = V/(nD)`.
    pub advance_ratio: f64,
    /// The thrust coefficient `C_T = T/(ρn²D⁴)`.
    pub thrust_coefficient: f64,
    /// The power coefficient `C_P = P/(ρn³D⁵)`.
    pub power_coefficient: f64,
}

/// Tier 1's table: thrust and power coefficients against advance ratio, linear between points,
/// Eqs. (ROTT-2) to (ROTT-4).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdvanceTable {
    points: [AdvancePoint; MAX_TABLE_POINTS],
    len: usize,
    diameter_m: f64,
}

impl AdvanceTable {
    /// A table of `points`, in rising advance ratio, for a propeller of diameter `diameter_m`.
    ///
    /// # Errors
    ///
    /// A [`RotorError`] if the diameter is not positive and finite, there are fewer than 2 or
    /// more than [`MAX_TABLE_POINTS`] points, or a point is not finite or does not rise in
    /// advance ratio.
    pub fn new(points: &[AdvancePoint], diameter_m: f64) -> Result<Self, RotorError> {
        if !(diameter_m.is_finite() && diameter_m > 0.0) {
            return Err(RotorError::Parameter {
                name: "the diameter",
                value: diameter_m,
            });
        }
        if !(2..=MAX_TABLE_POINTS).contains(&points.len()) {
            return Err(RotorError::TableLength {
                points: points.len(),
            });
        }
        let mut table = Self {
            points: [AdvancePoint::default(); MAX_TABLE_POINTS],
            len: points.len(),
            diameter_m,
        };
        let mut before = f64::NEG_INFINITY;
        for (index, (slot, point)) in table.points.iter_mut().zip(points).enumerate() {
            let finite =
                point.thrust_coefficient.is_finite() && point.power_coefficient.is_finite();
            if !(finite && point.advance_ratio.is_finite() && point.advance_ratio > before) {
                return Err(RotorError::TablePoint { index });
            }
            before = point.advance_ratio;
            *slot = *point;
        }
        Ok(table)
    }

    /// The points, in rising advance ratio.
    pub fn points(&self) -> impl Iterator<Item = &AdvancePoint> {
        self.points.iter().take(self.len)
    }

    /// The propeller's diameter, m.
    #[must_use]
    pub const fn diameter_m(&self) -> f64 {
        self.diameter_m
    }

    /// The coefficients at `advance_ratio`, linear between points and held at the ends, and
    /// whether the advance ratio was outside the table, Eq. (ROTT-3).
    #[must_use]
    pub fn at(&self, advance_ratio: f64) -> (AdvancePoint, bool) {
        let first = self.point(0);
        let last = self.point(self.len - 1);
        if advance_ratio <= first.advance_ratio {
            return (first, advance_ratio < first.advance_ratio);
        }
        if advance_ratio >= last.advance_ratio {
            return (last, advance_ratio > last.advance_ratio);
        }
        let segment = self
            .points()
            .zip(self.points().skip(1))
            .find(|(_, high)| advance_ratio < high.advance_ratio);
        let Some((low, high)) = segment else {
            return (last, false);
        };
        let fraction =
            (advance_ratio - low.advance_ratio) / (high.advance_ratio - low.advance_ratio);
        let between = |a: f64, b: f64| a + (b - a) * fraction;
        let point = AdvancePoint {
            advance_ratio,
            thrust_coefficient: between(low.thrust_coefficient, high.thrust_coefficient),
            power_coefficient: between(low.power_coefficient, high.power_coefficient),
        };
        (point, false)
    }

    fn point(&self, index: usize) -> AdvancePoint {
        self.points.get(index).copied().unwrap_or_default()
    }
}

/// A rotor's model at one of the four tiers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RotorModel {
    /// Tier 0.
    Coefficients(QuadraticCoefficients),
    /// Tier 1.
    Table(AdvanceTable),
    /// Tier 2: the propeller's axial solve.
    Bemt(Propeller),
    /// Tier 3: the propeller's oblique solve.
    BemtOblique(Propeller),
}

impl RotorModel {
    /// The model's tier.
    #[must_use]
    pub const fn tier(&self) -> RotorTier {
        match self {
            Self::Coefficients(_) => RotorTier::Coefficients,
            Self::Table(_) => RotorTier::Table,
            Self::Bemt(_) => RotorTier::Bemt,
            Self::BemtOblique(_) => RotorTier::BemtOblique,
        }
    }

    /// The loads turning at `speed_rad_s` in the relative wind `wind`, spinning `spin`, in `air`,
    /// in rotor axes, Eqs. (ROTT-1) to (ROTT-4).
    ///
    /// # Errors
    ///
    /// A [`RotorError`] if the speed is not positive and finite, the axial velocity is not
    /// finite, or the edgewise speed is negative or not finite.
    pub fn loads(
        &self,
        speed_rad_s: f64,
        wind: RelativeWind,
        spin: Spin,
        air: &Air,
    ) -> Result<RotorLoads, RotorError> {
        check(speed_rad_s, wind)?;
        let axial = RelativeWind {
            edgewise_m_s: 0.0,
            ..wind
        };
        Ok(match self {
            Self::Coefficients(coefficients) => coefficient_loads(coefficients, speed_rad_s),
            Self::Table(table) => table_loads(table, speed_rad_s, wind.axial_m_s, air),
            Self::Bemt(propeller) => propeller.solve_oblique(speed_rad_s, axial, spin, air)?,
            Self::BemtOblique(propeller) => {
                propeller.solve_oblique(speed_rad_s, wind, spin, air)?
            }
        })
    }
}

/// The inputs every tier refuses, as the oblique solve refuses them.
fn check(speed_rad_s: f64, wind: RelativeWind) -> Result<(), RotorError> {
    if !(speed_rad_s.is_finite() && speed_rad_s > 0.0) {
        return Err(RotorError::Parameter {
            name: "the rotor speed",
            value: speed_rad_s,
        });
    }
    if !wind.axial_m_s.is_finite() {
        return Err(RotorError::Parameter {
            name: "the axial velocity",
            value: wind.axial_m_s,
        });
    }
    if !(wind.edgewise_m_s.is_finite() && wind.edgewise_m_s >= 0.0) {
        return Err(RotorError::Range {
            name: "the edgewise speed",
            range: "finite and not negative",
            value: wind.edgewise_m_s,
        });
    }
    Ok(())
}

/// Loads with thrust and torque only.
fn axial_only(thrust_n: f64, torque_n_m: f64, speed_rad_s: f64, outside: bool) -> RotorLoads {
    RotorLoads {
        thrust_n,
        h_force_n: 0.0,
        side_force_n: 0.0,
        torque_n_m,
        power_w: torque_n_m * speed_rad_s,
        roll_moment_n_m: 0.0,
        pitch_moment_n_m: 0.0,
        advance_ratio: 0.0,
        flapping: Flapping::default(),
        validity: ObliqueValidity {
            outside_table: outside,
            ..ObliqueValidity::default()
        },
    }
}

/// Tier 0, Eq. (ROTT-1).
fn coefficient_loads(coefficients: &QuadraticCoefficients, speed_rad_s: f64) -> RotorLoads {
    let speed_sq = speed_rad_s * speed_rad_s;
    axial_only(
        coefficients.thrust_n_s2 * speed_sq,
        coefficients.torque_n_m_s2 * speed_sq,
        speed_rad_s,
        false,
    )
}

/// Tier 1, Eqs. (ROTT-2) to (ROTT-4).
fn table_loads(table: &AdvanceTable, speed_rad_s: f64, axial_m_s: f64, air: &Air) -> RotorLoads {
    let revolutions_per_s = speed_rad_s / (2.0 * PI);
    let diameter_m = table.diameter_m;
    let (point, outside) = table.at(axial_m_s / (revolutions_per_s * diameter_m));
    let diameter_4 = diameter_m * diameter_m * diameter_m * diameter_m;
    let thrust_n = point.thrust_coefficient
        * air.density_kg_m3
        * revolutions_per_s
        * revolutions_per_s
        * diameter_4;
    let power_w = point.power_coefficient
        * air.density_kg_m3
        * revolutions_per_s
        * revolutions_per_s
        * revolutions_per_s
        * diameter_4
        * diameter_m;
    axial_only(thrust_n, power_w / speed_rad_s, speed_rad_s, outside)
}

/// The rotor speed at which a propeller's axial solve, in hover, carries a thrust, and its
/// performance there, Eq. (ROTT-5).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calibration {
    /// The rotor speed, rad/s.
    pub speed_rad_s: f64,
    /// The axial solve's performance in hover at that speed.
    pub performance: Performance,
}

impl Calibration {
    /// Tier 0's coefficients through this point, Eq. (ROTT-6).
    ///
    /// # Errors
    ///
    /// A [`RotorError`] if the thrust or torque at the calibration point is not positive.
    pub fn coefficients(&self) -> Result<QuadraticCoefficients, RotorError> {
        let speed_sq = self.speed_rad_s * self.speed_rad_s;
        QuadraticCoefficients::new(
            self.performance.thrust_n / speed_sq,
            self.performance.torque_n_m / speed_sq,
        )
    }
}

/// The hover speed at which `propeller` carries `thrust_n` in `air`, by doubling the speed from
/// 1 rad/s until the thrust is reached and then halving the bracket, Eq. (ROTT-5).
///
/// # Errors
///
/// A [`RotorError`] if the thrust is not positive and finite, or the propeller does not reach
/// it within [`CALIBRATION_DOUBLINGS`] doublings.
pub fn calibrate(
    propeller: &Propeller,
    thrust_n: f64,
    air: &Air,
) -> Result<Calibration, RotorError> {
    if !(thrust_n.is_finite() && thrust_n > 0.0) {
        return Err(RotorError::Parameter {
            name: "the calibration thrust",
            value: thrust_n,
        });
    }
    let thrust_at = |speed_rad_s: f64| -> Result<f64, RotorError> {
        Ok(propeller.solve(speed_rad_s, 0.0, air)?.thrust_n)
    };
    let (mut low, mut high) = (0.0, 1.0);
    let mut doublings = 0;
    // bound: CALIBRATION_DOUBLINGS doublings.
    while thrust_at(high)? < thrust_n {
        if doublings == CALIBRATION_DOUBLINGS {
            return Err(RotorError::Range {
                name: "the calibration thrust",
                range: "within the propeller's reach",
                value: thrust_n,
            });
        }
        (low, high) = (high, 2.0 * high);
        doublings += 1;
    }
    for _ in 0..CALIBRATION_HALVINGS {
        let middle = 0.5 * (low + high);
        if thrust_at(middle)? < thrust_n {
            low = middle;
        } else {
            high = middle;
        }
    }
    Ok(Calibration {
        speed_rad_s: high,
        performance: propeller.solve(high, 0.0, air)?,
    })
}

/// Tier 1's table from `propeller` at `speed_rad_s` in `air`: `points` evenly spaced advance
/// ratios from 0 to `max_advance_ratio`, Eq. (ROTT-6).
///
/// # Errors
///
/// A [`RotorError`] if the speed is not positive and finite, the largest advance ratio is not
/// positive and finite, or the number of points is outside 2 to [`MAX_TABLE_POINTS`].
pub fn advance_table(
    propeller: &Propeller,
    speed_rad_s: f64,
    air: &Air,
    max_advance_ratio: f64,
    points: usize,
) -> Result<AdvanceTable, RotorError> {
    if !(max_advance_ratio.is_finite() && max_advance_ratio > 0.0) {
        return Err(RotorError::Parameter {
            name: "the largest advance ratio",
            value: max_advance_ratio,
        });
    }
    if !(2..=MAX_TABLE_POINTS).contains(&points) {
        return Err(RotorError::TableLength { points });
    }
    let diameter_m = 2.0 * propeller.blade().radius_m();
    let revolutions_per_s = speed_rad_s / (2.0 * PI);
    let mut table = [AdvancePoint::default(); MAX_TABLE_POINTS];
    let last = count(points - 1);
    for (index, slot) in table.iter_mut().take(points).enumerate() {
        let advance_ratio = max_advance_ratio * count(index) / last;
        let axial_m_s = advance_ratio * revolutions_per_s * diameter_m;
        let performance = propeller.solve(speed_rad_s, axial_m_s, air)?;
        *slot = AdvancePoint {
            advance_ratio,
            thrust_coefficient: performance.thrust_coefficient,
            power_coefficient: performance.power_coefficient,
        };
    }
    AdvanceTable::new(table.get(..points).unwrap_or(&[]), diameter_m)
}
