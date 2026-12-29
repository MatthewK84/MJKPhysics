//! The battery ([#20](https://github.com/MatthewK84/MJKPhysics/issues/20)): a Thevenin equivalent
//! per cell, Eqs. (BAT-1) to (BAT-5), times the number of cells in series.
//!
//! Each cell is an open-circuit voltage that depends on its state of charge, read from a table,
//! in series with a resistance `R₀` and one parallel RC pair (Chen and Rincón-Mora, 2006). The
//! state of charge comes from counting the charge drawn. The cells of a pack are identical and
//! carry the same current, so the pack is one cell scaled by the count. Temperature is not
//! modeled.
//!
//! The model has three tiers, chosen by the parameters given: an ideal source (`R₀ = 0`, no RC
//! pair), a resistive source (`R₀` only), and the full Thevenin model (`R₀` and an RC pair).

use std::fmt;
use std::ops::{Add, Mul};

use mjk_dynamics::{Coordinates, LieSystem, System};
use mjk_math::{StateHash, StateHasher};

/// The most points an open-circuit voltage table holds. Fixed, so a pack is `Copy` and stepping
/// it never allocates.
pub const MAX_OCV_POINTS: usize = 32;

/// Why a battery's parameters are not usable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BatteryError {
    /// A number out of its range.
    Parameter {
        /// The parameter.
        name: &'static str,
        /// Its value.
        value: f64,
        /// True if zero is allowed.
        zero_allowed: bool,
    },
    /// The open-circuit voltage table has too few or too many points.
    TableLength {
        /// The number of points given.
        points: usize,
    },
    /// A state of charge in the table is outside 0 to 1, or not above the one before it.
    TableOrder {
        /// The point, counted from 0.
        index: usize,
        /// Its state of charge.
        soc: f64,
    },
    /// A pack has no cells.
    Cells,
}

impl std::error::Error for BatteryError {}

impl fmt::Display for BatteryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Parameter {
                name,
                value,
                zero_allowed,
            } => {
                let rule = if *zero_allowed {
                    "finite and not negative"
                } else {
                    "positive and finite"
                };
                write!(f, "{name} must be {rule}; found {value}")
            }
            Self::TableLength { points } => write!(
                f,
                "an open-circuit voltage table needs 2 to {MAX_OCV_POINTS} points; found {points}"
            ),
            Self::TableOrder { index, soc } => write!(
                f,
                "the states of charge of an open-circuit voltage table rise strictly from 0 to \
                 1; point {index} has {soc}"
            ),
            Self::Cells => f.write_str("a pack needs at least one cell"),
        }
    }
}

fn check(name: &'static str, value: f64, zero_allowed: bool) -> Result<f64, BatteryError> {
    let usable = value.is_finite() && (value > 0.0 || (zero_allowed && value >= 0.0));
    if usable {
        return Ok(value);
    }
    Err(BatteryError::Parameter {
        name,
        value,
        zero_allowed,
    })
}

/// A cell's open-circuit voltage against its state of charge, Eq. (BAT-5): linear between the
/// points, and along the end segments beyond them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OcvTable {
    soc: [f64; MAX_OCV_POINTS],
    voltage_v: [f64; MAX_OCV_POINTS],
    len: usize,
}

impl OcvTable {
    /// A table through `points`, each a state of charge from 0 to 1 and a voltage, V.
    ///
    /// # Errors
    ///
    /// A [`BatteryError`] for fewer than 2 or more than [`MAX_OCV_POINTS`] points, states of
    /// charge outside 0 to 1 or not strictly rising, or a voltage that is not positive and finite.
    pub fn new(points: &[(f64, f64)]) -> Result<Self, BatteryError> {
        if !(2..=MAX_OCV_POINTS).contains(&points.len()) {
            return Err(BatteryError::TableLength {
                points: points.len(),
            });
        }
        let mut table = Self {
            soc: [0.0; MAX_OCV_POINTS],
            voltage_v: [0.0; MAX_OCV_POINTS],
            len: points.len(),
        };
        let mut previous = f64::NEG_INFINITY;
        let slots = table.soc.iter_mut().zip(table.voltage_v.iter_mut());
        for (index, ((soc, voltage), slot)) in points.iter().copied().zip(slots).enumerate() {
            if !((0.0..=1.0).contains(&soc) && soc > previous) {
                return Err(BatteryError::TableOrder { index, soc });
            }
            *slot.0 = soc;
            *slot.1 = check("an open-circuit voltage", voltage, false)?;
            previous = soc;
        }
        Ok(table)
    }

    /// The points, as given.
    pub fn points(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.soc
            .iter()
            .copied()
            .zip(self.voltage_v.iter().copied())
            .take(self.len)
    }

    /// True if `soc` is within the table's first and last points, where it is valid.
    #[must_use]
    pub fn contains(&self, soc: f64) -> bool {
        let first = self.soc.first().copied().unwrap_or(f64::NAN);
        let last = self
            .soc
            .get(self.len.saturating_sub(1))
            .copied()
            .unwrap_or(f64::NAN);
        (first..=last).contains(&soc)
    }

    /// The open-circuit voltage at `soc`, V, Eq. (BAT-5). Beyond the table it continues along
    /// the end segment rather than holding the end value; [`OcvTable::contains`] says when.
    #[must_use]
    pub fn voltage_v(&self, soc: f64) -> f64 {
        // The segment [k, k+1] that holds `soc`, or the end segment beyond the table.
        let last_segment = self.len.saturating_sub(2);
        let segment = self
            .soc
            .iter()
            .take(self.len)
            .skip(1)
            .position(|upper| soc < *upper)
            .unwrap_or(last_segment)
            .min(last_segment);
        let at = |index: usize| {
            let soc_k = self.soc.get(index).copied().unwrap_or(f64::NAN);
            let voltage_k = self.voltage_v.get(index).copied().unwrap_or(f64::NAN);
            (soc_k, voltage_k)
        };
        let (s0, v0) = at(segment);
        let (s1, v1) = at(segment + 1);
        v0 + (v1 - v0) * (soc - s0) / (s1 - s0)
    }
}

/// A cell's RC pair: the polarization that builds up under load and relaxes at rest.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcPair {
    resistance_ohm: f64,
    capacitance_f: f64,
}

impl RcPair {
    /// A pair of resistance `resistance_ohm` and capacitance `capacitance_f`.
    ///
    /// # Errors
    ///
    /// A [`BatteryError`] if either is not positive and finite.
    pub fn new(resistance_ohm: f64, capacitance_f: f64) -> Result<Self, BatteryError> {
        Ok(Self {
            resistance_ohm: check("the RC resistance", resistance_ohm, false)?,
            capacitance_f: check("the RC capacitance", capacitance_f, false)?,
        })
    }

    /// Resistance, Ω.
    #[must_use]
    pub const fn resistance_ohm(&self) -> f64 {
        self.resistance_ohm
    }

    /// Capacitance, F.
    #[must_use]
    pub const fn capacitance_f(&self) -> f64 {
        self.capacitance_f
    }

    /// The time constant `R₁·C₁`, s.
    #[must_use]
    pub fn time_constant_s(&self) -> f64 {
        self.resistance_ohm * self.capacitance_f
    }
}

/// One cell.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cell {
    ocv: OcvTable,
    capacity_a_s: f64,
    resistance_ohm: f64,
    rc: Option<RcPair>,
    cutoff_v: Option<f64>,
}

impl Cell {
    /// A cell with open-circuit voltage `ocv`, capacity `capacity_a_s` and series resistance
    /// `resistance_ohm` (zero for the ideal tier), with no RC pair and no cutoff.
    ///
    /// # Errors
    ///
    /// A [`BatteryError`] if the capacity is not positive and finite, or the resistance is
    /// negative or not finite.
    pub fn new(
        ocv: OcvTable,
        capacity_a_s: f64,
        resistance_ohm: f64,
    ) -> Result<Self, BatteryError> {
        Ok(Self {
            ocv,
            capacity_a_s: check("the capacity", capacity_a_s, false)?,
            resistance_ohm: check("the cell resistance", resistance_ohm, true)?,
            rc: None,
            cutoff_v: None,
        })
    }

    /// The same cell with an RC pair: the full Thevenin tier.
    #[must_use]
    pub const fn with_rc(mut self, rc: RcPair) -> Self {
        self.rc = Some(rc);
        self
    }

    /// The same cell with a low-voltage cutoff at `cutoff_v` per cell.
    ///
    /// # Errors
    ///
    /// A [`BatteryError`] if the cutoff is not positive and finite.
    pub fn with_cutoff(mut self, cutoff_v: f64) -> Result<Self, BatteryError> {
        self.cutoff_v = Some(check("the cutoff voltage", cutoff_v, false)?);
        Ok(self)
    }

    /// The open-circuit voltage table.
    #[must_use]
    pub const fn ocv(&self) -> &OcvTable {
        &self.ocv
    }

    /// Capacity, A·s.
    #[must_use]
    pub const fn capacity_a_s(&self) -> f64 {
        self.capacity_a_s
    }

    /// Series resistance `R₀`, Ω.
    #[must_use]
    pub const fn resistance_ohm(&self) -> f64 {
        self.resistance_ohm
    }

    /// The RC pair, if the cell has one.
    #[must_use]
    pub const fn rc(&self) -> Option<RcPair> {
        self.rc
    }

    /// The low-voltage cutoff per cell, V, if there is one.
    #[must_use]
    pub const fn cutoff_v(&self) -> Option<f64> {
        self.cutoff_v
    }
}

/// A battery's state: the charge drawn from each cell, and the voltage across each cell's RC
/// pair. The same type holds its rate of change.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BatteryState {
    /// Charge drawn since full, A·s; negative if charged beyond full.
    pub charge_drawn_a_s: f64,
    /// Voltage across the RC pair of one cell, V.
    pub rc_voltage_v: f64,
}

impl Add for BatteryState {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            charge_drawn_a_s: self.charge_drawn_a_s + rhs.charge_drawn_a_s,
            rc_voltage_v: self.rc_voltage_v + rhs.rc_voltage_v,
        }
    }
}

impl Mul<f64> for BatteryState {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self {
            charge_drawn_a_s: self.charge_drawn_a_s * rhs,
            rc_voltage_v: self.rc_voltage_v * rhs,
        }
    }
}

impl Coordinates for BatteryState {
    fn positions(self) -> Self {
        Self::default()
    }

    fn velocities(self) -> Self {
        self
    }

    /// Nothing to restore. A state of charge outside the table is flagged by
    /// [`Pack::within_table`], never clamped.
    fn project(self) -> Self {
        self
    }
}

impl StateHash for BatteryState {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.charge_drawn_a_s.hash_state(hasher);
        self.rc_voltage_v.hash_state(hasher);
    }
}

/// Identical cells in series.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pack {
    cell: Cell,
    cells: u32,
    /// How many of them have shorted.
    failed: u32,
}

impl Pack {
    /// `cells` of `cell` in series.
    ///
    /// # Errors
    ///
    /// [`BatteryError::Cells`] for no cells.
    pub const fn new(cell: Cell, cells: u32) -> Result<Self, BatteryError> {
        if cells == 0 {
            return Err(BatteryError::Cells);
        }
        Ok(Self {
            cell,
            cells,
            failed: 0,
        })
    }

    /// A supply of fixed voltage `voltage_v`: a cell without resistance whose voltage does not
    /// depend on its charge, and with charge without end.
    ///
    /// # Errors
    ///
    /// A [`BatteryError`] if the voltage is not positive and finite.
    pub fn fixed(voltage_v: f64) -> Result<Self, BatteryError> {
        let ocv = OcvTable::new(&[(0.0, voltage_v), (1.0, voltage_v)])?;
        Self::new(Cell::new(ocv, f64::MAX, 0.0)?, 1)
    }

    /// The cell.
    #[must_use]
    pub const fn cell(&self) -> &Cell {
        &self.cell
    }

    /// Shorts `failed` more cells, Eq. (FLT-3): they no longer add to the voltage or the resistance.
    /// Once every cell has failed there are none left to.
    pub const fn fail_cells(&mut self, failed: u32) {
        self.failed = self.failed.saturating_add(failed);
    }

    /// Cells in series, those that have failed included.
    #[must_use]
    pub const fn cells(&self) -> u32 {
        self.cells
    }

    /// The cells that still work.
    fn count(&self) -> f64 {
        f64::from(self.cells.saturating_sub(self.failed))
    }

    /// The state of charge, from 0 (empty) to 1 (full), Eq. (BAT-1).
    #[must_use]
    pub fn state_of_charge(&self, state: &BatteryState) -> f64 {
        1.0 - state.charge_drawn_a_s / self.cell.capacity_a_s
    }

    /// True while the state of charge is within the open-circuit voltage table, the model's
    /// validity range.
    #[must_use]
    pub fn within_table(&self, state: &BatteryState) -> bool {
        self.cell.ocv.contains(self.state_of_charge(state))
    }

    /// The pack's voltage behind its series resistance, `n·(OCV − v₁)`, V.
    #[must_use]
    pub fn source_v(&self, state: &BatteryState) -> f64 {
        let ocv = self.cell.ocv.voltage_v(self.state_of_charge(state));
        self.count() * (ocv - state.rc_voltage_v)
    }

    /// The pack's series resistance, `n·R₀`, Ω.
    #[must_use]
    pub fn resistance_ohm(&self) -> f64 {
        self.count() * self.cell.resistance_ohm
    }

    /// The pack's terminal voltage while it delivers `current_a`, Eq. (BAT-4).
    #[must_use]
    pub fn terminal_v(&self, state: &BatteryState, current_a: f64) -> f64 {
        self.source_v(state) - self.resistance_ohm() * current_a
    }

    /// The rate of change of the state while the pack delivers `current_a`, Eqs. (BAT-2) and
    /// (BAT-3). Without an RC pair its voltage stays as it is.
    #[must_use]
    pub fn rate(&self, state: &BatteryState, current_a: f64) -> BatteryState {
        let rc_rate = self.cell.rc.map_or(0.0, |rc| {
            current_a / rc.capacitance_f - state.rc_voltage_v / rc.time_constant_s()
        });
        BatteryState {
            charge_drawn_a_s: current_a,
            rc_voltage_v: rc_rate,
        }
    }
}

/// A pack delivering a constant current: the system the battery's validation steps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConstantCurrent {
    /// The pack.
    pub pack: Pack,
    /// The current it delivers, A; negative while charging.
    pub current_a: f64,
}

impl System for ConstantCurrent {
    type Coordinates = BatteryState;

    fn rate(&self, _: f64, y: &BatteryState) -> BatteryState {
        self.pack.rate(y, self.current_a)
    }
}

impl LieSystem for ConstantCurrent {
    type Tangent = BatteryState;

    fn retract(&self, base: &BatteryState, u: &BatteryState) -> BatteryState {
        *base + *u
    }

    fn tangent_rate(&self, time_s: f64, base: &BatteryState, u: &BatteryState) -> BatteryState {
        self.rate(time_s, &self.retract(base, u))
    }
}
