//! Control allocation for multirotors ([#25](https://github.com/MatthewK84/MJKPhysics/issues/25)),
//! Eqs. (ALLOC-1) to (ALLOC-6): a requested wrench (collective thrust and three moments about the
//! center of mass) becomes one thrust per rotor.
//!
//! - [`Effectiveness`] holds the 4×n matrix from each rotor's hub, thrust axis, spin and
//!   torque-to-thrust ratio, Eq. (ALLOC-1), and its pseudo-inverse, Eq. (ALLOC-2).
//! - [`Effectiveness::allocate`] gives the pseudo-inverse's thrusts when they fit between zero
//!   and each rotor's maximum. When they do not, it keeps as much roll and pitch as fits, then as
//!   much yaw, then the collective thrust nearest the request, Eqs. (ALLOC-4) to (ALLOC-6): the
//!   priority order of airmode. Every step is closed form, with no iteration.
//!
//! The book's *Control allocation* page gives the equations and the tests.

use std::fmt;

use mjk_math::{Body, Vec3};

/// The most rotors an allocation handles.
pub const MAX_ROTORS: usize = 8;

/// The wrench's components: collective thrust, then roll, pitch and yaw moments.
pub const AXES: usize = 4;

/// The smallest pivot of `B·Bᵀ`, relative to its largest diagonal entry, for a layout to count
/// as controlling all four axes.
pub const RANK_TOLERANCE: f64 = 1e-9;

/// The sense of a rotor's spin about its thrust axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Turning {
    /// Counterclockwise seen from the thrust side: its reaction turns the body clockwise.
    CounterClockwise,
    /// Clockwise seen from the thrust side.
    Clockwise,
}

impl Turning {
    /// The sign of the reaction torque along the thrust axis: −1 counterclockwise, +1 clockwise.
    #[must_use]
    pub const fn reaction_sign(self) -> f64 {
        match self {
            Self::CounterClockwise => -1.0,
            Self::Clockwise => 1.0,
        }
    }
}

/// One rotor as the allocation sees it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotorGeometry {
    /// The hub, from the center of mass, body axes, m.
    pub hub_b: Vec3<Body>,
    /// The unit direction of thrust, body axes.
    pub axis_b: Vec3<Body>,
    /// Its spin.
    pub turning: Turning,
    /// Torque over thrust, `k_Q/k_T`, m.
    pub torque_ratio_m: f64,
}

/// A force and moment to produce.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wrench {
    /// Collective thrust along body `−z`, N.
    pub thrust_n: f64,
    /// Moment about the center of mass, body axes, N·m.
    pub moment_b: Vec3<Body>,
}

impl Wrench {
    /// The components in the order of the matrix's rows.
    #[must_use]
    pub const fn to_array(self) -> [f64; AXES] {
        [
            self.thrust_n,
            self.moment_b.x,
            self.moment_b.y,
            self.moment_b.z,
        ]
    }

    /// The wrench with components `values` in the order of the matrix's rows.
    #[must_use]
    pub const fn from_array([thrust_n, x, y, z]: [f64; AXES]) -> Self {
        Self {
            thrust_n,
            moment_b: Vec3::new(x, y, z),
        }
    }
}

/// Why an allocation could not be set up or run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AllocationError {
    /// Not 1 to [`MAX_ROTORS`] rotors.
    RotorCount {
        /// How many there were.
        rotors: usize,
    },
    /// A rotor's hub, axis or torque ratio is not finite.
    Geometry {
        /// The rotor, counted from 0.
        index: usize,
    },
    /// The layout cannot produce every component of the wrench independently.
    Rank,
    /// More collective thrust would lower this rotor's thrust, so the collective cannot be
    /// shifted within its limits.
    Collective {
        /// The rotor, counted from 0.
        index: usize,
    },
    /// Not one maximum thrust per rotor.
    Limits {
        /// The rotors.
        expected: usize,
        /// The limits given.
        found: usize,
    },
    /// A maximum thrust is negative or not finite.
    Limit {
        /// The rotor, counted from 0.
        index: usize,
    },
    /// A component of the requested wrench is not finite.
    Request,
}

impl fmt::Display for AllocationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::RotorCount { rotors } => {
                write!(
                    f,
                    "an allocation has 1 to {MAX_ROTORS} rotors; found {rotors}"
                )
            }
            Self::Geometry { index } => {
                write!(f, "rotor {index} needs a finite hub, axis and torque ratio")
            }
            Self::Rank => write!(
                f,
                "the rotors cannot produce thrust, roll, pitch and yaw independently"
            ),
            Self::Collective { index } => {
                write!(
                    f,
                    "more collective thrust would not raise rotor {index}'s thrust"
                )
            }
            Self::Limits { expected, found } => {
                write!(f, "expected {expected} maximum thrusts; found {found}")
            }
            Self::Limit { index } => write!(
                f,
                "rotor {index}'s maximum thrust must be finite and not negative"
            ),
            Self::Request => write!(f, "the requested wrench must be finite"),
        }
    }
}

impl std::error::Error for AllocationError {}

/// One thrust per rotor; entries past the last rotor are zero.
pub type Thrusts = [f64; MAX_ROTORS];

/// The result of one allocation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Allocation {
    /// Each rotor's thrust, N, within its limits.
    pub thrust_n: Thrusts,
    /// The wrench these thrusts produce.
    pub achieved: Wrench,
    /// The fraction of the requested roll and pitch moment kept, 0 to 1.
    pub roll_pitch_scale: f64,
    /// The fraction of the requested yaw moment kept, 0 to 1.
    pub yaw_scale: f64,
    /// True if the request did not fit and was reduced.
    pub saturated: bool,
}

/// A rotor layout's effectiveness matrix and its pseudo-inverse.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Effectiveness {
    rotors: usize,
    matrix: [[f64; MAX_ROTORS]; AXES],
    inverse: [[f64; AXES]; MAX_ROTORS],
}

/// Column `index` of the effectiveness matrix: thrust along `−z` and moment per newton of the
/// rotor's thrust, Eq. (ALLOC-1).
fn column(rotor: &RotorGeometry) -> [f64; AXES] {
    let axis = rotor.axis_b;
    let reaction = rotor.turning.reaction_sign() * rotor.torque_ratio_m;
    let moment = rotor.hub_b.cross(axis) + axis * reaction;
    [-axis.z, moment.x, moment.y, moment.z]
}

/// The inverse of the symmetric 4×4 matrix `a` by Gauss–Jordan elimination with partial
/// pivoting, or `None` if a pivot is below [`RANK_TOLERANCE`] of the largest diagonal entry.
fn invert(a: [[f64; AXES]; AXES]) -> Option<[[f64; AXES]; AXES]> {
    let scale = (0..AXES)
        .zip(a)
        .map(|(row, values)| values.get(row).copied().unwrap_or(0.0).abs())
        .fold(0.0, f64::max);
    let mut left = a;
    let mut right = [[0.0; AXES]; AXES];
    for (row, values) in right.iter_mut().enumerate() {
        if let Some(diagonal) = values.get_mut(row) {
            *diagonal = 1.0;
        }
    }
    for pivot in 0..AXES {
        let best = (pivot..AXES)
            .max_by(|&i, &j| {
                entry(&left, i, pivot)
                    .abs()
                    .total_cmp(&entry(&left, j, pivot).abs())
            })
            .unwrap_or(pivot);
        left.swap(pivot, best);
        right.swap(pivot, best);
        let value = entry(&left, pivot, pivot);
        if value.is_nan() || value.abs() <= RANK_TOLERANCE * scale {
            return None;
        }
        eliminate(&mut left, &mut right, pivot, value);
    }
    Some(right)
}

/// `m[row][col]`, or NaN outside the matrix.
fn entry(m: &[[f64; AXES]; AXES], row: usize, col: usize) -> f64 {
    m.get(row)
        .and_then(|values| values.get(col))
        .copied()
        .unwrap_or(f64::NAN)
}

/// Divides row `pivot` of both matrices by `value` and clears column `pivot` from the others.
fn eliminate(
    left: &mut [[f64; AXES]; AXES],
    right: &mut [[f64; AXES]; AXES],
    pivot: usize,
    value: f64,
) {
    let (Some(&lead), Some(&lead_right)) = (left.get(pivot), right.get(pivot)) else {
        return;
    };
    let lead = lead.map(|x| x / value);
    let lead_right = lead_right.map(|x| x / value);
    for (row, (l, r)) in left.iter_mut().zip(right.iter_mut()).enumerate() {
        if row == pivot {
            *l = lead;
            *r = lead_right;
            continue;
        }
        let factor = l.get(pivot).copied().unwrap_or(0.0);
        for (x, y) in l.iter_mut().zip(lead) {
            *x -= factor * y;
        }
        for (x, y) in r.iter_mut().zip(lead_right) {
            *x -= factor * y;
        }
    }
}

impl Effectiveness {
    /// The effectiveness of `rotors`, Eqs. (ALLOC-1) and (ALLOC-2).
    ///
    /// # Errors
    ///
    /// An [`AllocationError`] for no rotors or more than [`MAX_ROTORS`], a rotor that is not
    /// finite, a layout that cannot produce the four components independently, or one in which
    /// more collective thrust would lower some rotor's thrust.
    pub fn new(rotors: &[RotorGeometry]) -> Result<Self, AllocationError> {
        if !(1..=MAX_ROTORS).contains(&rotors.len()) {
            return Err(AllocationError::RotorCount {
                rotors: rotors.len(),
            });
        }
        let mut matrix = [[0.0; MAX_ROTORS]; AXES];
        for (index, rotor) in rotors.iter().enumerate() {
            let finite = rotor.hub_b.is_finite()
                && rotor.axis_b.is_finite()
                && rotor.torque_ratio_m.is_finite();
            if !finite {
                return Err(AllocationError::Geometry { index });
            }
            set_column(&mut matrix, index, column(rotor));
        }
        let gram = gram(&matrix);
        let gram_inverse = invert(gram).ok_or(AllocationError::Rank)?;
        let inverse = pseudo_inverse(&matrix, &gram_inverse);
        let effectiveness = Self {
            rotors: rotors.len(),
            matrix,
            inverse,
        };
        let collective = effectiveness.direction(0);
        let falling = collective
            .iter()
            .take(effectiveness.rotors)
            .position(|share| share.is_nan() || *share <= 0.0);
        if let Some(index) = falling {
            return Err(AllocationError::Collective { index });
        }
        Ok(effectiveness)
    }

    /// The number of rotors.
    #[must_use]
    pub const fn rotors(&self) -> usize {
        self.rotors
    }

    /// The effectiveness matrix: row `i`, column `j` is component `i` of the wrench per newton
    /// of rotor `j`'s thrust.
    #[must_use]
    pub const fn matrix(&self) -> [[f64; MAX_ROTORS]; AXES] {
        self.matrix
    }

    /// The pseudo-inverse: row `j`, column `i` is rotor `j`'s thrust per unit of component `i`.
    #[must_use]
    pub const fn inverse(&self) -> [[f64; AXES]; MAX_ROTORS] {
        self.inverse
    }

    /// The wrench that the thrusts `thrust_n` produce, `B·T`.
    #[must_use]
    pub fn wrench(&self, thrust_n: &Thrusts) -> Wrench {
        let rows = self.matrix.map(|row| {
            row.iter()
                .zip(thrust_n)
                .map(|(effect, thrust)| effect * thrust)
                .sum()
        });
        Wrench::from_array(rows)
    }

    /// The thrusts that produce one unit of component `axis` and nothing else: column `axis` of
    /// the pseudo-inverse.
    fn direction(&self, axis: usize) -> Thrusts {
        self.inverse
            .map(|row| row.get(axis).copied().unwrap_or(f64::NAN))
    }

    /// The pseudo-inverse's thrusts for `request`, Eq. (ALLOC-3).
    #[must_use]
    pub fn unconstrained(&self, request: Wrench) -> Thrusts {
        let values = request.to_array();
        self.inverse.map(|row| {
            row.iter()
                .zip(values)
                .map(|(share, value)| share * value)
                .sum()
        })
    }

    /// The thrusts for `request` with rotor `j` between zero and `max_thrust_n[j]`: exactly the
    /// request when it fits, otherwise roll and pitch first, then yaw, then the collective,
    /// Eqs. (ALLOC-3) to (ALLOC-6).
    ///
    /// # Errors
    ///
    /// An [`AllocationError`] for a request that is not finite, or limits that are not one per
    /// rotor, finite and not negative.
    pub fn allocate(
        &self,
        request: Wrench,
        max_thrust_n: &[f64],
    ) -> Result<Allocation, AllocationError> {
        let limits = self.limits(max_thrust_n)?;
        if !request.to_array().iter().all(|value| value.is_finite()) {
            return Err(AllocationError::Request);
        }
        let collective = self.direction(0);
        let bounds = Bounds {
            collective,
            limits,
            rotors: self.rotors,
        };
        let roll_pitch = self.unconstrained(Wrench {
            thrust_n: 0.0,
            moment_b: Vec3::new(request.moment_b.x, request.moment_b.y, 0.0),
        });
        let yaw = self.unconstrained(Wrench {
            thrust_n: 0.0,
            moment_b: Vec3::new(0.0, 0.0, request.moment_b.z),
        });
        let roll_pitch_scale = bounds.largest_scale(&[0.0; MAX_ROTORS], &roll_pitch);
        let kept = scaled(&[0.0; MAX_ROTORS], &roll_pitch, roll_pitch_scale);
        let yaw_scale = bounds.largest_scale(&kept, &yaw);
        let moments = scaled(&kept, &yaw, yaw_scale);
        let (low, high) = bounds.interval(&moments);
        let thrust = request.thrust_n.clamp(low, high.max(low));
        let mut thrust_n = scaled(&moments, &collective, thrust);
        for (value, limit) in thrust_n.iter_mut().zip(limits) {
            *value = value.clamp(0.0, limit);
        }
        let saturated = roll_pitch_scale < 1.0
            || yaw_scale < 1.0
            || thrust.to_bits() != request.thrust_n.to_bits();
        Ok(Allocation {
            thrust_n,
            achieved: self.wrench(&thrust_n),
            roll_pitch_scale,
            yaw_scale,
            saturated,
        })
    }

    /// `max_thrust_n` as one limit per rotor, zero past the last.
    fn limits(&self, max_thrust_n: &[f64]) -> Result<Thrusts, AllocationError> {
        if max_thrust_n.len() != self.rotors {
            return Err(AllocationError::Limits {
                expected: self.rotors,
                found: max_thrust_n.len(),
            });
        }
        let mut limits = [0.0; MAX_ROTORS];
        for (index, (slot, &limit)) in limits.iter_mut().zip(max_thrust_n).enumerate() {
            if !(limit.is_finite() && limit >= 0.0) {
                return Err(AllocationError::Limit { index });
            }
            *slot = limit;
        }
        Ok(limits)
    }
}

/// Puts `values` in column `index` of `matrix`.
fn set_column(matrix: &mut [[f64; MAX_ROTORS]; AXES], index: usize, values: [f64; AXES]) {
    for (row, value) in matrix.iter_mut().zip(values) {
        if let Some(slot) = row.get_mut(index) {
            *slot = value;
        }
    }
}

/// `B·Bᵀ`.
fn gram(matrix: &[[f64; MAX_ROTORS]; AXES]) -> [[f64; AXES]; AXES] {
    matrix.map(|a| matrix.map(|b| a.iter().zip(b).map(|(x, y)| x * y).sum()))
}

/// `Bᵀ·(B·Bᵀ)⁻¹`, Eq. (ALLOC-2).
fn pseudo_inverse(
    matrix: &[[f64; MAX_ROTORS]; AXES],
    gram_inverse: &[[f64; AXES]; AXES],
) -> [[f64; AXES]; MAX_ROTORS] {
    let mut inverse = [[0.0; AXES]; MAX_ROTORS];
    for (rotor, out) in inverse.iter_mut().enumerate() {
        let effects = matrix.map(|row| row.get(rotor).copied().unwrap_or(0.0));
        for (slot, column) in out.iter_mut().zip(0..AXES) {
            *slot = effects
                .iter()
                .zip(gram_inverse)
                .map(|(effect, row)| effect * row.get(column).copied().unwrap_or(0.0))
                .sum();
        }
    }
    inverse
}

/// `base + scale·direction`.
fn scaled(base: &Thrusts, direction: &Thrusts, scale: f64) -> Thrusts {
    let mut out = *base;
    for (value, step) in out.iter_mut().zip(direction) {
        *value += scale * step;
    }
    out
}

/// The rotors' limits and the thrusts of one newton of collective.
struct Bounds {
    collective: Thrusts,
    limits: Thrusts,
    rotors: usize,
}

impl Bounds {
    /// The collective thrusts `c` for which `thrusts + c·collective` is within the limits,
    /// as `(low, high)`; empty when `low > high`, Eq. (ALLOC-4).
    fn interval(&self, thrusts: &Thrusts) -> (f64, f64) {
        let mut low = f64::NEG_INFINITY;
        let mut high = f64::INFINITY;
        let rows = thrusts.iter().zip(&self.collective).zip(&self.limits);
        for ((thrust, share), limit) in rows.take(self.rotors) {
            low = low.max(-thrust / share);
            high = high.min((limit - thrust) / share);
        }
        (low, high)
    }

    /// The largest `k` from 0 to 1 for which some collective puts `base + k·direction` within
    /// the limits, given that one puts `base` there, Eq. (ALLOC-5): for every pair of rotors
    /// `i`, `j`, `k·(dᵢ/cᵢ − dⱼ/cⱼ) ≤ (Mᵢ − bᵢ)/cᵢ + bⱼ/cⱼ`.
    fn largest_scale(&self, base: &Thrusts, direction: &Thrusts) -> f64 {
        let rows = self.normalized(base, direction);
        let used = rows.get(..self.rotors).unwrap_or(&[]);
        let scale = used
            .iter()
            .map(|row| pair_limit(*row, used))
            .fold(1.0, f64::min);
        scale.max(0.0)
    }

    /// Each rotor's base thrust, direction and limit over its collective share: `(bᵢ/cᵢ,
    /// dᵢ/cᵢ, Mᵢ/cᵢ)`.
    fn normalized(&self, base: &Thrusts, direction: &Thrusts) -> [(f64, f64, f64); MAX_ROTORS] {
        let mut rows = [(0.0, 0.0, 0.0); MAX_ROTORS];
        let columns = base
            .iter()
            .zip(direction)
            .zip(&self.collective)
            .zip(&self.limits);
        for (row, (((b, d), c), m)) in rows.iter_mut().zip(columns) {
            *row = (b / c, d / c, m / c);
        }
        rows
    }
}

/// The largest scale that rotor `(bᵢ, dᵢ, mᵢ)` allows against every rotor `j` whose direction
/// is smaller: `(mᵢ − bᵢ + bⱼ)/(dᵢ − dⱼ)`, or infinity if none is.
fn pair_limit((bi, di, mi): (f64, f64, f64), rows: &[(f64, f64, f64)]) -> f64 {
    rows.iter()
        .filter(|(_, dj, _)| di - dj > 0.0)
        .map(|(bj, dj, _)| (mi - bi + bj) / (di - dj))
        .fold(f64::INFINITY, f64::min)
}
