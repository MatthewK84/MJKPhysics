//! The natural motions of a fixed-wing aircraft
//! ([#48](https://github.com/MatthewK84/MJKPhysics/issues/48)), Eqs. (LIN-4) to (LIN-6): the
//! eigenvalues of its linear model, named, with their frequency, damping and time to half or
//! double amplitude, as a table and as points of a root locus.

use core::f64::consts::{LN_2, TAU};
use core::fmt::Write;

use mjk_core::EngineError;
use mjk_math::{Complex, eigenvalues};

use super::linear::{Linear, LinearModel, StateName, linearize};
use super::trim::{TrimTarget, trim};
use crate::flight::fixed_wing::FixedWingPlant;

/// The classical motions of an airplane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModeName {
    /// A quick pitching at nearly constant speed.
    ShortPeriod,
    /// A slow exchange of speed for height.
    Phugoid,
    /// The propeller settling at its speed.
    Propeller,
    /// Yawing and rolling together.
    DutchRoll,
    /// Roll rate dying out.
    Roll,
    /// A slow drift into or out of a turn.
    Spiral,
    /// A motion that is none of these, such as a phugoid split into two exponentials.
    Other,
}

impl ModeName {
    /// Its name in a table.
    #[must_use]
    pub const fn text(self) -> &'static str {
        match self {
            Self::ShortPeriod => "short period",
            Self::Phugoid => "phugoid",
            Self::Propeller => "propeller",
            Self::DutchRoll => "Dutch roll",
            Self::Roll => "roll",
            Self::Spiral => "spiral",
            Self::Other => "other",
        }
    }
}

/// One natural motion: a real eigenvalue, or a conjugate pair by the one above the axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mode {
    /// Which it is.
    pub name: ModeName,
    /// The eigenvalue, 1/s, with an imaginary part of zero or more.
    pub eigenvalue: Complex,
}

impl Mode {
    /// Natural frequency, rad/s, Eq. (LIN-4).
    #[must_use]
    pub fn frequency_rad_s(&self) -> f64 {
        self.eigenvalue.abs()
    }

    /// Damping ratio, Eq. (LIN-4): 1 or −1 for a real eigenvalue, and 0 for one at zero.
    #[must_use]
    pub fn damping(&self) -> f64 {
        let frequency = self.frequency_rad_s();
        if frequency > 0.0 {
            -self.eigenvalue.re / frequency
        } else {
            0.0
        }
    }

    /// Period of the oscillation, s; none for a real eigenvalue.
    #[must_use]
    pub fn period_s(&self) -> Option<f64> {
        (self.eigenvalue.im > 0.0).then(|| TAU / self.eigenvalue.im)
    }

    /// Time to half the amplitude, s, or, negative, to twice it, Eq. (LIN-5).
    #[must_use]
    pub fn half_time_s(&self) -> f64 {
        -LN_2 / self.eigenvalue.re
    }
}

/// The natural motions of an aircraft in one steady flight.
#[derive(Clone, Debug, PartialEq)]
pub struct Modes {
    /// Those in the plane of symmetry, the quickest first.
    pub longitudinal: Vec<Mode>,
    /// Those out of it, the quickest first.
    pub lateral: Vec<Mode>,
}

/// The eigenvalues of `part`, a pair once, by its value above the axis; the quickest first.
fn values_of(part: &Linear) -> Result<Vec<Complex>, EngineError> {
    let mut all = eigenvalues(&part.a)?;
    all.retain(|value| value.im >= 0.0);
    Ok(all)
}

/// Names `values`: the first pair `quick`, a second `slow`, and the real ones by `reals`, in
/// their order.
fn named(values: &[Complex], pairs: [ModeName; 2], reals: &[ModeName]) -> Vec<Mode> {
    let (mut next_pair, mut next_real) = (pairs.iter(), reals.iter());
    let name = |value: &Complex| {
        let next = if value.im > 0.0 {
            next_pair.next()
        } else {
            next_real.next()
        };
        Mode {
            name: next.copied().unwrap_or(ModeName::Other),
            eigenvalue: *value,
        }
    };
    values.iter().map(name).collect()
}

/// The natural motions of `model`, named by the rules of Eq. (LIN-6).
///
/// # Errors
///
/// [`EngineError::Convergence`] if an eigenvalue is not found.
pub fn modes(model: &LinearModel) -> Result<Modes, EngineError> {
    let longitudinal = values_of(&model.longitudinal)?;
    let lateral = values_of(&model.lateral)?;
    let oscillations = |values: &[Complex]| values.iter().filter(|value| value.im > 0.0).count();
    let turns = model.longitudinal.states.contains(&StateName::Propeller);
    let propeller: &[ModeName] = if turns { &[ModeName::Propeller] } else { &[] };
    // With one pair left, it is the phugoid if it is the slowest of all.
    let slowest_is_pair = longitudinal.last().is_some_and(|value| value.im > 0.0);
    let pairs = if oscillations(&longitudinal) == 1 && slowest_is_pair {
        [ModeName::Phugoid, ModeName::Other]
    } else {
        [ModeName::ShortPeriod, ModeName::Phugoid]
    };
    let reals: &[ModeName] = if oscillations(&lateral) == 1 {
        &[ModeName::Roll, ModeName::Spiral]
    } else {
        &[]
    };
    Ok(Modes {
        longitudinal: named(&longitudinal, pairs, propeller),
        lateral: named(&lateral, [ModeName::DutchRoll, ModeName::Other], reals),
    })
}

impl Modes {
    /// Every motion, those in the plane of symmetry first.
    pub fn all(&self) -> impl Iterator<Item = &Mode> {
        self.longitudinal.iter().chain(&self.lateral)
    }

    /// The first motion called `name`.
    #[must_use]
    pub fn find(&self, name: ModeName) -> Option<&Mode> {
        self.all().find(|mode| mode.name == name)
    }

    /// The motions as a Markdown table.
    #[must_use]
    pub fn table(&self) -> String {
        let mut text = String::from(
            "| Mode | Eigenvalue (1/s) | Natural frequency (rad/s) | Damping ratio | Period (s) | \
             To half or double (s) |\n|---|---:|---:|---:|---:|---:|\n",
        );
        for mode in self.all() {
            text.push_str(&table_row(mode));
        }
        text
    }
}

/// One row of the table.
fn table_row(mode: &Mode) -> String {
    let Complex { re, im } = mode.eigenvalue;
    let value = if im > 0.0 {
        format!("{re:.3} ± {im:.3}i")
    } else {
        format!("{re:.3}")
    };
    let period = mode
        .period_s()
        .map_or_else(|| "—".to_owned(), |period| format!("{period:.2}"));
    let time = mode.half_time_s();
    let which = if time.is_sign_negative() {
        "double"
    } else {
        "half"
    };
    let row = format!(
        "| {} | {value} | {:.3} | {:.3} | {period} | {:.2} to {which} |\n",
        mode.name.text(),
        mode.frequency_rad_s(),
        mode.damping(),
        time.abs(),
    );
    row.replace('-', "−")
}

/// The first line of a root locus' file.
pub const LOCUS_HEADER: &str = "airspeed_m_s,mode,real_1_s,imaginary_1_s\n";

/// The motions of `plant` in steady flight at `target`, as lines of a root locus' file.
///
/// # Errors
///
/// The error of the trim, the linear model or its eigenvalues.
pub fn locus_points(plant: &FixedWingPlant, target: TrimTarget) -> Result<String, EngineError> {
    let at = trim(plant, target)?;
    let found = modes(&linearize(plant, &at)?)?;
    let mut lines = String::new();
    for mode in found.all() {
        let Complex { re, im } = mode.eigenvalue;
        let name = mode.name.text();
        // Writing to a string cannot fail.
        let written = writeln!(lines, "{},{name},{re:?},{im:?}", target.airspeed_m_s);
        debug_assert!(written.is_ok(), "a string refused a line");
    }
    Ok(lines)
}
