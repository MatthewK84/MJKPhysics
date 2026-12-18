//! A blade's geometry ([#21](https://github.com/MatthewK84/MJKPhysics/issues/21)): chord and
//! twist against radius, and the annuli the momentum balance is solved on, Eq. (BEMT-1).

use super::RotorError;
use super::airfoil::count;

/// The most stations a blade's geometry holds.
pub const MAX_STATIONS: usize = 64;

/// The most annuli a blade is divided into.
pub const MAX_ANNULI: usize = 64;

/// One station of a blade's geometry, as published.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Station {
    /// Radius over the tip radius, r/R.
    pub radius_ratio: f64,
    /// Chord over the tip radius, c/R.
    pub chord_ratio: f64,
    /// The angle of the chord line to the plane of rotation, rad.
    pub twist_rad: f64,
}

/// Which of Prandtl's losses apply, Eqs. (BEMT-5) and (BEMT-6).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Losses {
    /// Tip loss.
    pub tip: bool,
    /// Root loss, at the first station.
    pub root: bool,
}

/// One annulus: its midpoint radius, width, chord and twist, Eq. (BEMT-1).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Annulus {
    /// Midpoint radius, m.
    pub radius_m: f64,
    /// Width, m.
    pub width_m: f64,
    /// Chord at the midpoint, m.
    pub chord_m: f64,
    /// Twist at the midpoint, rad.
    pub twist_rad: f64,
}

/// A rotor's blades: their number, tip radius and geometry, divided into equal annuli from the
/// first station (the root) to the tip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Blade {
    radius_m: f64,
    blades: u32,
    root_ratio: f64,
    chord_three_quarters_m: f64,
    losses: Losses,
    annuli: [Annulus; MAX_ANNULI],
    len: usize,
}

fn check_station(index: usize, station: &Station, previous: f64) -> Result<(), RotorError> {
    // `previous` starts at 0, so the first radius ratio must also be above 0.
    let usable = station.radius_ratio > previous
        && station.radius_ratio <= 1.0
        && station.chord_ratio.is_finite()
        && station.chord_ratio >= 0.0
        && station.twist_rad.is_finite();
    if usable {
        return Ok(());
    }
    Err(RotorError::Station { index })
}

/// Chord ratio and twist at `ratio`, linear between stations and held beyond the last.
fn interpolate(stations: &[Station], ratio: f64) -> (f64, f64) {
    let last = stations.len().saturating_sub(2);
    let segment = stations
        .iter()
        .skip(1)
        .position(|station| ratio < station.radius_ratio)
        .unwrap_or(last)
        .min(last);
    let (Some(inner), Some(outer)) = (stations.get(segment), stations.get(segment + 1)) else {
        return (f64::NAN, f64::NAN);
    };
    let fraction = (ratio - inner.radius_ratio) / (outer.radius_ratio - inner.radius_ratio);
    let fraction = fraction.clamp(0.0, 1.0);
    (
        inner.chord_ratio + (outer.chord_ratio - inner.chord_ratio) * fraction,
        inner.twist_rad + (outer.twist_rad - inner.twist_rad) * fraction,
    )
}

impl Blade {
    /// `blades` blades of tip radius `radius_m`, with geometry `stations` from root to tip,
    /// divided into `annuli` equal annuli from the first station to the tip, Eq. (BEMT-1).
    ///
    /// # Errors
    ///
    /// A [`RotorError`] for a radius that is not positive and finite, no blades, fewer than 2 or
    /// more than [`MAX_STATIONS`] stations, no annuli or more than [`MAX_ANNULI`], or a station
    /// whose radius ratio is not above the one before and within (0, 1], whose chord is negative
    /// or not finite, or whose twist is not finite.
    pub fn new(
        radius_m: f64,
        blades: u32,
        stations: &[Station],
        annuli: usize,
        losses: Losses,
    ) -> Result<Self, RotorError> {
        if !(radius_m.is_finite() && radius_m > 0.0) {
            return Err(RotorError::Parameter {
                name: "the radius",
                value: radius_m,
            });
        }
        if blades == 0 {
            return Err(RotorError::Parameter {
                name: "the blade count",
                value: 0.0,
            });
        }
        let lengths_ok =
            (2..=MAX_STATIONS).contains(&stations.len()) && (1..=MAX_ANNULI).contains(&annuli);
        if !lengths_ok {
            return Err(RotorError::BladeLength {
                stations: stations.len(),
                annuli,
            });
        }
        let mut previous = 0.0;
        for (index, station) in stations.iter().enumerate() {
            check_station(index, station, previous)?;
            previous = station.radius_ratio;
        }
        let root_ratio = stations
            .first()
            .map_or(f64::NAN, |station| station.radius_ratio);
        Ok(Self {
            radius_m,
            blades,
            root_ratio,
            chord_three_quarters_m: interpolate(stations, 0.75).0 * radius_m,
            losses,
            annuli: divide(stations, radius_m, root_ratio, annuli),
            len: annuli,
        })
    }

    /// Tip radius, m.
    #[must_use]
    pub const fn radius_m(&self) -> f64 {
        self.radius_m
    }

    /// Number of blades.
    #[must_use]
    pub const fn blades(&self) -> u32 {
        self.blades
    }

    /// Root radius over tip radius: the first station.
    #[must_use]
    pub const fn root_ratio(&self) -> f64 {
        self.root_ratio
    }

    /// The chord at three quarters of the tip radius, m: the reference chord of the Lock number,
    /// Eq. (ROTF-9).
    #[must_use]
    pub const fn chord_three_quarters_m(&self) -> f64 {
        self.chord_three_quarters_m
    }

    /// Which losses apply.
    #[must_use]
    pub const fn losses(&self) -> Losses {
        self.losses
    }

    /// The annuli, root to tip.
    pub fn annuli(&self) -> impl Iterator<Item = &Annulus> {
        self.annuli.iter().take(self.len)
    }
}

/// `annuli` equal annuli from `root_ratio` to the tip, with chord and twist at each midpoint,
/// Eq. (BEMT-1).
fn divide(
    stations: &[Station],
    radius_m: f64,
    root_ratio: f64,
    annuli: usize,
) -> [Annulus; MAX_ANNULI] {
    let mut divided = [Annulus::default(); MAX_ANNULI];
    let width_ratio = (1.0 - root_ratio) / count(annuli);
    for (index, slot) in divided.iter_mut().take(annuli).enumerate() {
        let ratio = root_ratio + (count(index) + 0.5) * width_ratio;
        let (chord_ratio, twist_rad) = interpolate(stations, ratio);
        *slot = Annulus {
            radius_m: ratio * radius_m,
            width_m: width_ratio * radius_m,
            chord_m: chord_ratio * radius_m,
            twist_rad,
        };
    }
    divided
}
