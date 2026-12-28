//! Wings as they are drawn ([#52](https://github.com/MatthewK84/MJKPhysics/issues/52)).
//!
//! Each half of a wing is a row of strips, root to tip, and each strip is straight between two
//! sections. A strip ends where a panel or a control surface does, so it has at most one surface,
//! behind a hinge at one share of its chord. A surface turns about its own hinge line by the angle
//! the simulation gives it.

use libm::{cos, sin, tan};
use mjk_math::{Body, Vec3};

use crate::airfoils;
use crate::config::{Airframe, ControlSurface, FixedWing, Side, Wing};

/// Parts of a wing's length closer together than this are one place.
const SAME: f64 = 1e-9;

/// A wing's section at one place, from the center of mass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    /// The leading edge, m.
    pub leading_edge_m: Vec3<Body>,
    /// From the leading edge to the trailing edge, m: the chord line.
    pub aft_m: Vec3<Body>,
    /// As long as the chord, square to it, toward the upper surface, m.
    pub up_m: Vec3<Body>,
}

impl Section {
    /// Where the point `[aft, up]` of the outline is, m.
    #[must_use]
    pub fn point_m(&self, [aft, up]: [f64; 2]) -> Vec3<Body> {
        self.leading_edge_m + self.aft_m * aft + self.up_m * up
    }

    /// The section a `share` of the way to `other`.
    fn toward(&self, other: &Self, share: f64) -> Self {
        let mix = |from: Vec3<Body>, to: Vec3<Body>| from * (1.0 - share) + to * share;
        Self {
            leading_edge_m: mix(self.leading_edge_m, other.leading_edge_m),
            aft_m: mix(self.aft_m, other.aft_m),
            up_m: mix(self.up_m, other.up_m),
        }
    }
}

/// The part of a strip that turns.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flap {
    /// The surface it belongs to, as [`DrawnSurface::index`].
    pub surface: usize,
    /// Where it begins, in chords from the leading edge.
    pub hinge: f64,
}

/// A piece of a wing between two sections.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strip {
    /// The inner and the outer section.
    pub ends: [Section; 2],
    /// The part that turns, if a control surface is there.
    pub flap: Option<Flap>,
}

/// One half of a wing, or the whole of one that is not mirrored.
#[derive(Clone, Debug, PartialEq)]
pub struct DrawnWing {
    /// The outline of its section, in chords, as [`airfoils::outline`].
    pub outline: Vec<[f64; 2]>,
    /// Its strips, root to tip.
    pub strips: Vec<Strip>,
}

/// A control surface's hinge.
#[derive(Clone, Debug, PartialEq)]
pub struct DrawnSurface {
    /// Its place in the airframe file, from 0, which is also its place in a snapshot.
    pub index: usize,
    /// What the file calls it.
    pub name: String,
    /// A point on its hinge line, from the center of mass, m.
    pub hinge_m: Vec3<Body>,
    /// The unit direction of the hinge line about which a positive deflection turns, by the
    /// right-hand rule.
    pub axis: Vec3<Body>,
    /// Its lowest and highest deflection, rad.
    pub limits_rad: [f64; 2],
}

/// A panel between two sections, and where it begins and ends as shares of the wing's length.
struct Stretch {
    from: f64,
    to: f64,
    ends: [Section; 2],
}

impl Stretch {
    /// The section at the share `at` of the wing's length.
    fn at(&self, at: f64) -> Section {
        let [inner, outer] = &self.ends;
        inner.toward(outer, (at - self.from) / (self.to - self.from))
    }
}

/// One half of a wing, before it is cut into strips.
struct Half {
    stretches: Vec<Stretch>,
    outline: Vec<[f64; 2]>,
    /// The surfaces on it, with their places in the file.
    surfaces: Vec<(usize, ControlSurface)>,
}

/// The section with its leading edge at `leading_edge_m`, a `chord_m` and an incidence, on a wing
/// whose upper side is toward `up`.
fn section(
    leading_edge_m: Vec3<Body>,
    chord_m: f64,
    incidence_rad: f64,
    up: Vec3<Body>,
) -> Section {
    let forward = Vec3::new(1.0, 0.0, 0.0);
    let (sin, cos) = (sin(incidence_rad), cos(incidence_rad));
    Section {
        leading_edge_m,
        aft_m: (forward * cos + up * sin) * -chord_m,
        up_m: (up * cos - forward * sin) * chord_m,
    }
}

/// The panels of `wing` on the `right` (1) or the left (−1), from the center of mass at `cg_m`.
fn stretches(wing: &Wing, right: f64, cg_m: Vec3<Body>) -> Vec<Stretch> {
    let length_m: f64 = wing.panels.iter().map(|panel| panel.length_m).sum();
    let root = wing.position_m;
    let mut edge_m = Vec3::new(root.x, right * root.y, root.z) - cg_m;
    let (mut chord_m, mut incidence_rad, mut from) = (wing.root_chord_m, wing.incidence_rad, 0.0);
    let mut found = Vec::with_capacity(wing.panels.len());
    for panel in &wing.panels {
        let (sin, cos) = (sin(panel.dihedral_rad), cos(panel.dihedral_rad));
        let up = Vec3::new(0.0, -right * sin, -cos);
        let out_m = Vec3::new(-tan(panel.sweep_rad), right * cos, -sin) * panel.length_m;
        let inner = section(edge_m, chord_m, incidence_rad, up);
        edge_m += out_m;
        chord_m = panel.tip_chord_m;
        incidence_rad += panel.twist_rad;
        let to = from + panel.length_m / length_m;
        found.push(Stretch {
            from,
            to,
            ends: [inner, section(edge_m, chord_m, incidence_rad, up)],
        });
        from = to;
    }
    found
}

/// The halves of the wing called `key`: the right one first, or the only one.
fn halves(aircraft: &FixedWing, key: &str, wing: &Wing, cg_m: Vec3<Body>) -> Vec<Half> {
    let sides: &[(f64, Option<Side>)] = if wing.mirrored {
        &[(1.0, Some(Side::Right)), (-1.0, Some(Side::Left))]
    } else {
        &[(1.0, None)]
    };
    let outline = airfoils::section(&wing.airfoil).unwrap_or_default();
    sides
        .iter()
        .map(|&(right, side)| Half {
            stretches: stretches(wing, right, cg_m),
            outline: outline.clone(),
            surfaces: aircraft
                .control_surfaces
                .iter()
                .cloned()
                .enumerate()
                .filter(|(_, surface)| surface.wing == key && surface.side == side)
                .collect(),
        })
        .collect()
}

impl Half {
    /// The section at the share `at` of the length.
    fn at(&self, at: f64) -> Option<Section> {
        let past = |stretch: &&Stretch| at <= stretch.to + SAME;
        self.stretches.iter().find(past).map(|own| own.at(at))
    }

    /// `stretch` cut where a surface begins or ends.
    fn strips(&self, stretch: &Stretch) -> Vec<Strip> {
        let within = |at: &f64| (stretch.from..stretch.to).contains(at);
        let bounds = self
            .surfaces
            .iter()
            .flat_map(|(_, surface)| [surface.inner, surface.outer]);
        let mut cuts: Vec<f64> = bounds.filter(within).collect();
        cuts.extend([stretch.from, stretch.to]);
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|one, other| (0.0..SAME).contains(&(*one - *other).abs()));
        cuts.iter()
            .zip(cuts.iter().skip(1))
            .map(|(&from, &to)| Strip {
                ends: [stretch.at(from), stretch.at(to)],
                flap: self.flap(f64::midpoint(from, to)),
            })
            .collect()
    }

    /// What turns at the share `at` of the length.
    fn flap(&self, at: f64) -> Option<Flap> {
        let covers = |surface: &ControlSurface| (surface.inner..=surface.outer).contains(&at);
        let found = self.surfaces.iter().find(|(_, surface)| covers(surface));
        found.map(|(index, surface)| Flap {
            surface: *index,
            hinge: 1.0 - surface.chord_fraction,
        })
    }

    fn drawn(&self) -> DrawnWing {
        DrawnWing {
            outline: self.outline.clone(),
            strips: self
                .stretches
                .iter()
                .flat_map(|stretch| self.strips(stretch))
                .collect(),
        }
    }

    /// The hinge of `surface`: straight, halfway between the wing's upper and lower surfaces.
    fn hinge(&self, index: usize, surface: &ControlSurface) -> Option<DrawnSurface> {
        let place = 1.0 - surface.chord_fraction;
        let on_line = [place, middle(&self.outline, place)];
        let (inner, outer) = (self.at(surface.inner)?, self.at(surface.outer)?);
        let hinge_m = inner.point_m(on_line);
        let along = (outer.point_m(on_line) - hinge_m).normalized()?;
        // Positive is trailing edge down, or left where the wing stands upright.
        let upright = (-SAME..SAME).contains(&inner.up_m.normalized()?.z);
        let positive = if upright {
            Vec3::new(0.0, -1.0, 0.0)
        } else {
            Vec3::new(0.0, 0.0, 1.0)
        };
        let backward = along.cross(inner.aft_m).dot(positive).is_sign_negative();
        Some(DrawnSurface {
            index,
            name: surface.name.clone(),
            hinge_m,
            axis: if backward { -along } else { along },
            limits_rad: [surface.min_rad, surface.max_rad],
        })
    }
}

/// The height halfway between the upper and lower sides of `outline` at `aft`, in chords.
fn middle(outline: &[[f64; 2]], aft: f64) -> f64 {
    let sides = outline.iter().zip(outline.iter().skip(1));
    let crossings: Vec<f64> = sides
        .filter(|(one, next)| (one[0].min(next[0])..one[0].max(next[0])).contains(&aft))
        .map(|(one, next)| {
            let share = (aft - one[0]) / (next[0] - one[0]);
            one[1] + share * (next[1] - one[1])
        })
        .collect();
    let low = crossings.iter().copied().fold(f64::INFINITY, f64::min);
    let high = crossings.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if crossings.is_empty() {
        0.0
    } else {
        0.5 * (low + high)
    }
}

/// The largest wing with two halves, which carries most of an aircraft's lift.
#[derive(Clone, Debug, PartialEq)]
pub struct MainWing {
    /// The panels of the right half and of the left one, each between two sections, root to tip.
    halves: [Vec<[Section; 2]>; 2],
    /// The wing's middle, from the center of mass to the right, m.
    middle_m: f64,
}

/// The area of one half of `wing`, m².
fn half_area_m2(wing: &Wing) -> f64 {
    let mut inner_m = wing.root_chord_m;
    let mut area_m2 = 0.0;
    for panel in &wing.panels {
        area_m2 += panel.length_m * f64::midpoint(inner_m, panel.tip_chord_m);
        inner_m = panel.tip_chord_m;
    }
    area_m2
}

impl MainWing {
    /// The main wing of `airframe`; none for a multirotor.
    #[must_use]
    pub fn of(airframe: &Airframe) -> Option<Self> {
        let cg_m = airframe.mass.cg_m();
        let wings = airframe.fixed_wing.as_ref()?.wings.values();
        let wing = wings
            .filter(|wing| wing.mirrored)
            .max_by(|one, other| half_area_m2(one).total_cmp(&half_area_m2(other)))?;
        let half = |right| {
            let panels = stretches(wing, right, cg_m).into_iter();
            panels.map(|panel| panel.ends).collect()
        };
        Some(Self {
            halves: [half(1.0), half(-1.0)],
            middle_m: -cg_m.y,
        })
    }

    /// How far `section` is from the wing's middle, m.
    fn out_m(&self, section: &Section) -> f64 {
        (section.leading_edge_m.y - self.middle_m).abs()
    }

    /// From tip to tip, m.
    #[must_use]
    pub fn span_m(&self) -> f64 {
        let tips = self.halves.iter().filter_map(|half| half.last());
        tips.map(|[_, tip]| self.out_m(tip)).sum()
    }

    /// The section `right_m` to the right of the wing's middle; between the roots, the root's.
    #[must_use]
    pub fn section(&self, right_m: f64) -> Option<Section> {
        let [right, left] = &self.halves;
        let half = if right_m < 0.0 { left } else { right };
        let out_m = right_m.abs();
        let within = half.iter().find(|[_, end]| out_m <= self.out_m(end));
        let [inner, outer] = within.or(half.last())?;
        let (from_m, to_m) = (self.out_m(inner), self.out_m(outer));
        let share = ((out_m - from_m) / (to_m - from_m)).clamp(0.0, 1.0);
        Some(inner.toward(outer, share))
    }
}

/// The wings of `airframe` and its control surfaces, in the file's order, from its center of mass.
#[must_use]
pub fn wings(airframe: &Airframe) -> (Vec<DrawnWing>, Vec<DrawnSurface>) {
    let cg_m = airframe.mass.cg_m();
    let Some(aircraft) = &airframe.fixed_wing else {
        return (Vec::new(), Vec::new());
    };
    let all: Vec<Half> = aircraft
        .wings
        .iter()
        .flat_map(|(key, wing)| halves(aircraft, key, wing, cg_m))
        .collect();
    let mut surfaces: Vec<DrawnSurface> = all
        .iter()
        .flat_map(|half| half.surfaces.iter().map(move |own| (half, own)))
        .filter_map(|(half, (index, surface))| half.hinge(*index, surface))
        .collect();
    surfaces.sort_by_key(|surface| surface.index);
    (all.iter().map(Half::drawn).collect(), surfaces)
}
