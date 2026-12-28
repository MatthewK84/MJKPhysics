//! Where a flight's rotors and main wing carry their thrust and lift
//! ([#68](https://github.com/MatthewK84/MJKPhysics/issues/68)).
//!
//! This is read out of the state of a moment and changes nothing in it. Like the telemetry it takes the
//! models once more, so it is computed only when it is asked for. The sectors of a rotor's disk add up
//! to the rotor's thrust in the telemetry, Eq. (LOAD-4), and the strips of the wing to the lift and
//! the rolling moment of the coefficients, Eq. (LOAD-8).

use mjk_aero::fixed_wing::LiftSpread;
pub use mjk_aero::fixed_wing::STRIPS;
use mjk_aero::rotor::{BladeSpread, DiskLoading};
pub use mjk_aero::rotor::{LOADING_RINGS, LOADING_SECTORS};
use mjk_math::{Body, Vec3};

use crate::config::{Airframe, blade_spread};
use crate::drawing::{MainWing, Section};
use crate::flight::fixed_wing::{FixedWingPlant, FixedWingState};
use crate::flight::plant::{PlantState, VehiclePlant};
use crate::log::{ChannelLog, Sample};
use crate::scenario::ROTORS;
use crate::vehicle::RotorLoading;

/// The main wing cut into strips, for every moment of a flight.
#[derive(Clone, Debug, PartialEq)]
struct WingStrips {
    spread: LiftSpread,
    /// The section in the middle of each strip.
    sections: Vec<Section>,
}

/// The blades and the main wing of an aircraft, read once for every moment of its flights.
#[derive(Clone, Debug, PartialEq)]
pub struct Carriers {
    /// The blades of each rotor, if its file gives them.
    blades: Vec<Option<BladeSpread>>,
    wing: Option<WingStrips>,
}

impl Carriers {
    /// Those of `airframe`. A rotor whose blades the model refuses is as one without.
    #[must_use]
    pub fn of(airframe: &Airframe) -> Self {
        let rotors = airframe.rotors.iter();
        let blades = rotors.map(|rotor| blade_spread(airframe, rotor).ok().flatten());
        Self {
            blades: blades.collect(),
            wing: WingStrips::of(airframe),
        }
    }
}

/// One strip of the main wing at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StripLoading {
    /// A quarter of the chord behind the leading edge, from the center of mass, body axes, m.
    pub quarter_b: Vec3<Body>,
    /// Lift per meter of span, N/m.
    pub lift_n_m: f64,
    /// The angle between the chord line and the air that meets it, rad.
    pub alpha_rad: f64,
}

/// The main wing at one moment.
#[derive(Clone, Debug, PartialEq)]
pub struct WingLoading {
    /// The width of each strip, m.
    pub width_m: f64,
    /// The strips, from the left tip to the right.
    pub strips: Vec<StripLoading>,
}

/// Where the thrust and the lift are at one moment.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Loading {
    /// Each rotor's disk, in the order of the file; none if its model refuses the state.
    pub rotors: Vec<Option<RotorLoading>>,
    /// The main wing, if there is one.
    pub wing: Option<WingLoading>,
}

/// The incidence of `section`, rad.
fn incidence_rad(section: &Section) -> f64 {
    libm::atan2(section.aft_m.z, -section.aft_m.x)
}

impl WingStrips {
    /// The strips of the main wing of `airframe`; none for a multirotor.
    fn of(airframe: &Airframe) -> Option<Self> {
        let wing = MainWing::of(airframe)?;
        let spread = LiftSpread::new(wing.span_m(), |right_m| {
            wing.section(right_m).map_or((0.0, 0.0), |section| {
                (section.aft_m.norm(), incidence_rad(&section))
            })
        });
        let places = spread.places_m().into_iter();
        let sections: Option<Vec<Section>> = places.map(|own| wing.section(own)).collect();
        Some(Self {
            spread,
            sections: sections?,
        })
    }

    /// The wing with the lift `lift_n` and rolling moment `roll_n_m` at the dynamic pressure
    /// `pressure_pa`, as it moves at `velocity_b` and turns at `turning_b` through the air, body axes.
    fn at(
        &self,
        [pressure_pa, lift_n, roll_n_m]: [f64; 3],
        [velocity_b, turning_b]: [Vec3<Body>; 2],
    ) -> WingLoading {
        let lift = self.spread.lift_n_m(pressure_pa, lift_n, roll_n_m);
        let strips = self.sections.iter().zip(lift).map(|(section, lift_n_m)| {
            let quarter_b = section.point_m([0.25, 0.0]);
            let moving_b = velocity_b + turning_b.cross(quarter_b);
            StripLoading {
                quarter_b,
                lift_n_m,
                alpha_rad: libm::atan2(-moving_b.dot(section.up_m), -moving_b.dot(section.aft_m)),
            }
        });
        WingLoading {
            width_m: self.spread.width_m(),
            strips: strips.collect(),
        }
    }
}

/// The rotors of `plant` in state `y`.
#[must_use]
pub fn rotor_loading(
    plant: &VehiclePlant<ROTORS>,
    y: &PlantState<ROTORS>,
    carriers: &Carriers,
) -> Loading {
    Loading {
        rotors: plant.rotor_loadings(y, &carriers.blades),
        wing: None,
    }
}

/// The propeller of the aircraft `plant` in state `y`, and its main wing.
#[must_use]
pub fn wing_loading(plant: &FixedWingPlant, y: &FixedWingState, carriers: &Carriers) -> Loading {
    let state = y.body.to_state();
    let Some((state, loads)) = state.and_then(|own| Some((own, plant.loads_in(&own, y)?))) else {
        return Loading::default();
    };
    let airspeed_m_s = loads.aero.air.airspeed_m_s;
    let pressure_pa = 0.5 * plant.air().density_kg_m3 * airspeed_m_s * airspeed_m_s;
    let lift_n = pressure_pa * plant.aero().reference().area_m2 * loads.aero.totals.lift;
    let sums = [pressure_pa, lift_n, loads.aero.moment_b.x];
    let motion = plant.through_air_b(&state);
    Loading {
        rotors: vec![plant.propeller_loading(&state, &loads)],
        wing: carriers.wing.as_ref().map(|own| own.at(sums, motion)),
    }
}

/// The numbers of one rotor in a row: where its rings begin and end, two directions, the hub's speeds
/// through the air along the thrust and across it, and the pressure and the induced velocity of each
/// sector.
pub const ROTOR_LEN: usize = 10 + 2 * LOADING_RINGS * LOADING_SECTORS;
/// The numbers of one strip in a row: its place, its lift per meter and its angle of attack.
pub const STRIP_LEN: usize = 5;
/// The numbers in a row: each rotor's, the width of a strip, and each strip's.
pub const LOADING_LEN: usize = ROTORS * ROTOR_LEN + 1 + STRIPS * STRIP_LEN;

/// A row of numbers for a front end to read in place.
pub type LoadingRow = [f64; LOADING_LEN];

/// The numbers of one rotor.
fn rotor_row(rotor: &RotorLoading) -> impl Iterator<Item = f64> + '_ {
    let disk = &rotor.disk;
    [disk.root_m, disk.tip_m]
        .into_iter()
        .chain(rotor.trailing_b.to_array())
        .chain(rotor.advancing_b.to_array())
        .chain([rotor.wind.axial_m_s, rotor.wind.edgewise_m_s])
        .chain(disk.pressure_pa.iter().flatten().copied())
        .chain(disk.induced_m_s.iter().flatten().copied())
}

impl Loading {
    /// Writes it to `row`; NaN for what the flight does not have.
    pub fn write(&self, row: &mut LoadingRow) {
        row.fill(f64::NAN);
        let (rotors, wing) = row.split_at_mut(ROTORS * ROTOR_LEN);
        for (slots, rotor) in rotors.chunks_exact_mut(ROTOR_LEN).zip(&self.rotors) {
            for (slot, value) in slots.iter_mut().zip(rotor.iter().flat_map(rotor_row)) {
                *slot = value;
            }
        }
        let values = self.wing.iter().flat_map(|own| {
            let strips = own.strips.iter().flat_map(|strip| {
                let place = strip.quarter_b.to_array().into_iter();
                place.chain([strip.lift_n_m, strip.alpha_rad])
            });
            core::iter::once(own.width_m).chain(strips)
        });
        for (slot, value) in wing.iter_mut().zip(values) {
            *slot = value;
        }
    }

    /// The columns of a log and this moment's value in each: for each rotor its thrust and each
    /// ring's mean pressure and induced velocity, and for the wing each strip's lift and angle.
    #[must_use]
    pub fn logged(&self, time_s: f64) -> Vec<Column> {
        let mut columns = vec![("time".to_owned(), "s", time_s)];
        for (index, rotor) in self.rotors.iter().enumerate() {
            columns.extend(rotor_columns(
                index,
                &rotor.map(|own| own.disk).unwrap_or_default(),
            ));
        }
        for (index, strip) in self.wing.iter().flat_map(|own| &own.strips).enumerate() {
            columns.push((format!("wing_lift_{index}"), "N/m", strip.lift_n_m));
            columns.push((format!("wing_alpha_{index}"), "rad", strip.alpha_rad));
        }
        columns
    }
}

/// A column of a log: its name, its unit and its value at one moment.
pub type Column = (String, &'static str, f64);

/// The columns of the rotor `index`, whose disk is `disk`.
fn rotor_columns(index: usize, disk: &DiskLoading) -> Vec<Column> {
    let mut columns = vec![(format!("rotor_thrust_{index}"), "N", disk.thrust_n())];
    for (ring, sectors) in disk.pressure_pa.iter().enumerate() {
        columns.push((
            format!("rotor_pressure_{index}_{ring}"),
            "Pa",
            mean(sectors),
        ));
    }
    for (ring, sectors) in disk.induced_m_s.iter().enumerate() {
        columns.push((
            format!("rotor_induced_{index}_{ring}"),
            "m/s",
            mean(sectors),
        ));
    }
    columns
}

/// The mean over a ring's sectors, which are all as large.
fn mean(sectors: &[f64; LOADING_SECTORS]) -> f64 {
    let count = u32::try_from(LOADING_SECTORS).map_or(f64::NAN, f64::from);
    sectors.iter().sum::<f64>() / count
}

/// A log of a flight's loading, one row for each moment that is added.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LoadingLog {
    channels: Vec<ChannelLog>,
}

impl LoadingLog {
    /// Adds `loading` at `time_s`. The first gives the log its columns.
    pub fn push(&mut self, time_s: f64, loading: &Loading) {
        let row = loading.logged(time_s);
        if self.channels.is_empty() {
            let columns = row.iter().map(|(name, unit, _)| ChannelLog {
                name: name.clone(),
                unit: (*unit).to_owned(),
                values: Vec::new(),
            });
            self.channels = columns.collect();
        }
        for (channel, (_, _, value)) in self.channels.iter_mut().zip(row) {
            channel.values.push(Sample(value));
        }
    }

    /// The columns.
    #[must_use]
    pub fn channels(&self) -> &[ChannelLog] {
        &self.channels
    }
}
