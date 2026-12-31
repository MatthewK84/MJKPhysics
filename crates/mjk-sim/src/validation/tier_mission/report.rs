//! The tier-mission study as Markdown and as an SVG plot, both byte for byte the same on every
//! platform: every number is written with a fixed count of decimals.

use super::{
    CLIMB_M, CLIMB_M_S, END_LIMIT_M, HOVER_LIMIT, LEG_M, LEG_M_S, Phase, PhaseFlight, Sample,
    TierFlight, TierMissionStudy, flight_passed, hover_difference, passed,
};
use crate::validation::plot::{Axes, COLORS, Figure, Panel, SECONDARY, Style, TEXT, legend};

const WIDTH: f64 = 780.0;
const HEIGHT: f64 = 700.0;
const LEFT: f64 = 60.0;
const PANEL_WIDTH: f64 = 690.0;
const PANEL_HEIGHT: f64 = 140.0;
const FIRST_TOP: f64 = 60.0;
const PANEL_STEP: f64 = 215.0;
const LEGEND_STEP: f64 = 140.0;

/// Ticks between the points of a plotted line.
const PLOT_EVERY: usize = 50;

/// Time between the plot's time labels, s.
const TIME_TICK_S: f64 = 2.0;

/// Each flight's dashes, as in the rotor-tiers plot: tiers 0 and 2 show over tiers 1 and 3, and
/// the lagged flight over tier 3.
const DASHES: [&str; 5] = ["6 4", "", "2 3", "", "8 3 2 3"];

/// The order flights are drawn in: solid lines first, so the dashed ones stay visible.
const DRAW_ORDER: [usize; 5] = [1, 3, 0, 2, 4];

/// What a panel shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Quantity {
    Error,
    Command,
    Power,
}

impl Quantity {
    const ALL: [Self; 3] = [Self::Error, Self::Command, Self::Power];

    /// The panel's title.
    const fn title(self) -> &'static str {
        match self {
            Self::Error => "Distance from the path (cm)",
            Self::Command => "Mean motor command (%)",
            Self::Power => "Battery power (W)",
        }
    }

    /// The least step between the panel's horizontal lines.
    const fn step(self) -> f64 {
        match self {
            Self::Error => 1.0,
            Self::Command => 5.0,
            Self::Power => 25.0,
        }
    }

    /// Its value in `sample`, in the title's unit.
    fn of(self, sample: &Sample) -> f64 {
        match self {
            Self::Error => 100.0 * sample.error_m,
            Self::Command => 100.0 * sample.command,
            Self::Power => sample.power_w,
        }
    }
}

fn verdict(passed: bool) -> &'static str {
    if passed { "Pass" } else { "Fail" }
}

/// Every flight with its name in the tables and the plot, the lagged one last.
#[must_use]
pub fn named(study: &TierMissionStudy) -> Vec<(String, &TierFlight)> {
    let tiers = study
        .flights
        .iter()
        .map(|flight| (format!("Tier {}", flight.tier.number()), flight));
    let lagged = (
        format!("Tier {}, lagged", study.lagged.tier.number()),
        &study.lagged,
    );
    tiers.chain([lagged]).collect()
}

/// The checks: where each flight ends, and how fast its rotors turn in the hover.
fn checks_table(study: &TierMissionStudy) -> String {
    let rows = named(study).into_iter().map(|(name, flight)| {
        format!(
            "| {name} | {:.1} cm | {:+.2} % | {} |\n",
            100.0 * flight.end_error_m(),
            100.0 * hover_difference(study, flight),
            verdict(flight_passed(study, flight)),
        )
    });
    let head = format!(
        "| Tier | Distance from the end (≤ {:.0} cm) | Hover rotor speed, from tier 3's \
         (± {:.0} %) | Result |\n|---|---:|---:|---|\n",
        100.0 * END_LIMIT_M,
        100.0 * HOVER_LIMIT,
    );
    [head].into_iter().chain(rows).collect()
}

/// `flown`'s line of the phase table, for the flight called `name`.
fn phase_row(name: &str, flown: &PhaseFlight) -> String {
    format!(
        "| {} | {name} | {:.1} | {:+.1} | {:.1} | {:.1} | {:.0} | {:.3} |\n",
        flown.phase.name(),
        100.0 * flown.worst_error_m(),
        100.0 * flown.worst_above_m(),
        flown.mean_speed_rad_s(),
        100.0 * flown.mean_command(),
        flown.energy_j(),
        flown.peak_advance_ratio(),
    )
}

/// Every flight in every phase, phase by phase.
fn phase_table(study: &TierMissionStudy) -> String {
    let rows = Phase::ALL.into_iter().flat_map(|phase| {
        named(study).into_iter().filter_map(move |(name, flight)| {
            let flown = flight.phase(phase)?;
            Some(phase_row(&name, flown))
        })
    });
    let head = String::from(
        "| Phase | Rotors | Farthest from the path (cm) | Largest height error, + above (cm) | \
         Mean rotor speed (rad/s) | Mean command (%) | Energy (J) | Largest advance ratio |\n|---|---|---:|---:|---:|---:|---:|---:|\n",
    );
    [head].into_iter().chain(rows).collect()
}

/// The energy of the whole mission, and its difference from tier 3's.
fn energy_table(study: &TierMissionStudy) -> String {
    let reference = study.flights.last().map_or(f64::NAN, TierFlight::energy_j);
    let rows = named(study).into_iter().map(|(name, flight)| {
        let energy_j = flight.energy_j();
        format!(
            "| {name} | {energy_j:.0} | {:+.1} % |\n",
            100.0 * (energy_j / reference - 1.0),
        )
    });
    let head = String::from("| Rotors | Energy (J) | From tier 3's |\n|---|---:|---:|\n");
    [head].into_iter().chain(rows).collect()
}

/// The study as Markdown, with its plot, as `mjk validate tier-mission` prints it and the book
/// includes it.
#[must_use]
pub fn markdown(study: &TierMissionStudy) -> String {
    let seconds = |phase: Phase| {
        study
            .flights
            .first()
            .and_then(|flight| flight.phase(phase))
            .map_or(0.0, duration_s)
    };
    format!(
        "The mission: climb {CLIMB_M:.1} m at up to {CLIMB_M_S:.1} m/s ({:.2} s), hover \
         ({:.2} s), fly {LEG_M:.0} m north at up to {LEG_M_S:.0} m/s and stop ({:.2} s), and \
         settle ({:.2} s).\n\n\
         {}\n\
         Every flight finishes the mission and agrees with tier 3 in the hover: {}.\n\n\
         {}\n\
         Over the whole mission:\n\n\
         {}\n\
         {}",
        seconds(Phase::Climb),
        seconds(Phase::Hover),
        seconds(Phase::Leg),
        seconds(Phase::Settle),
        checks_table(study),
        verdict(passed(study)),
        phase_table(study),
        energy_table(study),
        svg(study),
    )
}

/// How long `flown` lasted, s.
fn duration_s(flown: &PhaseFlight) -> f64 {
    let first = flown.samples.first().map_or(0.0, |sample| sample.time_s);
    let last = flown.samples.last().map_or(0.0, |sample| sample.time_s);
    last - first + 1.0 / f64::from(super::PHYSICS_HZ)
}

/// The points of `quantity` over `flight`, against time.
fn points(flight: &TierFlight, quantity: Quantity) -> Vec<(f64, f64)> {
    flight
        .phases
        .iter()
        .flat_map(|flown| &flown.samples)
        .step_by(PLOT_EVERY)
        .map(|sample| (sample.time_s, quantity.of(sample)))
        .collect()
}

/// How flight `index` is drawn.
fn style(index: usize) -> Style {
    Style {
        color: COLORS.get(index).copied().unwrap_or(TEXT),
        dash: DASHES.get(index).copied().unwrap_or_default(),
    }
}

/// The multiples of `step` from zero to `end`, at most 20.
fn multiples(step: f64, end: f64) -> Vec<f64> {
    (0_u32..20)
        .map(|index| step * f64::from(index))
        .take_while(|value| *value <= end)
        .collect()
}

/// When each phase but the last ends, s.
fn boundaries(study: &TierMissionStudy) -> Vec<f64> {
    study.flights.first().map_or_else(Vec::new, |flight| {
        let ends = flight.phases.iter().filter_map(|flown| {
            let last = flown.samples.last()?;
            Some(last.time_s)
        });
        ends.take(flight.phases.len().saturating_sub(1)).collect()
    })
}

/// One quantity over the mission: every flight's line, with the phases' ends marked.
fn quantity_panel(study: &TierMissionStudy, top: f64, end_s: f64, quantity: Quantity) -> String {
    let lines: Vec<Vec<(f64, f64)>> = study
        .every_flight()
        .map(|flight| points(flight, quantity))
        .collect();
    let most = lines
        .iter()
        .flatten()
        .map(|(_, value)| *value)
        .fold(0.0, f64::max);
    // Four intervals of the least multiple of the quantity's step that hold the largest value.
    let tick = quantity.step() * libm::ceil(most / (4.0 * quantity.step())).max(1.0);
    let high = 4.0 * tick;
    let panel = Panel {
        left: LEFT,
        top,
        width: PANEL_WIDTH,
        height: PANEL_HEIGHT,
        x: (0.0, end_s),
        y: (0.0, high),
    };
    let title = format!(
        "<text x=\"{LEFT:.1}\" y=\"{:.1}\" fill=\"{TEXT}\">{}</text>\n",
        top - 8.0,
        quantity.title()
    );
    let axes = panel.axes(&Axes {
        label: "Time (s)",
        x_ticks: &multiples(TIME_TICK_S, end_s),
        y_ticks: &multiples(tick, high),
        decimals: (0, 0),
    });
    let marks = boundaries(study).into_iter().map(|time_s| {
        let mark = Style {
            color: SECONDARY,
            dash: "1 3",
        };
        panel.line(&[(time_s, 0.0), (time_s, high)], mark)
    });
    let drawn = DRAW_ORDER.iter().filter_map(|index| {
        let line = lines.get(*index)?;
        Some(panel.line(line, style(*index)))
    });
    [title, axes]
        .into_iter()
        .chain(marks)
        .chain(drawn)
        .collect()
}

/// The mission as an SVG plot: each flight's tracking error, motor command and battery power.
#[must_use]
pub fn svg(study: &TierMissionStudy) -> String {
    let end_s = study
        .every_flight()
        .flat_map(|flight| &flight.phases)
        .filter_map(|flown| flown.samples.last())
        .map(|sample| sample.time_s)
        .fold(0.0, f64::max);
    let names = named(study);
    let entries: Vec<(&str, Style)> = names
        .iter()
        .enumerate()
        .map(|(index, (name, _))| (name.as_str(), style(index)))
        .collect();
    let panels = (0_u32..).zip(Quantity::ALL).map(|(row, quantity)| {
        let top = FIRST_TOP + PANEL_STEP * f64::from(row);
        quantity_panel(study, top, end_s, quantity)
    });
    let body: String = [legend(&entries, LEFT, LEGEND_STEP)]
        .into_iter()
        .chain(panels)
        .collect();
    Figure {
        size: (WIDTH, HEIGHT),
        description: "Distance from the path, mean motor command and battery power over the \
                      mission, for each flight; dotted lines mark the ends of the climb, the \
                      hover and the leg",
        y_label: None,
    }
    .svg(&body)
}
