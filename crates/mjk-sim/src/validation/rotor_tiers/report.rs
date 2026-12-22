//! The rotor-tiers study as Markdown and as an SVG plot, both byte for byte the same on every
//! platform: every number is written with a fixed count of decimals.

use core::f64::consts::PI;

use super::{
    RotorTiersStudy, SERIES_NAMES, Sweep, SweepPoint, TOLERANCE, divergence, hover_differences,
    passed,
};
use crate::validation::plot::{Axes, COLORS, Figure, Panel, Style, TEXT, legend};

/// Dashes that let a series show over another it matches: tiers 0 and 2 over tiers 1 and 3.
const DASHES: [&str; 5] = ["6 4", "", "2 3", "", "9 3 2 3"];

/// The order series are drawn in: solid lines first, so the dashed ones stay visible.
const DRAW_ORDER: [usize; 5] = [1, 3, 4, 0, 2];

const WIDTH: f64 = 780.0;
const HEIGHT: f64 = 300.0;
const PANEL_LEFT: f64 = 60.0;
const PANEL_STEP: f64 = 250.0;
const PANEL_WIDTH: f64 = 190.0;
const PANEL_TOP: f64 = 60.0;
const PANEL_HEIGHT: f64 = 190.0;
const MAX_RATIO: f64 = 2.0;
const LEGEND_STEP: f64 = 140.0;

fn percent(fraction: f64) -> String {
    format!("{:+.4} %", 100.0 * fraction)
}

fn hover_table(study: &RotorTiersStudy) -> String {
    let mut table = vec![String::from(
        "| Series | Thrust (N) | Torque (mN·m) | Thrust vs calibration | Torque vs calibration \
         | Within 1 % |\n|---|---:|---:|---:|---:|---|\n",
    )];
    let differences = hover_differences(study);
    let rows = SERIES_NAMES
        .iter()
        .zip(study.hover.thrust_n)
        .zip(study.hover.torque_n_m)
        .zip(differences);
    for (index, (((name, thrust), torque), (d_thrust, d_torque))) in rows.enumerate() {
        let verdict = if index == 4 {
            "not checked"
        } else if d_thrust.abs() <= TOLERANCE && d_torque.abs() <= TOLERANCE {
            "Pass"
        } else {
            "Fail"
        };
        table.push(format!(
            "| {name} | {thrust:.4} | {:.3} | {} | {} | {verdict} |",
            1e3 * torque,
            percent(d_thrust),
            percent(d_torque)
        ));
        table.push("\n".to_owned());
    }
    table.concat()
}

fn divergence_table(study: &RotorTiersStudy) -> String {
    let mut table = vec![String::from(
        "| Sweep | Tier 0 | Tier 1 | Tier 2 | Tier 1, measured |\n|---|---:|---:|---:|---:|\n",
    )];
    let hover = study.calibration.performance.thrust_n;
    for (sweep, points) in &study.sweeps {
        let [zero, one, two, _, measured] = divergence(points, hover);
        table.push(format!(
            "| {} | {:.1} % | {:.1} % | {:.1} % | {:.1} % |",
            sweep.label(),
            100.0 * zero,
            100.0 * one,
            100.0 * two,
            100.0 * measured
        ));
        table.push("\n".to_owned());
    }
    table.concat()
}

fn sweep_table(sweep: Sweep, points: &[SweepPoint]) -> String {
    let edgewise = sweep == Sweep::Edgewise;
    let mut table = vec![format!(
        "| {} | Tier 0 (N) | Tier 1 (N) | Tier 2 (N) | Tier 3 (N) | Tier 1, measured (N) |{}\n\
         |---:|---:|---:|---:|---:|---:|{}\n",
        sweep.label(),
        if edgewise {
            " Tier 3 H-force (N) |"
        } else {
            ""
        },
        if edgewise { "---:|" } else { "" },
    )];
    for point in points {
        let [zero, one, two, three, measured] = point.thrust_n;
        let held = if point.outside_measured { "*" } else { "" };
        table.push(format!(
            "| {:.2} | {zero:.4} | {one:.4} | {two:.4} | {three:.4} | {measured:.4}{held} |",
            point.value
        ));
        if edgewise {
            table.push(format!(" {:.4} |", point.h_force_n));
        }
        table.push("\n".to_owned());
    }
    table.concat()
}

/// The study as Markdown, with its plot, as `mjk validate rotor-tiers` prints it and the book
/// includes it.
#[must_use]
pub fn markdown(study: &RotorTiersStudy) -> String {
    let calibration = &study.calibration;
    let performance = calibration.performance;
    let verdict = if passed(study) { "Pass" } else { "Fail" };
    let sweeps: String = study
        .sweeps
        .iter()
        .flat_map(|(sweep, points)| [sweep_table(*sweep, points), "\n".to_owned()])
        .collect();
    format!(
        "The calibration point: {:.1} rpm ({:.3} rad/s) in sea-level standard air, where the \
         blade element solve gives {:.4} N of thrust, a quarter of the example airframe's \
         weight, and {:.3} mN·m of torque.\n\n\
         {}\n\
         At the calibration point tiers 0 to 3 are within {:.0} % of the calibration in thrust \
         and torque: {verdict}.\n\n\
         The largest difference of each series' thrust from tier 3's over each sweep, as a \
         fraction of the calibration thrust:\n\n\
         {}\n\
         The thrust of each series along each sweep. An asterisk marks a measured-table value \
         held at the table's first point, J = 0.142.\n\n\
         {sweeps}\
         {}",
        calibration.speed_rad_s * 30.0 / PI,
        calibration.speed_rad_s,
        performance.thrust_n,
        1e3 * performance.torque_n_m,
        hover_table(study),
        100.0 * TOLERANCE,
        divergence_table(study),
        svg(study),
    )
}

/// Panel `index` of the plot, over `range` of its sweep.
fn panel(index: u32, range: (f64, f64)) -> Panel {
    Panel {
        left: PANEL_LEFT + PANEL_STEP * f64::from(index),
        top: PANEL_TOP,
        width: PANEL_WIDTH,
        height: PANEL_HEIGHT,
        x: range,
        y: (0.0, MAX_RATIO),
    }
}

/// How series `index` is drawn.
fn style(index: usize) -> Style {
    Style {
        color: COLORS.get(index).copied().unwrap_or(TEXT),
        dash: DASHES.get(index).copied().unwrap_or_default(),
    }
}

/// One sweep: its axes and every series' thrust over `hover`, the calibration thrust.
fn sweep_panel(panel: &Panel, sweep: Sweep, points: &[SweepPoint], hover: f64) -> String {
    let (start, end) = panel.x;
    let axes = panel.axes(&Axes {
        label: sweep.label(),
        x_ticks: &[start, 0.5 * (start + end), end],
        y_ticks: &[0.0, 0.5, 1.0, 1.5, MAX_RATIO],
        decimals: (1, 1),
    });
    let lines = DRAW_ORDER.iter().map(|series| {
        let ratios: Vec<(f64, f64)> = points
            .iter()
            .map(|point| {
                let thrust = point.thrust_n.get(*series).copied().unwrap_or(f64::NAN);
                (point.value, thrust / hover)
            })
            .collect();
        panel.line(&ratios, style(*series))
    });
    [axes].into_iter().chain(lines).collect()
}

/// The three sweeps as an SVG plot: each series' thrust over the calibration thrust.
#[must_use]
pub fn svg(study: &RotorTiersStudy) -> String {
    let hover = study.calibration.performance.thrust_n;
    let entries: Vec<(&str, Style)> = SERIES_NAMES
        .iter()
        .enumerate()
        .map(|(index, name)| (*name, style(index)))
        .collect();
    let panels = (0_u32..)
        .zip(&study.sweeps)
        .map(|(index, (sweep, points))| {
            let range = (sweep.value(0), sweep.value(super::STEPS));
            sweep_panel(&panel(index, range), *sweep, points, hover)
        });
    let body: String = [legend(&entries, PANEL_LEFT, LEGEND_STEP)]
        .into_iter()
        .chain(panels)
        .collect();
    Figure {
        size: (WIDTH, HEIGHT),
        description: "Thrust over the calibration thrust against climb speed, edgewise speed and \
                      rotor speed, for each tier",
        y_label: "Thrust / calibration",
        y_label_row: PANEL_TOP + 0.5 * PANEL_HEIGHT,
    }
    .svg(&body)
}
