//! The rotor-tiers study as Markdown and as an SVG plot, both byte for byte the same on every
//! platform: every number is written with a fixed count of decimals.

use core::f64::consts::PI;

use super::{
    RotorTiersStudy, SERIES_NAMES, Sweep, SweepPoint, TOLERANCE, divergence, hover_differences,
    passed,
};

/// The plot's series colors: the first five categorical slots of the book's palette, in order.
const COLORS: [&str; 5] = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"];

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
const TEXT: &str = "#191919";
const SECONDARY: &str = "#666666";
const GRID: &str = "#e0e0e0";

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

/// The `x` pixel of `value` within `range` in panel `panel`.
fn x_pixel(panel: f64, value: f64, range: (f64, f64)) -> f64 {
    PANEL_LEFT + PANEL_STEP * panel + PANEL_WIDTH * (value - range.0) / (range.1 - range.0)
}

/// The `y` pixel of a thrust ratio.
fn y_pixel(ratio: f64) -> f64 {
    PANEL_TOP + PANEL_HEIGHT * (1.0 - ratio.clamp(0.0, MAX_RATIO) / MAX_RATIO)
}

fn axes(out: &mut Vec<String>, panel: f64, sweep: Sweep, range: (f64, f64)) {
    let left = PANEL_LEFT + PANEL_STEP * panel;
    let bottom = PANEL_TOP + PANEL_HEIGHT;
    for tick in 0..=4_u32 {
        let ratio = 0.5 * f64::from(tick);
        let y = y_pixel(ratio);
        out.push(format!(
            "<line x1=\"{left:.1}\" y1=\"{y:.1}\" x2=\"{:.1}\" y2=\"{y:.1}\" stroke=\"{GRID}\"/>\n\
             <text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\" fill=\"{SECONDARY}\">{ratio:.1}</text>",
            left + PANEL_WIDTH,
            left - 6.0,
            y + 4.0
        ));
        out.push("\n".to_owned());
    }
    for tick in [range.0, 0.5 * (range.0 + range.1), range.1] {
        out.push(format!(
            "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" fill=\"{SECONDARY}\">{tick:.1}</text>",
            x_pixel(panel, tick, range),
            bottom + 16.0
        ));
        out.push("\n".to_owned());
    }
    out.push(format!(
        "<line x1=\"{left:.1}\" y1=\"{bottom:.1}\" x2=\"{:.1}\" y2=\"{bottom:.1}\" stroke=\"{SECONDARY}\"/>\n\
         <text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" fill=\"{TEXT}\">{}</text>",
        left + PANEL_WIDTH,
        left + 0.5 * PANEL_WIDTH,
        bottom + 34.0,
        sweep.label()
    ));
    out.push("\n".to_owned());
}

fn lines(out: &mut Vec<String>, panel: f64, points: &[SweepPoint], scale: (f64, (f64, f64))) {
    let (hover, range) = scale;
    for series in DRAW_ORDER {
        let path: Vec<String> = points
            .iter()
            .map(|point| {
                let thrust = point.thrust_n.get(series).copied().unwrap_or(f64::NAN);
                format!(
                    "{:.1},{:.1}",
                    x_pixel(panel, point.value, range),
                    y_pixel(thrust / hover)
                )
            })
            .collect();
        let color = COLORS.get(series).copied().unwrap_or(TEXT);
        let dash = DASHES.get(series).copied().unwrap_or_default();
        let dashes = if dash.is_empty() {
            String::new()
        } else {
            format!(" stroke-dasharray=\"{dash}\"")
        };
        out.push(format!(
            "<polyline points=\"{}\" fill=\"none\" stroke=\"{color}\" stroke-width=\"2\"{dashes}/>",
            path.join(" ")
        ));
        out.push("\n".to_owned());
    }
}

fn legend(out: &mut Vec<String>) {
    for (index, ((name, color), dash)) in SERIES_NAMES.iter().zip(COLORS).zip(DASHES).enumerate() {
        let x = PANEL_LEFT + 140.0 * f64::from(u32::try_from(index).unwrap_or(0));
        let dashes = if dash.is_empty() {
            String::new()
        } else {
            format!(" stroke-dasharray=\"{dash}\"")
        };
        out.push(format!(
            "<line x1=\"{x:.1}\" y1=\"20.0\" x2=\"{:.1}\" y2=\"20.0\" stroke=\"{color}\" \
             stroke-width=\"2\"{dashes}/>\n\
             <text x=\"{:.1}\" y=\"24.0\" fill=\"{TEXT}\">{name}</text>",
            x + 24.0,
            x + 30.0
        ));
        out.push("\n".to_owned());
    }
}

/// The three sweeps as an SVG plot: each series' thrust over the calibration thrust.
#[must_use]
pub fn svg(study: &RotorTiersStudy) -> String {
    let hover = study.calibration.performance.thrust_n;
    let mut out = vec![format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {WIDTH:.0} {HEIGHT:.0}\" \
         width=\"{WIDTH:.0}\" font-family=\"sans-serif\" font-size=\"11\" role=\"img\" \
         aria-label=\"Thrust over the calibration thrust against climb speed, edgewise speed and \
         rotor speed, for each tier\">\n\
         <rect width=\"{WIDTH:.0}\" height=\"{HEIGHT:.0}\" fill=\"#ffffff\"/>\n\
         <text x=\"14.0\" y=\"{:.1}\" fill=\"{TEXT}\" transform=\"rotate(-90 14.0 {:.1})\" \
         text-anchor=\"middle\">Thrust / calibration</text>\n",
        PANEL_TOP + 0.5 * PANEL_HEIGHT,
        PANEL_TOP + 0.5 * PANEL_HEIGHT,
    )];
    legend(&mut out);
    for (panel, (sweep, points)) in (0_u32..).zip(&study.sweeps) {
        let range = (sweep.value(0), sweep.value(super::STEPS));
        axes(&mut out, f64::from(panel), *sweep, range);
        lines(&mut out, f64::from(panel), points, (hover, range));
    }
    out.push("</svg>\n".to_owned());
    out.concat()
}
