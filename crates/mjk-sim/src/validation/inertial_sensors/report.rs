//! The inertial sensor study as the page's tables and plot.

use mjk_sensors::noise::NoiseData;

use super::{CoefficientRow, Curve, DT_S, InertialStudy, SAMPLES, SLOPE_LIMIT, SlopeRow, passed};
use crate::validation::plot::{
    Axes, COLORS, Figure, Panel, SECONDARY, Style, TEXT, legend, measured_key,
};

/// `value`, in bold if it failed.
fn marked(value: &str, passed: bool) -> String {
    if passed {
        value.to_owned()
    } else {
        format!("**{value}**")
    }
}

fn coefficient_line(row: &CoefficientRow) -> String {
    let error = 100.0 * (row.recovered / row.configured - 1.0);
    format!(
        "| {} | {} | {:.3e} {} | {:.3e} | {} | {:.1} % |\n",
        row.sensor,
        row.name,
        row.configured,
        row.unit,
        row.recovered,
        marked(&format!("{error:+.2} %"), row.passed()),
        100.0 * row.limit,
    )
}

fn slope_line(row: &SlopeRow) -> String {
    let [from_s, to_s] = row.between_s;
    format!(
        "| {} | {from_s} to {to_s} s | {:+.1} | {} |\n",
        row.name,
        row.wanted,
        marked(&format!("{:+.3}", row.found), row.passed()),
    )
}

/// The study as the page's tables and plot.
#[must_use]
pub fn markdown(study: &InertialStudy) -> String {
    let hours = f64::from(SAMPLES) * DT_S / 3600.0;
    let coefficients: String = study.coefficients.iter().map(coefficient_line).collect();
    let slopes: String = study.slopes.iter().map(slope_line).collect();
    let verdict = if passed(study) { "Pass" } else { "Fail" };
    format!(
        "Three axes at rest for {hours:.0} hours, read every {DT_S} s. The coefficients come from \
         the Allan variance alone:\n\n\
         | Sensor | Coefficient | Configured | Recovered | Error | Limit |\n\
         |---|---|---:|---:|---:|---:|\n{coefficients}\n\
         **Each noise alone**, for as long: the slope of its Allan deviation on logarithmic axes. \
         The limit is ±{SLOPE_LIMIT}.\n\n\
         | Noise | Averaged over | Slope expected | Slope found |\n\
         |---|---|---:|---:|\n{slopes}\n\
         **{verdict}.**\n\n{}",
        svg(study),
    )
}

const WIDTH: f64 = 780.0;
const HEIGHT: f64 = 350.0;
const LEFT: f64 = 60.0;
const TOP: f64 = 85.0;
const PANEL_WIDTH: f64 = 300.0;
const PANEL_HEIGHT: f64 = 210.0;
const PANEL_STEP: f64 = 385.0;
const LEGEND_STEP: f64 = 150.0;

/// Powers of ten of the averaging time.
const X_TICKS: [f64; 5] = [-1.0, 0.0, 1.0, 2.0, 3.0];

/// Powers of ten of the Allan deviation over the bias instability.
const Y_TICKS: [f64; 4] = [-1.0, 0.0, 1.0, 2.0];

/// The range of the averaging time's powers.
const X_RANGE: (f64, f64) = (-1.0, 3.5);

const WHOLE: Style = Style::solid(SECONDARY);
const NAMES: [&str; 3] = ["Random walk N", "Bias instability B", "Rate random walk K"];

const fn part(color: &'static str) -> Style {
    Style { color, dash: "6 4" }
}

/// Each part of the noise, in the order of its shares.
const PARTS: [Style; 3] = {
    let [first, second, third, ..] = COLORS;
    [part(first), part(second), part(third)]
};

/// `noise` with all but one part removed, for each part.
fn parts(noise: &NoiseData) -> [NoiseData; 3] {
    let none = NoiseData::default();
    [
        NoiseData {
            random_walk: noise.random_walk,
            ..none
        },
        NoiseData {
            bias_instability: noise.bias_instability,
            ..none
        },
        NoiseData {
            rate_random_walk: noise.rate_random_walk,
            ..none
        },
    ]
}

/// The powers of ten along the curve of `noise` that lie in the panel, over `unit`.
fn along(noise: &NoiseData, unit: f64) -> Vec<(f64, f64)> {
    let (from, to) = X_RANGE;
    let shown = Y_TICKS.first().zip(Y_TICKS.last());
    (0..=90)
        .map(|step| from + (to - from) * f64::from(step) / 90.0)
        .map(|x| (x, libm::log10(noise.allan_deviation(libm::exp10(x)) / unit)))
        .filter(|(_, y)| shown.is_some_and(|(low, high)| (low..=high).contains(&y)))
        .collect()
}

/// One sensor's Allan deviation.
fn curve_panel(curve: &Curve, left: f64) -> String {
    let panel = Panel {
        left,
        top: TOP,
        width: PANEL_WIDTH,
        height: PANEL_HEIGHT,
        x: X_RANGE,
        y: (-1.0, 2.0),
    };
    let unit = curve.noise.bias_instability;
    let title = format!(
        "<text x=\"{left:.1}\" y=\"{:.1}\" fill=\"{TEXT}\">{}</text>\n",
        TOP - 12.0,
        curve.sensor
    );
    let axes = panel.axes(&Axes {
        label: "Averaging time in s, as a power of ten",
        x_ticks: &X_TICKS,
        y_ticks: &Y_TICKS,
        decimals: (0, 0),
    });
    let lines = parts(&curve.noise)
        .into_iter()
        .zip(PARTS)
        .map(|(noise, style)| panel.line(&along(&noise, unit), style));
    let whole = panel.line(&along(&curve.noise, unit), WHOLE);
    let points = curve.points.iter().map(|point| {
        let y = 0.5 * libm::log10(point.variance) - libm::log10(unit);
        panel.measured((libm::log10(point.averaging_s), y), 0.0)
    });
    [title, axes]
        .into_iter()
        .chain(lines)
        .chain([whole])
        .chain(points)
        .collect()
}

/// The Allan deviation of both sensors, over their bias instability.
#[must_use]
pub fn svg(study: &InertialStudy) -> String {
    let [first, second, third] = NAMES;
    let [one, two, three] = PARTS;
    let key = legend(
        &[
            ("As configured", WHOLE),
            (first, one),
            (second, two),
            (third, three),
        ],
        LEFT,
        LEGEND_STEP,
    );
    let panels = (0_u32..).zip(&study.curves).map(|(index, curve)| {
        let left = LEFT + PANEL_STEP * f64::from(index);
        curve_panel(curve, left)
    });
    let measured = measured_key("Simulated", LEFT + 4.0 * LEGEND_STEP);
    let body: String = [key, measured].into_iter().chain(panels).collect();
    Figure {
        size: (WIDTH, HEIGHT),
        description: "Allan deviation over averaging time on logarithmic axes: it falls with the \
                      white noise, is level where the bias instability rules, and rises with the \
                      rate random walk; the simulated points lie on the configured curve",
        y_label: Some((
            "Allan deviation / B, as a power of ten",
            TOP + 0.5 * PANEL_HEIGHT,
        )),
    }
    .svg(&body)
}
