//! The dynamic-inflow study as Markdown and as an SVG plot, both byte for byte the same on every
//! platform: every number is written with a fixed count of decimals.

use super::{
    DynamicInflowStudy, HOVER_LIMIT, LAG_LIMIT, Lag, Match, RotorResults, Step,
    largest_hover_difference, largest_lag_difference,
};
use crate::validation::plot::{Axes, COLORS, Figure, Panel, SECONDARY, Style, TEXT, legend};

const HOVER_HEADER: &str = "| Rotor | Speed | Thrust, tier 3 (N) | Dynamic (N) | Difference | \
                            Torque, tier 3 (mN·m) | Dynamic (mN·m) | Difference |\n\
                            |---|---:|---:|---:|---:|---:|---:|---:|\n";

const MOVING_HEADER: &str = "| Rotor | Speed | Climb (m/s) | Forward (m/s) | Thrust | Torque | \
                             H-force | Wake held |\n\
                             |---|---:|---:|---:|---:|---:|---:|---|\n";

const LAG_HEADER: &str = "| Rotor | Speed | Measured (ms) | Theory (ms) | Difference | Theory, \
                          thrust fixed (ms) |\n\
                          |---|---:|---:|---:|---:|---:|\n";

/// A signed percentage; one that rounds to zero has no sign.
fn percent(fraction: f64) -> String {
    let text = format!("{:+.2} %", 100.0 * fraction);
    if matches!(text.as_str(), "+0.00 %" | "-0.00 %") {
        "0.00 %".to_owned()
    } else {
        text
    }
}

fn hover_line(vehicle: &str, point: &Match) -> String {
    let (steady, settled) = (&point.steady, &point.settled.loads);
    format!(
        "| {vehicle} | {:.0} % | {:.4} | {:.4} | {} | {:.3} | {:.3} | {} |\n",
        100.0 * point.condition.speed,
        steady.thrust_n,
        settled.thrust_n,
        percent(point.thrust()),
        1e3 * steady.torque_n_m,
        1e3 * settled.torque_n_m,
        percent(point.torque()),
    )
}

fn moving_line(vehicle: &str, point: &Match) -> String {
    let condition = &point.condition;
    format!(
        "| {vehicle} | {:.0} % | {:.1} | {:.1} | {} | {} | {} | {} |\n",
        100.0 * condition.speed,
        condition.climb_m_s,
        condition.edgewise_m_s,
        percent(point.thrust()),
        percent(point.torque()),
        point.h_force().map_or_else(|| "—".to_owned(), percent),
        if point.settled.held { "yes" } else { "no" },
    )
}

fn lag_line(vehicle: &str, lag: &Lag) -> String {
    format!(
        "| {vehicle} | {:.0} % | {:.3} | {:.3} | {} | {:.3} |\n",
        100.0 * lag.speed,
        1e3 * lag.measured_s,
        1e3 * lag.theory_s,
        percent(lag.difference()),
        1e3 * lag.fixed_thrust_s,
    )
}

/// One line per item of every rotor.
fn lines<T>(
    study: &DynamicInflowStudy,
    items: impl Fn(&RotorResults) -> &[T],
    line: impl Fn(&str, &T) -> String,
) -> String {
    study
        .rotors
        .iter()
        .flat_map(|rotor| {
            items(rotor)
                .iter()
                .map(|item| line(rotor.vehicle, item))
                .collect::<Vec<_>>()
        })
        .collect()
}

const fn verdict(pass: bool) -> &'static str {
    if pass { "Pass" } else { "Fail" }
}

/// The study as Markdown, as `mjk validate dynamic-inflow` prints it and the book includes it.
#[must_use]
pub fn markdown(study: &DynamicInflowStudy) -> String {
    let (hover, lag) = (
        largest_hover_difference(study),
        largest_lag_difference(study),
    );
    format!(
        "**In hover,** both models settled, at each rotor speed over the calibrated hover speed:\n\n\
         {HOVER_HEADER}{}\n\
         The largest difference is {:.2} %, against {:.0} %: {}.\n\n\
         **In climb, forward flight and braking,** the dynamic inflow's loads less tier 3's, as a \
         fraction of tier 3's. These are reported, not judged:\n\n\
         {MOVING_HEADER}{}\n\
         **The time constant** of the induced flow after a 1 % step in rotor speed in hover:\n\n\
         {LAG_HEADER}{}\n\
         The largest difference is {:.2} %, against {:.0} %: {}.\n\n\
         **The thrust** after a 10 % step in rotor speed in hover:\n\n\
         {}",
        lines(study, |rotor| &rotor.hover, hover_line),
        100.0 * hover,
        100.0 * HOVER_LIMIT,
        verdict(hover <= HOVER_LIMIT),
        lines(study, |rotor| &rotor.moving, moving_line),
        lines(study, |rotor| &rotor.lags, lag_line),
        100.0 * lag,
        100.0 * LAG_LIMIT,
        verdict(lag <= LAG_LIMIT),
        svg(study),
    )
}

const WIDTH: f64 = 780.0;
const HEIGHT: f64 = 330.0;
const LEFT: f64 = 60.0;
const TOP: f64 = 65.0;
const PANEL_WIDTH: f64 = 300.0;
const PANEL_HEIGHT: f64 = 210.0;
const PANEL_STEP: f64 = 385.0;
const LEGEND_STEP: f64 = 200.0;

/// Time shown before the step, ms.
const LEAD_MS: f64 = 4.0;

/// Time shown after the step, ms.
const END_MS: f64 = 20.0;

/// The vertical range, over the thrust before the step.
const RANGE: (f64, f64) = (0.9, 1.5);

const X_TICKS: [f64; 6] = [0.0, 4.0, 8.0, 12.0, 16.0, 20.0];
const Y_TICKS: [f64; 7] = [0.9, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5];

const STEADY: Style = Style {
    color: SECONDARY,
    dash: "6 4",
};
const DYNAMIC: Style = Style::solid(COLORS[0]);

/// One rotor's step: its thrust over the hover's.
fn step_panel(vehicle: &str, step: &Step, left: f64) -> String {
    let panel = Panel {
        left,
        top: TOP,
        width: PANEL_WIDTH,
        height: PANEL_HEIGHT,
        x: (-LEAD_MS, END_MS),
        y: RANGE,
    };
    let after = step.after_n / step.before_n;
    let steady = [(-LEAD_MS, 1.0), (0.0, 1.0), (0.0, after), (END_MS, after)];
    let dynamic: Vec<(f64, f64)> = [(-LEAD_MS, 1.0), (0.0, 1.0)]
        .into_iter()
        .chain(
            step.samples
                .iter()
                .map(|sample| (1e3 * sample.time_s, sample.thrust_n / step.before_n)),
        )
        .collect();
    let title = format!(
        "<text x=\"{left:.1}\" y=\"{:.1}\" fill=\"{TEXT}\">{vehicle}</text>\n",
        TOP - 12.0
    );
    let axes = panel.axes(&Axes {
        label: "Time after the step (ms)",
        x_ticks: &X_TICKS,
        y_ticks: &Y_TICKS,
        decimals: (0, 1),
    });
    [
        title,
        axes,
        panel.line(&steady, STEADY),
        panel.line(&dynamic, DYNAMIC),
    ]
    .concat()
}

/// The thrust after the plotted step, a panel for each rotor.
#[must_use]
pub fn svg(study: &DynamicInflowStudy) -> String {
    let panels = (0_u32..).zip(&study.rotors).map(|(index, rotor)| {
        let left = LEFT + PANEL_STEP * f64::from(index);
        step_panel(rotor.vehicle, &rotor.step, left)
    });
    let key = legend(
        &[("Tier 3", STEADY), ("Dynamic inflow", DYNAMIC)],
        LEFT,
        LEGEND_STEP,
    );
    let body: String = [key].into_iter().chain(panels).collect();
    Figure {
        size: (WIDTH, HEIGHT),
        description: "Thrust over the hover thrust after a 10 % step in rotor speed: tier 3 jumps \
                      to its new value, and with dynamic inflow the thrust overshoots and settles \
                      to it within about 15 ms",
        y_label: Some(("Thrust / hover thrust", TOP + 0.5 * PANEL_HEIGHT)),
    }
    .svg(&body)
}
