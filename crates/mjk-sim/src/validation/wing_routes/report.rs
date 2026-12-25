//! The fixed-wing routes study as Markdown with two plots, byte for byte the same on every
//! platform: every number is written with a fixed count of decimals.

use super::{
    Aircraft, HEIGHT_LIMIT_M, RECTANGLE_M, RouteFlight, SETTLED_M_S, SPEED_STEPS, Sample,
    WingRoutesStudy, passed,
};
use crate::validation::plot::{Axes, COLORS, Figure, Panel, SECONDARY, Style, TEXT, legend};

const WIDTH: f64 = 780.0;
const LEFT: f64 = 60.0;
const PANEL_WIDTH: f64 = 690.0;
const PANEL_HEIGHT: f64 = 140.0;
const FIRST_TOP: f64 = 60.0;
const PANEL_STEP: f64 = 215.0;
const LEGEND_STEP: f64 = 140.0;

/// Samples between the points of a plotted line.
const PLOT_EVERY: usize = 30;

/// A panel's title, its height among the panels, and what it spans.
struct Frame<'a> {
    title: &'a str,
    row: f64,
    end_s: f64,
    tick_s: f64,
    y: (f64, f64),
    y_ticks: &'a [f64],
    decimals: usize,
}

/// A panel's lines: the points of each and how it is drawn.
type Lines = Vec<(Vec<(f64, f64)>, Style)>;

fn verdict(passed: bool) -> &'static str {
    if passed { "Pass" } else { "Fail" }
}

/// How the first or the second line of a panel is drawn.
fn style(index: usize) -> Style {
    let color = COLORS.get(index).copied().unwrap_or(TEXT);
    let dash = if index == 0 { "" } else { "6 4" };
    Style { color, dash }
}

/// The rectangle: each aircraft both ways round.
fn rectangle_table(study: &WingRoutesStudy) -> String {
    let ways = ["right", "left"].into_iter().cycle();
    let rows = study.rectangles.iter().zip(ways).map(|(flight, way)| {
        format!(
            "| {} | {way} | {:.2} (≤ {:.1}) | {:+.2} | {:.2} (≤ {HEIGHT_LIMIT_M:.1}) | {:.2} | {} |\n",
            flight.aircraft.name(),
            flight.side_m(),
            flight.aircraft.side_limit_m(),
            flight.straight_m(),
            flight.height_m(),
            flight.airspeed_m_s(),
            verdict(flight.rectangle_passed()),
        )
    });
    let head = String::from(
        "| Aircraft | Turning | Farthest to the side (m) | At the end of the first leg, + right (m) \
         | Largest height error (m) | Largest airspeed error (m/s) | Result |\n\
         |---|---|---:|---:|---:|---:|---|\n",
    );
    [head].into_iter().chain(rows).collect()
}

/// The changes of airspeed.
fn speeds_table(study: &WingRoutesStudy) -> String {
    let rows = study.speeds.iter().map(|flight| {
        let speed = flight.aircraft.airspeed_m_s();
        let asked = SPEED_STEPS.map(|(share, _)| format!("{:.1}", share * speed));
        let settling = flight.settling_s();
        let settled: Vec<String> = settling.iter().map(|time| format!("{time:.1}")).collect();
        format!(
            "| {} | {} | {} | {:.2} (≤ {HEIGHT_LIMIT_M:.1}) | {} |\n",
            flight.aircraft.name(),
            asked.join(", "),
            settled.join(", "),
            flight.height_m(),
            verdict(flight.speeds_passed()),
        )
    });
    let head = format!(
        "| Aircraft | Airspeeds (m/s) | Within {SETTLED_M_S:.1} m/s of each new one after (s) | \
         Largest height error (m) | Result |\n|---|---|---|---:|---|\n"
    );
    [head].into_iter().chain(rows).collect()
}

/// The study as Markdown, with its plots, as `mjk validate wing-routes` prints it and the book
/// includes it.
#[must_use]
pub fn markdown(study: &WingRoutesStudy) -> String {
    let (length, width) = RECTANGLE_M;
    format!(
        "Around a rectangle of {length:.0} m by {width:.0} m in calm air, corners included:\n\n\
         {}\n\
         {}\n\
         Straight on at three airspeeds in turn:\n\n\
         {}\n\
         {}\n\
         Every flight keeps its limits: {}. Each limit is a little above what these flights \
         measure, so a change for the worse fails; none comes from a requirement.\n",
        rectangle_table(study),
        rectangle_svg(study),
        speeds_table(study),
        speeds_svg(study),
        verdict(passed(study)),
    )
}

/// The points of `value` over `flight`, against time.
fn points(flight: &RouteFlight, value: impl Fn(&Sample) -> f64) -> Vec<(f64, f64)> {
    let some = flight.samples.iter().step_by(PLOT_EVERY);
    some.map(|sample| (sample.time_s, value(sample))).collect()
}

/// When `flight` ends, s.
fn end_s(flight: &RouteFlight) -> f64 {
    flight.samples.last().map_or(1.0, |sample| sample.time_s)
}

/// One panel with its title, axes and lines.
fn panel(frame: &Frame<'_>, lines: &Lines) -> String {
    let top = FIRST_TOP + PANEL_STEP * frame.row;
    let area = Panel {
        left: LEFT,
        top,
        width: PANEL_WIDTH,
        height: PANEL_HEIGHT,
        x: (0.0, frame.end_s),
        y: frame.y,
    };
    let title = format!(
        "<text x=\"{LEFT:.1}\" y=\"{:.1}\" fill=\"{TEXT}\">{}</text>\n",
        top - 8.0,
        frame.title
    );
    let ticks: Vec<f64> = (0_u32..20)
        .map(|index| frame.tick_s * f64::from(index))
        .take_while(|value| *value <= frame.end_s)
        .collect();
    let axes = area.axes(&Axes {
        label: "Time (s)",
        x_ticks: &ticks,
        y_ticks: frame.y_ticks,
        decimals: (0, frame.decimals),
    });
    let drawn = lines
        .iter()
        .map(|(points, style)| area.line(points, *style));
    [title, axes].into_iter().chain(drawn).collect()
}

/// The distance to the side around the rectangle: a panel for each aircraft, a line for each way.
#[must_use]
pub fn rectangle_svg(study: &WingRoutesStudy) -> String {
    let panels = (0_u32..).zip(Aircraft::ALL).map(|(row, aircraft)| {
        let own = || {
            let flights = study.rectangles.iter();
            flights.filter(|flight| flight.aircraft == aircraft)
        };
        let lines = own().enumerate();
        let title = format!("{}: distance right of the route (m)", aircraft.name());
        let frame = Frame {
            title: &title,
            row: f64::from(row),
            end_s: own().map(end_s).fold(0.0, f64::max),
            tick_s: 20.0,
            y: (-3.0, 3.0),
            y_ticks: &[-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0],
            decimals: 0,
        };
        let lines: Lines = lines
            .map(|(index, flight)| (points(flight, |sample| sample.right_m), style(index)))
            .collect();
        panel(&frame, &lines)
    });
    let names = [("Turning right", style(0)), ("Turning left", style(1))];
    let body: String = [legend(&names, LEFT, LEGEND_STEP)]
        .into_iter()
        .chain(panels)
        .collect();
    Figure {
        size: (WIDTH, 470.0),
        description: "Distance to the right of the rectangle over time, for each aircraft \
                      turning right and turning left; the peaks are the corners",
        y_label: None,
    }
    .svg(&body)
}

/// How the airspeed asked for is drawn.
const ASKED: Style = Style {
    color: SECONDARY,
    dash: "1 3",
};

/// A line for each aircraft of `value` while its airspeed changes.
fn changing(study: &WingRoutesStudy, value: impl Fn(&Sample) -> f64) -> Lines {
    let flights = study.speeds.iter().enumerate();
    flights
        .map(|(index, flight)| (points(flight, &value), style(index)))
        .collect()
}

/// The three panels of the changes of airspeed.
fn speed_panels(study: &WingRoutesStudy) -> [String; 3] {
    let frame = |title, row, y, y_ticks, decimals| Frame {
        title,
        row,
        end_s: study.speeds.iter().map(end_s).fold(0.0, f64::max),
        tick_s: 10.0,
        y,
        y_ticks,
        decimals,
    };
    let speeds = [10.0, 15.0, 20.0, 25.0, 30.0];
    let heights = [-0.5, 0.0, 0.5];
    let shares = [0.0, 25.0, 50.0, 75.0, 100.0];
    let speed = frame("Airspeed (m/s)", 0.0, (10.0, 30.0), &speeds, 0);
    let height = frame("Height above the route (m)", 1.0, (-0.5, 0.5), &heights, 1);
    let throttle = frame("Throttle (%)", 2.0, (0.0, 100.0), &shares, 0);
    let flights = study.speeds.iter();
    let asked = flights.map(|flight| (points(flight, |own| own.wanted_m_s), ASKED));
    let flown = changing(study, |own| own.airspeed_m_s);
    let both: Lines = asked.chain(flown).collect();
    [
        panel(&speed, &both),
        panel(&height, &changing(study, |own| own.above_m)),
        panel(&throttle, &changing(study, |own| 100.0 * own.throttle)),
    ]
}

/// The airspeed, height error and throttle while the airspeed asked for changes.
#[must_use]
pub fn speeds_svg(study: &WingRoutesStudy) -> String {
    let [x8, aerosonde] = Aircraft::ALL.map(Aircraft::name);
    let entries = [(x8, style(0)), (aerosonde, style(1)), ("Asked for", ASKED)];
    let body: String = [legend(&entries, LEFT, LEGEND_STEP)]
        .into_iter()
        .chain(speed_panels(study))
        .collect();
    Figure {
        size: (WIDTH, 685.0),
        description: "Airspeed, height above the route and throttle over time while the airspeed \
                      asked for rises by 15% and then falls by a quarter, for each aircraft",
        y_label: None,
    }
    .svg(&body)
}
