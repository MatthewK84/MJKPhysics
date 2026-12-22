//! The report's plots: climb power, rotor drag and step responses. A vehicle keeps its color
//! across them.

use super::climb::{Climb, MAX_CLIMB_M_S};
use super::drag::{Drag, MEASURED};
use super::steps::{Response, Steps};
use crate::validation::flight_control;
use crate::validation::plot::{
    Axes, COLORS, Figure, Panel, SECONDARY, Style, TEXT, legend, measured_key,
};

const WIDTH: f64 = 750.0;
const LEFT: f64 = 64.0;
const TOP: f64 = 50.0;
const PANEL_WIDTH: f64 = 300.0;
const PANEL_STEP: f64 = 368.0;
const PANEL_HEIGHT: f64 = 190.0;

/// The row a second row of panels starts at.
const SECOND_ROW: f64 = 300.0;

/// Momentum theory's lines and the loops on paper.
const REFERENCE: Style = Style {
    color: SECONDARY,
    dash: "6 4",
};

/// The points of a step's line, at most: one per pixel or fewer.
const STEP_POINTS: usize = 200;

/// The line of `vehicle`.
fn style(vehicle: &str) -> Style {
    let [example, crazyflie, x500, ..] = COLORS;
    Style::solid(match vehicle {
        "Example" => example,
        "Crazyflie" => crazyflie,
        "X500" => x500,
        _ => TEXT,
    })
}

/// The panel in `column` whose top is at `top`, over `x` from zero and `y`.
fn panel(column: u32, top: f64, x: (f64, f64), y: (f64, f64)) -> Panel {
    Panel {
        left: LEFT + PANEL_STEP * f64::from(column),
        top,
        width: PANEL_WIDTH,
        height: PANEL_HEIGHT,
        x,
        y,
    }
}

/// One rotor's power against climb speed, with momentum theory's.
fn climb_panel(column: u32, climb: &Climb) -> String {
    let most_w = climb
        .points
        .iter()
        .map(|point| point.power_w)
        .fold(0.0, f64::max);
    // Four ticks of the least multiple of 10 W that hold the largest power.
    let tick_w = 10.0 * libm::ceil(most_w / 40.0);
    let ticks: Vec<f64> = (0_u32..5).map(|index| tick_w * f64::from(index)).collect();
    let area = panel(column, TOP, (0.0, MAX_CLIMB_M_S), (0.0, 4.0 * tick_w));
    let (ideal, drawn): (Vec<_>, Vec<_>) = climb
        .points
        .iter()
        .map(|point| {
            let speed = point.climb_m_s;
            ((speed, point.ideal_w), (speed, point.power_w))
        })
        .unzip();
    let label = format!("{}: climb speed (m/s)", climb.vehicle);
    [
        area.axes(&Axes {
            label: &label,
            x_ticks: &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0],
            y_ticks: &ticks,
            decimals: (0, 0),
        }),
        area.line(&ideal, REFERENCE),
        area.line(&drawn, style(climb.vehicle)),
    ]
    .concat()
}

/// The power of one rotor carrying its share of the weight against climb speed.
pub(super) fn climb(climbs: &[Climb]) -> String {
    let panels: String = (0_u32..)
        .zip(climbs)
        .map(|(column, one)| climb_panel(column, one))
        .collect();
    let key = legend(
        &[
            ("Example", style("Example")),
            ("X500", style("X500")),
            ("Momentum theory", REFERENCE),
        ],
        LEFT,
        150.0,
    );
    Figure {
        size: (WIDTH, 285.0),
        description: "Power of one rotor against climb speed for the example and the X500, each \
                      above momentum theory's least",
        y_label: "Shaft power of one rotor (W)",
        y_label_row: TOP + 0.5 * PANEL_HEIGHT,
    }
    .svg(&[key, panels].concat())
}

/// The drag against airspeed at the hover speed.
fn drag_by_airspeed(drags: &[Drag]) -> String {
    let area = panel(0, TOP, (0.0, 5.0), (0.0, 0.2));
    let axes = area.axes(&Axes {
        label: "At hover speed: airspeed (m/s)",
        x_ticks: &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0],
        y_ticks: &[0.0, 0.05, 0.1, 0.15, 0.2],
        decimals: (0, 2),
    });
    let lines = drags.iter().map(|drag| {
        let points: Vec<(f64, f64)> = drag
            .points
            .iter()
            .map(|point| (point.edgewise_m_s, point.loads.h_force_n))
            .collect();
        area.line(&points, style(drag.vehicle))
    });
    [axes].into_iter().chain(lines).collect()
}

/// The drag against rotor speed at the airspeed NASA measured at, with the measured points; each
/// bar is one degree of misalignment.
fn drag_by_rotor_speed(drags: &[Drag]) -> String {
    let area = panel(1, TOP, (4500.0, 7000.0), (0.0, 0.6));
    let axes = area.axes(&Axes {
        label: "At 6.1 m/s: rotor speed (rpm)",
        x_ticks: &[4500.0, 5000.0, 5500.0, 6000.0, 6500.0, 7000.0],
        y_ticks: &[0.0, 0.2, 0.4, 0.6],
        decimals: (0, 1),
    });
    let lines = drags.iter().map(|drag| {
        let points: Vec<(f64, f64)> = MEASURED
            .iter()
            .zip(&drag.at_measured_n)
            .map(|(point, ours)| (point.rpm, *ours))
            .collect();
        area.line(&points, style(drag.vehicle))
    });
    let measured = MEASURED
        .iter()
        .map(|point| area.measured((point.rpm, point.drag_n()), point.per_degree_n()));
    [axes].into_iter().chain(lines).chain(measured).collect()
}

/// Rotor drag against airspeed and against rotor speed.
pub(super) fn drag(drags: &[Drag]) -> String {
    let vehicles = [("Example", style("Example")), ("X500", style("X500"))];
    let body = [
        legend(&vehicles, LEFT, 150.0),
        measured_key("NASA, 3DR SOLO rotor, ± 1° of alignment", LEFT + 300.0),
        drag_by_airspeed(drags),
        drag_by_rotor_speed(drags),
    ];
    Figure {
        size: (WIDTH, 285.0),
        description: "Drag of one rotor against airspeed, close to a line, and against rotor \
                      speed beside NASA's measurements of another rotor, which rise faster",
        y_label: "Rotor drag (N)",
        y_label_row: TOP + 0.5 * PANEL_HEIGHT,
    }
    .svg(&body.concat())
}

/// `samples`, one per millisecond, thinned for a line.
fn thinned(samples: &[f64]) -> Vec<(f64, f64)> {
    let every = samples.len().div_ceil(STEP_POINTS).max(1);
    (1_u32..)
        .zip(samples)
        .map(|(ms, value)| (f64::from(ms) / 1000.0, *value))
        .step_by(every)
        .collect()
}

/// Every vehicle's response to one step, with the paper loop's of a rate step.
fn step_panel(place: (u32, f64), response: flight_control::Response, steps: &[Steps]) -> String {
    let found: Vec<(&'static str, &Response)> = steps
        .iter()
        .filter_map(|one| {
            let flown = one
                .responses
                .iter()
                .find(|flown| flown.step.response == response)?;
            Some((one.vehicle, flown))
        })
        .collect();
    let Some((_, first)) = found.first() else {
        return String::new();
    };
    let watched_s = f64::from(super::steps::watched_ms(first.step.tested())) / 1000.0;
    let area = panel(place.0, place.1, (0.0, watched_s), (0.0, 1.5));
    let ticks: Vec<f64> = (0_u32..=5)
        .map(|index| 0.2 * f64::from(index) * watched_s)
        .collect();
    let label = format!("{}: time (s)", first.step.name);
    let axes = area.axes(&Axes {
        label: &label,
        x_ticks: &ticks,
        y_ticks: &[0.0, 0.5, 1.0, 1.5],
        decimals: (1, 1),
    });
    let papers = found.iter().filter_map(|(_, flown)| {
        let paper = flown.paper.as_ref()?;
        Some(area.line(&thinned(paper), REFERENCE))
    });
    let flights = found
        .iter()
        .map(|(vehicle, flown)| area.line(&thinned(&flown.samples), style(vehicle)));
    [axes].into_iter().chain(flights).chain(papers).collect()
}

/// Four of the steps, one of each loop, as fractions of the step.
pub(super) fn steps(steps: &[Steps]) -> String {
    use flight_control::Response::{North, NorthSpeed, Roll, RollRate};
    let body = [
        legend(
            &[
                ("Crazyflie", style("Crazyflie")),
                ("X500", style("X500")),
                ("The loop on paper", REFERENCE),
            ],
            LEFT,
            150.0,
        ),
        step_panel((0, TOP), RollRate, steps),
        step_panel((1, TOP), Roll, steps),
        step_panel((0, SECOND_ROW), NorthSpeed, steps),
        step_panel((1, SECOND_ROW), North, steps),
    ];
    Figure {
        size: (WIDTH, 535.0),
        description: "Responses of the Crazyflie and the X500 to steps of roll rate, roll, north \
                      speed and north position, as fractions of the step",
        y_label: "Response / step",
        y_label_row: 0.5 * (TOP + SECOND_ROW + PANEL_HEIGHT),
    }
    .svg(&body.concat())
}
