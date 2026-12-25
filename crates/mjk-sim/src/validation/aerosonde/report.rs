//! The Aerosonde study as Markdown with a plot, byte for byte the same on every platform: every
//! number is written with a fixed count of digits.

use super::{AerosondeStudy, DoubletCheck, FlightCheck, LIMIT, SAMPLE_S, YawDamper, passed};
use crate::validation::plot::{Axes, COLORS, Figure, Panel, Style, TEXT, legend, measured_key};

const WIDTH: f64 = 780.0;
const LEFT: f64 = 60.0;
const PANEL_WIDTH: f64 = 690.0;
const PANEL_HEIGHT: f64 = 120.0;
const FIRST_TOP: f64 = 60.0;
const PANEL_STEP: f64 = 195.0;

/// The states between two marks of the reference in the plot.
const MARK_EVERY: usize = 3;

/// Each doublet's panel: its title, the place of the rate it shows among the state's numbers,
/// and the ticks, whose ends are the panel's.
const PANELS: [(&str, usize, [f64; 5]); 3] = [
    (
        "Elevator: pitch rate (°/s)",
        4,
        [-10.0, -5.0, 0.0, 5.0, 10.0],
    ),
    (
        "Aileron: roll rate (°/s)",
        3,
        [-20.0, -10.0, 0.0, 10.0, 20.0],
    ),
    ("Rudder: yaw rate (°/s)", 5, [-20.0, -10.0, 0.0, 10.0, 20.0]),
];

fn verdict(passed: bool) -> &'static str {
    if passed { "Pass" } else { "Fail" }
}

/// The steady flights, by the reference's numbers.
fn trim_table(checks: &[FlightCheck]) -> String {
    let head = String::from(
        "| Flight | Airspeed (m/s) | Climb (°) | Turn radius (m) | Angle of attack (°) | Roll (°) \
         | Elevator (°) | Aileron (°) | Rudder (°) | Throttle (%) |\n\
         |---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
    );
    let rows = checks.iter().map(|check| {
        let own = &check.reference;
        let [u, _, w, _, _, _, roll, _] = own.state;
        let [elevator, aileron, rudder, throttle] = own.controls;
        let radius = own.turn_radius_m.map(|radius| format!("{radius:.0}"));
        format!(
            "| {} | {:.0} | {:.0} | {} | {:.2} | {:.2} | {:.2} | {:.2} | {:.2} | {:.1} |\n",
            own.name,
            own.airspeed_m_s,
            own.climb_deg,
            radius.as_deref().unwrap_or("straight"),
            libm::atan2(w, u).to_degrees(),
            roll.to_degrees(),
            elevator.to_degrees(),
            aileron.to_degrees(),
            rudder.to_degrees(),
            100.0 * throttle,
        )
    });
    [head].into_iter().chain(rows).collect()
}

/// The largest differences in steady flight.
fn gap_table(checks: &[FlightCheck]) -> String {
    let head = String::from(
        "| Flight | State | Controls | `A` | `B` | Eigenvalues | Limit | Result |\n\
         |---|---:|---:|---:|---:|---:|---:|---|\n",
    );
    let rows = checks.iter().map(|check| {
        format!(
            "| {} | {:.0e} | {:.0e} | {:.0e} | {:.0e} | {:.0e} | {LIMIT:.0e} | {} |\n",
            check.reference.name,
            check.state,
            check.controls,
            check.a,
            check.b,
            check.eigenvalues,
            verdict(check.passed()),
        )
    });
    [head].into_iter().chain(rows).collect()
}

/// The yaw damper's two numbers beside the textbook's.
fn yaw_damper_table(found: &YawDamper) -> String {
    let (printed, half) = (YawDamper::PRINTED, YawDamper::ROUNDING);
    format!(
        "| Number | Textbook | Engine | Limit |\n\
         |---|---:|---:|---:|\n\
         | Gain from yaw rate to rudder (s) | {:.3} | {:.4} | ±{:.4} |\n\
         | Pole of the washout (rad/s) | {:.2} | {:.3} | ±{:.3} |\n",
        printed.gain_s,
        found.gain_s,
        half.gain_s,
        printed.washout_rad_s,
        found.washout_rad_s,
        half.washout_rad_s,
    )
}

/// The largest differences through the doublets.
fn doublet_table(checks: &[DoubletCheck]) -> String {
    let head = String::from(
        "| Control | Moved by (°) | Velocities | Rates | Angles | Limit | Result |\n\
         |---|---:|---:|---:|---:|---:|---|\n",
    );
    let rows = checks.iter().map(|check| {
        let [velocities, rates, angles] = check.gaps();
        format!(
            "| {} | ±{:.1} | {velocities:.0e} | {rates:.0e} | {angles:.0e} | {LIMIT:.0e} | {} |\n",
            check.reference.name,
            check.reference.size_rad.to_degrees(),
            verdict(check.passed()),
        )
    });
    [head].into_iter().chain(rows).collect()
}

/// One doublet's panel: the engine's line and the reference's marks.
fn panel(row: f64, check: &DoubletCheck, (title, place, ticks): (&str, usize, [f64; 5])) -> String {
    let top = FIRST_TOP + PANEL_STEP * row;
    let [low, .., high] = ticks;
    let area = Panel {
        left: LEFT,
        top,
        width: PANEL_WIDTH,
        height: PANEL_HEIGHT,
        x: (0.0, 10.0),
        y: (low, high),
    };
    let points = |states: &[[f64; 8]]| -> Vec<(f64, f64)> {
        let rates = states.iter().filter_map(|state| state.get(place));
        (0_u32..)
            .zip(rates)
            .map(|(index, rate)| (SAMPLE_S * f64::from(index), rate.to_degrees()))
            .collect()
    };
    let heading = format!(
        "<text x=\"{LEFT:.1}\" y=\"{:.1}\" fill=\"{TEXT}\">{title}</text>\n",
        top - 8.0
    );
    let axes = area.axes(&Axes {
        label: "Time (s)",
        x_ticks: &[0.0, 2.0, 4.0, 6.0, 8.0, 10.0],
        y_ticks: &ticks,
        decimals: (0, 0),
    });
    let line = area.line(&points(&check.states), Style::solid(engine_color()));
    let marks = points(&check.reference.states);
    let marks = marks.iter().step_by(MARK_EVERY);
    let marks: String = marks.map(|point| area.measured(*point, 0.0)).collect();
    [heading, axes, line, marks].concat()
}

/// The color of the engine's lines.
fn engine_color() -> &'static str {
    COLORS.first().copied().unwrap_or(TEXT)
}

/// The rate each doublet mainly excites: the engine's over time, with the reference's marks.
#[must_use]
pub fn doublets_svg(study: &AerosondeStudy) -> String {
    let key = [
        legend(&[("Engine", Style::solid(engine_color()))], LEFT, 0.0),
        measured_key("Reference", LEFT + 100.0),
    ];
    let checks = (0_u32..).zip(&study.doublets).zip(PANELS);
    let panels = checks.map(|((row, check), own)| panel(f64::from(row), check, own));
    let body: String = key.into_iter().chain(panels).collect();
    Figure {
        size: (WIDTH, 620.0),
        description: "Pitch, roll and yaw rate over time after a doublet of the elevator, the \
                      aileron and the rudder; the engine's lines pass through the reference's marks",
        y_label: None,
    }
    .svg(&body)
}

/// The study's page.
#[must_use]
pub fn markdown(study: &AerosondeStudy) -> String {
    format!(
        "**The steady flights,** by the reference's numbers:\n\n{}\n\
         **Trim, linear model and eigenvalues.** The largest difference between the engine and the \
         reference, as a share of the reference's number:\n\n{}\n\
         **The textbook's own numbers.** A yaw damper for the level flight, by the textbook's formulas \
         from the engine's linear model:\n\n{}\n\
         **Doublets.** From the level flight, each control is held above its trim from 1 s to 2 s \
         and as far below it to 3 s. The largest difference over 10 s, as a share of the largest \
         motion of its kind:\n\n{}\n{}\n\
         Every number is within its limit: {}.\n",
        trim_table(&study.flights),
        gap_table(&study.flights),
        yaw_damper_table(&study.yaw_damper),
        doublet_table(&study.doublets),
        doublets_svg(study),
        verdict(passed(study)),
    )
}
