//! The report as Markdown with its plots, byte for byte the same on every platform: every number
//! is written with a fixed count of decimals.

use super::climb::Climb;
use super::drag::{Drag, MEASURED, Measured};
use super::steps::{Response, Steps};
use super::{MultirotorStudy, plots, rows};

/// The rotor drag, per mass and airspeed, that Faessler, Franchi and Scaramuzza (2018) identified
/// in flight on a 610 g quadrotor with six-inch propellers, body drag included, 1/s: the least
/// and the greatest.
const IDENTIFIED_1_S: (f64, f64) = (0.236, 0.544);

const fn verdict(passed: bool) -> &'static str {
    if passed { "pass" } else { "FAIL" }
}

/// `text` kept on one line by the browser.
fn unbroken(text: &str) -> String {
    text.replace(' ', "\u{a0}")
}

/// The pass/fail table.
fn checks_table(study: &MultirotorStudy) -> String {
    let lines = rows(study).into_iter().map(|row| {
        format!(
            "| {} | {} | {} | {} | {} | {} |\n",
            row.topic,
            row.vehicle,
            row.check,
            unbroken(&row.result),
            unbroken(&row.limit),
            verdict(row.passed)
        )
    });
    let head =
        "| Topic | Vehicle | Check | Result | Limit | Verdict |\n|---|---|---|---:|---:|---|\n";
    [head.to_owned()].into_iter().chain(lines).collect()
}

/// The verdicts of the studies of single models.
fn models_table(study: &MultirotorStudy) -> String {
    let lines = study.models.iter().map(|model| {
        format!(
            "| [{}]({}) | {} | {} |\n",
            model.name,
            model.page,
            model.about,
            verdict(model.passed)
        )
    });
    ["| Study | What it checks | Verdict |\n|---|---|---|\n".to_owned()]
        .into_iter()
        .chain(lines)
        .collect()
}

/// Each rotor's power and momentum theory's, and the thrust at the hover's speed, at whole
/// meters per second.
fn climb_table(climbs: &[Climb]) -> String {
    let head = "| Vehicle | Climb (m/s) | Rotor speed (rad/s) | Power (W) | Least power, \
                Eq. (MR-2) (W) | Ratio | \
                Thrust if held at hover speed, over hover's |\n\
                |---|---:|---:|---:|---:|---:|---:|\n";
    let lines = climbs.iter().flat_map(|climb| {
        let share = climb
            .points
            .first()
            .map_or(f64::NAN, |point| point.held_thrust_n);
        climb.points.iter().step_by(2).map(move |point| {
            format!(
                "| {} | {:.0} | {:.1} | {:.2} | {:.2} | {:.3} | {:.3} |\n",
                climb.vehicle,
                point.climb_m_s,
                point.speed_rad_s,
                point.power_w,
                point.ideal_w,
                point.power_w / point.ideal_w,
                point.held_thrust_n / share
            )
        })
    });
    [head.to_owned()].into_iter().chain(lines).collect()
}

/// One of the measured points beside each vehicle's rotor at its speed.
fn drag_line(index: usize, point: &Measured, drags: &[Drag]) -> String {
    let ours: Vec<String> = drags
        .iter()
        .filter_map(|drag| drag.at_measured_n.get(index))
        .map(|newtons| format!("{newtons:.3} N"))
        .collect();
    format!(
        "| {:.0} rpm | {:.3} N | ± {:.3} N | {} |\n",
        point.rpm,
        point.drag_n(),
        point.per_degree_n(),
        ours.join(" | ")
    )
}

fn drag_table(drags: &[Drag]) -> String {
    let vehicles: Vec<&str> = drags.iter().map(|drag| drag.vehicle).collect();
    let rule = "---:|".repeat(drags.len());
    let lines = MEASURED
        .iter()
        .enumerate()
        .map(|(index, point)| drag_line(index, point, drags));
    [format!(
        "| Rotor speed | NASA, 3DR SOLO rotor | 1° of alignment | {} |\n\
         |---:|---:|---:|{rule}\n",
        vehicles.join(" | ")
    )]
    .into_iter()
    .chain(lines)
    .collect()
}

fn step_line(vehicle: &str, response: &Response) -> String {
    let rise = response
        .rise_s
        .map_or_else(|| "never".to_owned(), |rise| format!("{:.0}", 1e3 * rise));
    let paper = response
        .paper_overshoot()
        .map_or_else(|| "–".to_owned(), |paper| format!("{:.1} %", 100.0 * paper));
    format!(
        "| {vehicle} | {}, {} | {rise} | {:.1} % | {paper} | {:.3} | {} |\n",
        unbroken(response.step.name),
        unbroken(response.step.shown),
        100.0 * response.overshoot,
        response.end,
        verdict(response.passed())
    )
}

fn steps_table(steps: &[Steps]) -> String {
    let head = "| Vehicle | Step | Rise (ms) | Overshoot | On paper, Eq. (MR-3) | \
                End / step | Verdict |\n|---|---|---:|---:|---:|---:|---|\n";
    let lines = steps.iter().flat_map(|one| {
        one.responses
            .iter()
            .map(|response| step_line(one.vehicle, response))
    });
    [head.to_owned()].into_iter().chain(lines).collect()
}

/// What this rotor's drag is of the measured one's, in words.
fn drag_ratios(drags: &[Drag]) -> String {
    let each: Vec<String> = drags
        .iter()
        .map(|drag| {
            let (least, most) = drag.over_measured();
            format!("{} {least:.2} to {most:.2}", drag.vehicle)
        })
        .collect();
    each.join(", ")
}

fn drag_coefficients(drags: &[Drag]) -> String {
    let each: Vec<String> = drags
        .iter()
        .map(|drag| format!("{} {:.3} 1/s", drag.vehicle, drag.per_mass_1_s))
        .collect();
    each.join(", ")
}

/// The roll rate's overshoot of each vehicle, in words.
fn rate_overshoots(steps: &[Steps]) -> String {
    let each: Vec<String> = steps
        .iter()
        .filter_map(|one| {
            let roll = one.responses.first()?;
            Some(format!("{} {:.1} %", one.vehicle, 100.0 * roll.overshoot))
        })
        .collect();
    each.join(", ")
}

/// The known gaps, each with its size.
fn gaps_table(study: &MultirotorStudy) -> String {
    let (least, most) = IDENTIFIED_1_S;
    format!(
        "| Gap | Size |\n|---|---|\n\
         | Rotor drag beside NASA's measurements of another 10-inch rotor. The measured drag \
         grows faster with rotor speed than the model's. | Model over measured: {} |\n\
         | Rotor drag per mass and airspeed, beside what flights of a 610 g quadrotor gave, \
         {least:.2} to {most:.2} 1/s with its body's drag. | {} |\n\
         | Bare steps of roll and pitch rate overshoot on the published gains, which are made to \
         be driven by the attitude loop. | Roll rate: {} |\n\
         | Endurance is computed at the hover's power, held constant, and Holybro's figure is \
         rounded. Only the X500's is checked. | {:.1} min for ~{:.0} min |\n\
         | The Crazyflie's blades are not described, so its induced velocity, climb and rotor \
         drag are not checked. | 3 of 7 topics |\n\
         | No flight log is compared: climb power, step responses and the roll at full thrust \
         have only theory beside them. | Not measured |\n\
         | Descent is not checked. The rotor models flag the vortex-ring state and do not model \
         it. | Not measured |\n\
         | Vehicles fly at tier 0 here. The example flies one mission at all four tiers under \
         [Rotor fidelity tiers](../models/rotor-tiers.md#one-mission-at-every-tier). \
         | Compared there |\n",
        drag_ratios(&study.drags),
        drag_coefficients(&study.drags),
        rate_overshoots(&study.steps),
        study.endurance.minutes,
        super::endurance::PUBLISHED_MIN,
    )
}

/// The report as Markdown, with its plots, as `mjk validate --suite multirotor` prints it and the
/// book includes it.
#[must_use]
pub fn markdown(study: &MultirotorStudy) -> String {
    let lines = rows(study);
    let held = lines.iter().filter(|row| row.passed).count();
    let models = study.models.iter().filter(|model| model.passed).count();
    [
        format!(
            "**{held} of {} checks and {models} of {} model studies pass.**\n\n",
            lines.len(),
            study.models.len()
        ),
        checks_table(study),
        "\n### Studies of the single models\n\nThe report runs these again. Each has its own \
         page, with its limits and results.\n\n"
            .to_owned(),
        models_table(study),
        "\n### Climb\n\n".to_owned(),
        plots::climb(&study.climbs),
        "\n".to_owned(),
        climb_table(&study.climbs),
        "\n### Rotor drag\n\n".to_owned(),
        plots::drag(&study.drags),
        "\nBeside NASA's measurements at 6.1 m/s, which no check judges:\n\n".to_owned(),
        drag_table(&study.drags),
        "\n### Step responses\n\nThe rise is from 10 % to 90 % of the step.\n\n".to_owned(),
        plots::steps(&study.steps),
        "\n".to_owned(),
        steps_table(&study.steps),
        "\n### Known gaps\n\n".to_owned(),
        gaps_table(study),
    ]
    .concat()
}
