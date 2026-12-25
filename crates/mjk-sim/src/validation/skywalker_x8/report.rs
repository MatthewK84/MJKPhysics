//! The Skywalker X8 study as Markdown, byte for byte the same on every platform: every number is
//! written with a fixed count of decimals.

use super::{
    ANGLE_LIMIT_DEG, COEFFICIENT_LIMIT, COEFFICIENTS, CoefficientCheck, Entry, INPUTS, POLE_SHARE,
    Pole, ROWS, SkywalkerStudy, SteadyFlight, THROTTLE_LIMIT_PERCENT, passed,
};

fn verdict(passed: bool) -> &'static str {
    if passed { "Pass" } else { "Fail" }
}

/// `value` with two decimals, and without a sign if they are zeros.
fn number(value: f64) -> String {
    let text = format!("{value:.2}");
    let size = text.trim_start_matches('-');
    if size == "0.00" {
        return size.to_owned();
    }
    text
}

/// The coefficients of both papers.
fn coefficient_table(checks: &[CoefficientCheck]) -> String {
    let head = format!(
        "| Paper | Flight points | {} | Limit | Result |\n|---|---:|{}---:|---|\n",
        COEFFICIENTS.map(|name| format!("`{name}`")).join(" | "),
        "---:|".repeat(COEFFICIENTS.len()),
    );
    let rows = checks.iter().map(|check| {
        let sizes = check.largest.map(|gap| {
            if gap <= COEFFICIENT_LIMIT {
                "rounding".to_owned()
            } else {
                format!("{gap:.1e}")
            }
        });
        format!(
            "| {} | {} | {} | {COEFFICIENT_LIMIT:.0e} | {} |\n",
            check.paper,
            check.points,
            sizes.join(" | "),
            verdict(check.passed()),
        )
    });
    [head].into_iter().chain(rows).collect()
}

/// The steady flight.
fn steady_table(steady: &SteadyFlight) -> String {
    let head = String::from(
        "| | Paper | Engine | Difference | Limit | Result |\n|---|---:|---:|---:|---:|---|\n",
    );
    let rows = steady.values.iter().map(|value| {
        format!(
            "| {} | {} | {} | {} | {} | {} |\n",
            value.name,
            number(value.published),
            number(value.found),
            number(value.found - value.published),
            number(value.limit),
            verdict(value.passed()),
        )
    });
    [head].into_iter().chain(rows).collect()
}

/// A cell of a matrix: the paper's number over the engine's, in italics if it has no limit and in
/// bold if it is beyond it.
fn cell(entry: &Entry) -> String {
    let (theirs, ours) = (number(entry.published), number(entry.found));
    if theirs == ours && ours == "0.00" {
        return "0".to_owned();
    }
    let mark = match (entry.limited, entry.passed()) {
        (false, _) => "*",
        (true, true) => "",
        (true, false) => "**",
    };
    format!("{theirs}<br>{mark}{ours}{mark}")
}

/// A matrix, whose rows are the rates of the first states, without those that are only angles.
fn matrix(rows: &[Vec<Entry>], columns: &[&str]) -> String {
    let head = format!(
        "| | {} |\n|---|{}\n",
        columns.join(" | "),
        "---:|".repeat(columns.len())
    );
    let lines = rows.iter().zip(ROWS).take(6).map(|(row, name)| {
        let cells: Vec<String> = row.iter().map(cell).collect();
        format!("| {name}̇ | {} |\n", cells.join(" | "))
    });
    [head].into_iter().chain(lines).collect()
}

/// A pole and its conjugate.
fn complex(re: f64, im: f64) -> String {
    if im == 0.0 {
        return number(re);
    }
    format!("{} ± {}i", number(re), number(im))
}

/// The poles.
fn pole_table(poles: &[Pole]) -> String {
    let head = String::from(
        "| Motion | Paper (1/s) | Engine (1/s) | Difference | Limit | Result |\n\
         |---|---:|---:|---:|---:|---|\n",
    );
    let rows = poles.iter().map(|pole| {
        format!(
            "| {} | {} | {} | {:.1} % | {:.0} % | {} |\n",
            pole.name,
            complex(pole.published.re, pole.published.im),
            complex(pole.found.re, pole.found.im),
            100.0 * pole.gap(),
            100.0 * POLE_SHARE,
            verdict(pole.passed()),
        )
    });
    [head].into_iter().chain(rows).collect()
}

/// The study's page.
#[must_use]
pub fn markdown(study: &SkywalkerStudy) -> String {
    let flight = &study.flight;
    let steady = &flight.steady;
    let (velocity, omega) = (steady.velocity_m_s2, steady.omega_rad_s2);
    format!(
        "**Coefficients.** The largest difference between the engine's coefficients and each \
         paper's equations:\n\n{}\n\
         **Steady flight.** The engine's own trim at the published flight's {:.1} m/s through the \
         air, {:.1}° below the horizon through air that rises. The limits are {ANGLE_LIMIT_DEG:.1}° \
         and {THROTTLE_LIMIT_PERCENT:.0} % of throttle:\n\n{}\n\
         Put exactly into the published state instead, the engine's aircraft accelerates by \
         ({}, {}, {}) m/s² and ({}, {}, {}) rad/s², where the paper's is steady.\n\n\
         **Linear model.** Each cell has the paper's number above the engine's. First the effect of \
         the states:\n\n{}\n\
         and of the controls and the wind, the throttle's in italics because they have no limit:\n\n{}\n\
         **Poles.**\n\n{}\n\
         Everything with a limit is within it: {}.\n",
        coefficient_table(&study.coefficients),
        steady.airspeed_m_s,
        -steady.climb_deg,
        steady_table(steady),
        number(velocity.x),
        number(velocity.y),
        number(velocity.z),
        number(omega.x),
        number(omega.y),
        number(omega.z),
        matrix(&flight.a, &ROWS),
        matrix(&flight.b, &INPUTS),
        pole_table(&flight.poles),
        verdict(passed(study)),
    )
}
