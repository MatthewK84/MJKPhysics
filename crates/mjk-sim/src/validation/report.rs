//! The validation report ([#81](https://github.com/MatthewK84/MJKPhysics/issues/81)): every study on
//! one page, each with what decides it, how near it came to its limits, and what it cannot show.
//!
//! A study's own page has all of its numbers. The report has the ones nearest their limits, as
//! [`Finding`]s.

mod findings;

pub use findings::{
    aerosonde, atmosphere, checks, determinism, dynamic_inflow, flight_control, geometric_control,
    inertial_sensors, integrators, multirotor, propeller, rotor_drag, rotor_tiers, skywalker_x8,
    tier_mission, turbulence, wing_routes,
};

/// How a finding ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// Within its limit.
    Pass,
    /// Beyond its limit.
    Fail,
    /// Shown, with no limit to decide it.
    Reported,
}

impl Verdict {
    /// The verdict on something that `passed` or did not.
    #[must_use]
    pub const fn of(passed: bool) -> Self {
        if passed { Self::Pass } else { Self::Fail }
    }

    const fn shown(self) -> &'static str {
        match self {
            Self::Pass => "Pass",
            Self::Fail => "**Fail**",
            Self::Reported => "Reported",
        }
    }
}

/// One line of the report.
#[derive(Clone, Debug, PartialEq)]
pub struct Finding {
    /// What was checked.
    pub what: String,
    /// What came out.
    pub result: String,
    /// The most that passes.
    pub limit: String,
    /// How it ended.
    pub verdict: Verdict,
    /// The result as a share of the limit.
    pub share: f64,
}

impl Finding {
    /// A size held against the most it may be; a size that is not a number fails.
    #[must_use]
    pub fn new(what: &str, size: f64, most: f64, shown: impl Fn(f64) -> String) -> Self {
        Self {
            what: what.to_owned(),
            result: shown(size),
            limit: format!("≤ {}", shown(most)),
            verdict: Verdict::of(size <= most),
            share: if size.is_nan() {
                f64::INFINITY
            } else {
                size / most
            },
        }
    }

    /// A number with no limit.
    #[must_use]
    pub fn reported(what: &str, result: String) -> Self {
        Self {
            what: what.to_owned(),
            result,
            limit: "none".to_owned(),
            verdict: Verdict::Reported,
            share: 0.0,
        }
    }

    /// Something that holds or does not, as `result` tells.
    #[must_use]
    pub fn held(what: &str, result: String, limit: &str, holds: bool) -> Self {
        Self {
            what: what.to_owned(),
            result,
            limit: limit.to_owned(),
            verdict: Verdict::of(holds),
            share: if holds { 0.0 } else { f64::INFINITY },
        }
    }
}

/// The one of `findings` nearest its limit, or farthest beyond it, told as the nearest of `group`.
/// A group with nothing in it has failed.
#[must_use]
pub fn nearest(group: &str, findings: Vec<Finding>) -> Finding {
    let count = findings.len();
    let worst = findings
        .into_iter()
        .max_by(|one, other| one.share.total_cmp(&other.share));
    worst.map_or_else(
        || Finding::held(group, "nothing checked".to_owned(), "at least one", false),
        |worst| Finding {
            what: format!(
                "{group}: {count} checked, nearest its limit: {}",
                worst.what
            ),
            ..worst
        },
    )
}

/// A study's place in the report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// The study's name on the command line.
    pub study: &'static str,
    /// Its title.
    pub title: &'static str,
    /// The page with all of its numbers, from the book's validation pages.
    pub page: &'static str,
    /// What it holds the engine against.
    pub against: &'static str,
    /// What it cannot show.
    pub limitations: &'static [&'static str],
}

/// Every study, in the report's order.
pub const ENTRIES: [Entry; 21] = [
    Entry {
        study: "analytic",
        title: "Equations of motion",
        page: "README.md#analytic-checks",
        against: "Closed-form solutions: free fall, linear drag, torque-free precession, the \
                  intermediate-axis flip, and each integrator's order of convergence.",
        limitations: &[
            "Translation and rotation are checked apart; the whole-vehicle studies couple them.",
            "The flip is held to its period, not to its whole path.",
        ],
    },
    Entry {
        study: "integrators",
        title: "Integrators",
        page: "../models/integrators.md#study-rk4-with-renormalization-against-rkmk4",
        against: "The energy and angular momentum of a tumbling body over 100 s, which should not \
                  change.",
        limitations: &[
            "A comparison of methods, with no limit; the orders of convergence above have limits.",
        ],
    },
    Entry {
        study: "determinism",
        title: "Determinism",
        page: "../determinism.md",
        against: "A replay of the recorded inputs, by the fingerprint of every bit of the state. CI \
                  holds the WebAssembly build to the same page.",
        limitations: &[
            "Only targets with IEEE 754 double precision: x86-64, arm64 and WebAssembly.",
        ],
    },
    Entry {
        study: "atmosphere",
        title: "Atmosphere",
        page: "../models/atmosphere.md#validation",
        against: "The printed tables of the U.S. Standard Atmosphere, 1976, from 0 to 20 km.",
        limitations: &["A standard day in dry air: no weather and no humidity."],
    },
    Entry {
        study: "turbulence",
        title: "Turbulence",
        page: "../models/wind.md#validation",
        against: "The Dryden and von Kármán spectra of MIL-F-8785C, band by band.",
        limitations: &[
            "Held to the specification, not to wind measured outdoors.",
            "The specification was written for piloted airplanes, so its rolling, pitching and \
             yawing gusts are untested for aircraft of a few meters.",
        ],
    },
    Entry {
        study: "motor",
        title: "Motor and speed controller",
        page: "../models/motor.md#validation",
        against: "Closed forms of a DC motor's steady speed, time constant and supply power, and of \
                  the controller's delay and slew.",
        limitations: &[
            "No heating, torque ripple or inductance, and no motor test bench to compare with.",
        ],
    },
    Entry {
        study: "battery",
        title: "Battery",
        page: "../models/battery.md#validation",
        against: "Closed forms of the charge used, the sag and its recovery, and the time to cutoff.",
        limitations: &["One temperature, no aging, and no measured discharge to compare with."],
    },
    Entry {
        study: "propeller",
        title: "Propeller",
        page: "../models/propeller.md#validation",
        against: "UIUC's measurements of the APC Slow Flyer 10×4.7 and of its own DA4002 9×6.75, with \
                  airfoil data chosen before the comparison and nothing fitted.",
        limitations: &[
            "**Known gap.** In the wind tunnel the model loses its thrust sooner than the propellers \
             did: the Slow Flyer beyond an advance ratio of about 0.12, and the DA4002, whose airfoil \
             is published, beyond about 0.75 and at any below about 3500 rpm. The Slow Flyer's static \
             points and trend decide this study, and the other points only show the gap \
             ([#102](https://github.com/MatthewK84/MJKPhysics/issues/102)).",
        ],
    },
    Entry {
        study: "rotor-drag",
        title: "Rotor drag",
        page: "../models/rotor-oblique.md#validation",
        against: "A line through the origin, as identified multirotors show, and the axial solution \
                  at rest.",
        limitations: &[
            "No measured edgewise data exist for a rotor modeled here. Beside another 10-inch rotor \
             in NASA's wind tunnel, the drag grows too slowly with rotor speed.",
        ],
    },
    Entry {
        study: "dynamic-inflow",
        title: "Dynamic inflow",
        page: "../models/rotor-oblique.md#validation",
        against: "The quasi-steady rotor once the flow has settled, and the time constant that \
                  Pitt and Peters' theory gives.",
        limitations: &["Three states with one spread along the blade, and no vortex-ring state."],
    },
    Entry {
        study: "rotor-tiers",
        title: "Rotor model tiers",
        page: "../models/rotor-tiers.md#validation",
        against: "One another, at the hover where the simpler tiers are calibrated.",
        limitations: &["Braking and fast descent are flagged, not predicted, at every tier."],
    },
    Entry {
        study: "body-aero",
        title: "Body drag and ground effect",
        page: "../models/body-aero.md#validation",
        against: "Closed forms: a fall with quadratic drag, terminal speed, and Cheeseman and \
                  Bennett's ground effect.",
        limitations: &["No measured drag or ground effect of the aircraft modeled here."],
    },
    Entry {
        study: "flight-control",
        title: "Cascaded controller",
        page: "../models/flight-control.md#validation",
        against: "Rise times, overshoots and ends set for each loop, on the example quadrotor.",
        limitations: &["Flown on the true state, without sensors or an estimator."],
    },
    Entry {
        study: "geometric-control",
        title: "Geometric controller",
        page: "../models/flight-control.md#the-study-1",
        against: "The cascaded controller on a figure-eight, and recovery from knocks of up to 178°.",
        limitations: &[
            "Flown on the true state, without sensors or an estimator.",
            "It has no integral action, so a steady wind leaves a steady error.",
        ],
    },
    Entry {
        study: "tier-mission",
        title: "One mission at every rotor tier",
        page: "../models/rotor-tiers.md#one-mission-at-every-tier",
        against: "Tier 3, over a climb, a hover and a 35 m leg.",
        limitations: &["The tiers are compared with one another, not with a flight log."],
    },
    Entry {
        study: "multirotor",
        title: "Crazyflie 2.x and Holybro X500 V2",
        page: "multirotor-report.md",
        against: "Momentum theory, the published gains' loops on paper, and Holybro's hover time; \
                  with the example quadrotor beside them.",
        limitations: &[
            "No flight log is compared.",
            "The motors' and propellers' data are the makers' and other authors', not measured here.",
        ],
    },
    Entry {
        study: "aerosonde",
        title: "Aerosonde",
        page: "aerosonde-report.md",
        against: "A separate program written from the textbook: trims, linear models, eigenvalues and \
                  answers to doublets.",
        limitations: &[
            "One author wrote both programs, so a wrong reading of the textbook could be in both.",
            "It is the textbook's teaching model, not flight data of the real aircraft.",
        ],
    },
    Entry {
        study: "skywalker-x8",
        title: "Skywalker X8",
        page: "skywalker-x8-report.md",
        against: "The papers of 2018 and 2025: coefficients, a steady flight, its linear model and \
                  its poles.",
        limitations: &[
            "The throttle's effect on the forward acceleration is 18 % below the paper's, for a \
             reason not known, and has no limit.",
            "No flight log is compared: the papers' are not published.",
        ],
    },
    Entry {
        study: "wing-routes",
        title: "Fixed-wing routes",
        page: "../models/fixed-wing-routes.md#validation",
        against: "The planned route: a rectangle turned both ways, and changes of airspeed.",
        limitations: &[
            "Calm air, and limits set a little above what the aircraft fly, to catch a change for \
             the worse.",
        ],
    },
    Entry {
        study: "contact",
        title: "Contact and joints",
        page: "contact-report.md",
        against: "Textbook scenes: bouncing, sliding, toppling, stacks, pendulums and Newton's \
                  cradle.",
        limitations: &[
            "Newton's cradle needs small gaps between its balls.",
            "No measured landing is compared.",
        ],
    },
    Entry {
        study: "inertial-sensors",
        title: "Inertial sensors",
        page: "../models/inertial-sensors.md#validation",
        against: "The noise configured, recovered from 24 hours of readings by their Allan deviation.",
        limitations: &["No recording of a real sensor is compared."],
    },
];

/// True if nothing in `findings` failed and there is something in it.
#[must_use]
pub fn passed(findings: &[Finding]) -> bool {
    !findings.is_empty()
        && findings
            .iter()
            .all(|finding| finding.verdict != Verdict::Fail)
}

/// The table of one study's findings.
#[must_use]
pub fn table(findings: &[Finding]) -> String {
    let lines: Vec<String> = findings
        .iter()
        .map(|finding| {
            format!(
                "| {} | {} | {} | {} |\n",
                finding.what,
                finding.result,
                finding.limit,
                finding.verdict.shown()
            )
        })
        .collect();
    format!(
        "| Check | Result | Limit | Verdict |\n|---|---:|---:|---|\n{}",
        lines.concat()
    )
}

/// One study's part of the report.
fn section(entry: &Entry, findings: &[Finding]) -> String {
    let limitations: Vec<String> = entry
        .limitations
        .iter()
        .map(|limitation| format!("- {limitation}\n"))
        .collect();
    format!(
        "\n### {}\n\n**Against:** {} [All its numbers]({}).\n\n{}\n**Known limitations**\n\n{}",
        entry.title,
        entry.against,
        entry.page,
        table(findings),
        limitations.concat(),
    )
}

/// The report over the findings of each study, by name. A study that is missing has failed.
#[must_use]
pub fn markdown(results: &[(&str, Vec<Finding>)]) -> String {
    let of = |entry: &Entry| {
        let found = results.iter().find(|(name, _)| *name == entry.study);
        found.map_or(&[][..], |(_, findings)| findings.as_slice())
    };
    let failed: Vec<&str> = ENTRIES
        .iter()
        .filter(|entry| !passed(of(entry)))
        .map(|entry| entry.title)
        .collect();
    let verdict = if failed.is_empty() {
        format!("**Pass:** all {} studies.", ENTRIES.len())
    } else {
        format!("**Fail:** {}.", failed.join(", "))
    };
    let sections: Vec<String> = ENTRIES
        .iter()
        .map(|entry| section(entry, of(entry)))
        .collect();
    format!("{verdict}\n{}", sections.concat())
}
