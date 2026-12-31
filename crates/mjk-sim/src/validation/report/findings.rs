//! What the report says of each study.

use super::{Finding, Verdict, nearest};
use crate::validation::aerosonde::{AerosondeStudy, LIMIT, YawDamper};
use crate::validation::atmosphere::{FOUR_FIGURES, StudyRow as AirRow};
use crate::validation::check::{Check, figures};
use crate::validation::determinism::{Run, reproduced};
use crate::validation::dynamic_inflow::{
    DynamicInflowStudy, HOVER_LIMIT, LAG_LIMIT, largest_hover_difference, largest_lag_difference,
};
use crate::validation::flight_control::{FlightControlStudy, SETTLED, WINDUP_LIMIT_M_S};
use crate::validation::geometric_control::{BACK_BY_MS, GeometricControlStudy, UPRIGHT_BY_MS};
use crate::validation::inertial_sensors::{InertialStudy, SLOPE_LIMIT};
use crate::validation::integrators::{Method, StudyRow as DriftRow};
use crate::validation::multirotor::{MultirotorStudy, rows};
use crate::validation::propeller::{ClimbTrend, Comparison, PropellerStudy};
use crate::validation::rotor_drag::{
    RotorDragStudy, TOLERANCE as LINE_LIMIT, axial_identical, largest_departure,
};
use crate::validation::rotor_tiers::{
    RotorTiersStudy, SERIES_NAMES, TOLERANCE as TIER_LIMIT, hover_differences,
};
use crate::validation::skywalker_x8::{COEFFICIENT_LIMIT, POLE_SHARE, SkywalkerStudy};
use crate::validation::tier_mission::{
    END_LIMIT_M, HOVER_LIMIT as SPEED_LIMIT, TierMissionStudy, hover_difference, named,
};
use crate::validation::turbulence::{Ratio, StudyRow as GustRow};
use crate::validation::wing_routes::{Aircraft, HEIGHT_LIMIT_M, RouteFlight, WingRoutesStudy};

/// Tiers 0 to 3, which are calibrated at hover; the last series is the measured table.
const CALIBRATED: usize = 4;

/// A share as a percentage.
fn percent(share: f64) -> String {
    format!("{:.2} %", 100.0 * share)
}

fn seconds(ms: u32) -> f64 {
    f64::from(ms) * 1e-3
}

/// Checks against closed forms: the one nearest its tolerance.
#[must_use]
pub fn checks(checks: &[Check]) -> Vec<Finding> {
    let findings = checks.iter().map(|check| {
        let (error, tolerance) = figures(check);
        Finding {
            what: check.name.clone(),
            result: error,
            limit: format!("≤ {tolerance}"),
            verdict: Verdict::of(check.passed()),
            // An exact check has no tolerance to divide by.
            share: if check.passed() {
                check.error / check.tolerance.max(f64::MIN_POSITIVE)
            } else {
                f64::INFINITY
            },
        }
    });
    vec![nearest("Closed forms", findings.collect())]
}

/// What a body that nothing turns keeps, with the method and step a run uses.
#[must_use]
pub fn integrators(rows: &[DriftRow]) -> Vec<Finding> {
    let used = rows
        .iter()
        .find(|row| row.method == Method::Rkmk4 && row.steps == 100_000);
    used.map_or_else(Vec::new, |row| {
        [
            ("Energy, largest relative change", row.energy_drift),
            (
                "Angular momentum, largest relative change",
                row.momentum_drift,
            ),
            (
                "Attitude quaternion's norm, farthest from 1",
                row.unit_norm_error,
            ),
        ]
        .map(|(what, drift)| {
            let what = format!("{what}, RKMK4 at 1 ms");
            Finding::reported(&what, format!("{drift:.1e}"))
        })
        .to_vec()
    })
}

/// The fingerprints of a run and of its replay.
#[must_use]
pub fn determinism((recorded, replayed): &(Run, Run)) -> Vec<Finding> {
    let pairs = recorded.checkpoints.iter().zip(&replayed.checkpoints);
    let same = pairs.filter(|(one, other)| one == other).count();
    let all = recorded.checkpoints.len();
    vec![Finding::held(
        "Fingerprints that the replay repeats",
        format!("{same} of {all}"),
        "all",
        reproduced(recorded, replayed),
    )]
}

/// The air beside the printed tables.
#[must_use]
pub fn atmosphere(rows: &[AirRow]) -> Vec<Finding> {
    let findings = rows.iter().map(|row| {
        let what = format!(
            "{:.0} m, in units of the fourth figure",
            row.table.altitude_m
        );
        Finding::new(&what, row.worst_gap, FOUR_FIGURES, |gap| {
            format!("{gap:.2}")
        })
    });
    vec![nearest("Heights", findings.collect())]
}

/// The spectra and the variance of the gusts.
#[must_use]
pub fn turbulence(rows: &[GustRow]) -> Vec<Finding> {
    let from_one = |row: &GustRow, ratio: &Ratio| {
        let what = format!("{:?}, {}", row.spectrum, row.name);
        let off = (ratio.value - 1.0).abs();
        Finding::new(&what, off, ratio.limit(), |off| format!("{off:.2}"))
    };
    let bands = rows.iter().flat_map(|row| {
        let judged = row.bands.iter().filter(|band| band.judged);
        judged.map(move |band| from_one(row, band))
    });
    let judged = rows.iter().filter(|row| row.variance.judged);
    let variances = judged.map(|row| from_one(row, &row.variance));
    vec![
        nearest("Spectra in bands, from 1", bands.collect()),
        nearest("Variances, from 1", variances.collect()),
    ]
}

/// The nearest of `points` to its allowance, each named by its speed and its advance ratio.
fn nearest_point(what: &str, points: &[Comparison]) -> Finding {
    let findings = points.iter().map(|point| {
        let at = format!("ΔC_T at {:.0} rpm, J {:.2}", point.rpm, point.advance_ratio);
        let error = point.thrust_error().abs();
        Finding::new(&at, error, point.allowance, |size| format!("{size:.4}"))
    });
    nearest(what, findings.collect())
}

/// The propellers' thrust.
#[must_use]
pub fn propeller(study: &PropellerStudy) -> Vec<Finding> {
    let (known, stand_in) = (&study.da4002, &study.slow_flyer);
    let falling = |trends: &[ClimbTrend]| trends.iter().filter(|trend| trend.falls).count();
    let fall = falling(&known.climb) + falling(&stand_in.climb);
    let runs = known.climb.len() + stand_in.climb.len();
    let tunnel = &stand_in.tunnel_points;
    let within = tunnel.iter().filter(|point| Comparison::passed(point));
    vec![
        nearest_point("DA4002, static", &known.static_points),
        nearest_point("DA4002, wind tunnel", &known.tunnel_points),
        nearest_point("Slow Flyer, static", &stand_in.static_points),
        Finding::held(
            "Runs whose thrust falls with climb speed",
            format!("{fall} of {runs}"),
            "all",
            fall == runs,
        ),
        Finding::reported(
            "Slow Flyer's wind-tunnel points within the same allowance",
            format!("{} of {}", within.count(), tunnel.len()),
        ),
    ]
}

/// The rotor's drag along a line.
#[must_use]
pub fn rotor_drag(study: &RotorDragStudy) -> Vec<Finding> {
    let same = axial_identical(study);
    vec![
        Finding::new(
            "Farthest from a line, of the largest drag",
            largest_departure(&study.points),
            LINE_LIMIT,
            percent,
        ),
        Finding::held(
            "Loads at rest, beside the axial solution's",
            if same { "the same bits" } else { "different" }.to_owned(),
            "the same bits",
            same,
        ),
    ]
}

/// The lagged flow, once settled and on the way.
#[must_use]
pub fn dynamic_inflow(study: &DynamicInflowStudy) -> Vec<Finding> {
    vec![
        Finding::new(
            "Settled thrust and torque, from the quasi-steady ones in hover",
            largest_hover_difference(study),
            HOVER_LIMIT,
            percent,
        ),
        Finding::new(
            "Time constant, from the theory's",
            largest_lag_difference(study),
            LAG_LIMIT,
            percent,
        ),
    ]
}

/// The tiers at the hover they share.
#[must_use]
pub fn rotor_tiers(study: &RotorTiersStudy) -> Vec<Finding> {
    let differences = hover_differences(study);
    let tiers = SERIES_NAMES.iter().zip(&differences).take(CALIBRATED);
    let findings = tiers.flat_map(|(tier, (thrust, torque))| {
        [("thrust", thrust), ("torque", torque)].map(|(load, off)| {
            Finding::new(&format!("{tier}, {load}"), off.abs(), TIER_LIMIT, percent)
        })
    });
    vec![nearest("Loads at hover", findings.collect())]
}

/// The cascaded controller's steps and its windup.
#[must_use]
pub fn flight_control(study: &FlightControlStudy) -> Vec<Finding> {
    let steps = &study.steps;
    let rises = steps.iter().map(|result| {
        let rise_s = result.rise_s.unwrap_or(f64::NAN);
        let most_s = result.step.response.rise_target_s();
        Finding::new(result.step.name, rise_s, most_s, |s| {
            format!("{:.1} ms", 1e3 * s)
        })
    });
    let overshoots = steps.iter().map(|result| {
        let most = result.step.tested().overshoot_target();
        Finding::new(result.step.name, result.overshoot, most, percent)
    });
    let ends = steps.iter().map(|result| {
        let off = (result.end - 1.0).abs();
        Finding::new(result.step.name, off, SETTLED, percent)
    });
    let windup = &study.windup;
    vec![
        nearest("Rise times", rises.collect()),
        nearest("Overshoots", overshoots.collect()),
        nearest("Ends, from the step", ends.collect()),
        Finding::held(
            "Every rotor at its most in the climb before the release",
            if windup.full_thrust { "yes" } else { "no" }.to_owned(),
            "yes",
            windup.full_thrust,
        ),
        Finding::new(
            "Fastest descent after a climb at full thrust",
            windup.descent_m_s,
            WINDUP_LIMIT_M_S,
            |speed| format!("{speed:.3} m/s"),
        ),
    ]
}

/// The geometric controller's path and its recoveries.
#[must_use]
pub fn geometric_control(study: &GeometricControlStudy) -> Vec<Finding> {
    let (rms_m, most_m) = (study.geometric.rms_m, study.cascade.rms_m);
    let shown = |at: f64| format!("{at:.3} s");
    let upright = study.recoveries.iter().map(|recovery| {
        let knock = recovery.knock;
        let what = format!("{:.0}° of {}", knock.angle_deg, knock.axis_name);
        let at = recovery.upright_s.unwrap_or(f64::NAN);
        Finding::new(&what, at, seconds(UPRIGHT_BY_MS), shown)
    });
    let back = study.recoveries.iter().map(|recovery| {
        let knock = recovery.knock;
        let what = format!("{:.0}° of {}", knock.angle_deg, knock.axis_name);
        let at = recovery.back_s.unwrap_or(f64::NAN);
        Finding::new(&what, at, seconds(BACK_BY_MS), shown)
    });
    vec![
        Finding {
            limit: format!("< {:.1} mm, the cascade's", 1e3 * most_m),
            verdict: Verdict::of(rms_m < most_m),
            ..Finding::new("RMS error on the figure-eight", rms_m, most_m, |error| {
                format!("{:.1} mm", 1e3 * error)
            })
        },
        nearest("Upright again after a knock", upright.collect()),
        nearest("Back in place after a knock", back.collect()),
    ]
}

/// The mission at every tier.
#[must_use]
pub fn tier_mission(study: &TierMissionStudy) -> Vec<Finding> {
    let flights = named(study);
    let ends = flights.iter().map(|(name, flight)| {
        Finding::new(name, flight.end_error_m(), END_LIMIT_M, |error| {
            format!("{:.1} cm", 100.0 * error)
        })
    });
    let hovers = flights.iter().map(|(name, flight)| {
        let off = hover_difference(study, flight).abs();
        Finding::new(name, off, SPEED_LIMIT, percent)
    });
    vec![
        nearest("Distances from the mission's end", ends.collect()),
        nearest("Rotor speeds in hover, from tier 3's", hovers.collect()),
    ]
}

/// The multirotor report's own table, and the studies in it.
#[must_use]
pub fn multirotor(study: &MultirotorStudy) -> Vec<Finding> {
    let lines = rows(study).into_iter().map(|row| Finding {
        what: format!("{}: {}", row.vehicle, row.check),
        result: row.result,
        limit: row.limit,
        verdict: Verdict::of(row.passed),
        share: 0.0,
    });
    let passed = study.models.iter().filter(|model| model.passed).count();
    let all = study.models.len();
    let models = Finding::held(
        "Studies of their models that pass",
        format!("{passed} of {all}"),
        "all",
        passed == all,
    );
    lines.chain([models]).collect()
}

/// The Aerosonde beside the separate program.
#[must_use]
pub fn aerosonde(study: &AerosondeStudy) -> Vec<Finding> {
    let flights = study.flights.iter().map(|flight| {
        let kinds = [
            ("state", flight.state),
            ("controls", flight.controls),
            ("effects of the state", flight.a),
            ("effects of the controls", flight.b),
            ("eigenvalues", flight.eigenvalues),
        ];
        let speed = flight.reference.airspeed_m_s;
        kinds.map(|(kind, off)| {
            let what = format!("{kind} at {speed:.0} m/s");
            Finding::new(&what, off, LIMIT, |off| format!("{off:.1e}"))
        })
    });
    let doublets = study.doublets.iter().flat_map(|doublet| {
        doublet.gaps().map(|gap| {
            Finding::new(&doublet.reference.name, gap, LIMIT, |off| {
                format!("{off:.1e}")
            })
        })
    });
    let gain = (study.yaw_damper.gain_s - YawDamper::PRINTED.gain_s).abs();
    vec![
        nearest("Steady flights, as a share", flights.flatten().collect()),
        nearest("Answers to doublets, as a share", doublets.collect()),
        Finding::new(
            "Yaw damper's gain, from the one the textbook prints",
            gain,
            YawDamper::ROUNDING.gain_s,
            |off| format!("{off:.4} s"),
        ),
        Finding::new(
            "Yaw damper's washout, from the one the textbook prints",
            (study.yaw_damper.washout_rad_s - YawDamper::PRINTED.washout_rad_s).abs(),
            YawDamper::ROUNDING.washout_rad_s,
            |off| format!("{off:.4} rad/s"),
        ),
    ]
}

/// The X8 beside its papers.
#[must_use]
pub fn skywalker_x8(study: &SkywalkerStudy) -> Vec<Finding> {
    let coefficients = study.coefficients.iter().flat_map(|check| {
        check
            .largest
            .map(|gap| Finding::new(check.paper, gap, COEFFICIENT_LIMIT, rounding))
    });
    let steady = study.flight.steady.values.iter().map(|value| {
        let off = (value.found - value.published).abs();
        Finding::new(value.name, off, value.limit, |off| format!("{off:.2}"))
    });
    let entries = study.flight.a.iter().chain(&study.flight.b).flatten();
    let limited = entries.filter(|entry| entry.limited).map(|entry| {
        let what = format!("the one that the paper gives as {:.2}", entry.published);
        let off = (entry.found - entry.published).abs();
        Finding::new(&what, off, entry.limit(), |off| format!("{off:.2}"))
    });
    let poles = study.flight.poles.iter();
    let poles = poles.map(|pole| Finding::new(pole.name, pole.gap(), POLE_SHARE, percent));
    vec![
        nearest("Coefficients", coefficients.collect()),
        nearest("Steady flight", steady.collect()),
        nearest("Entries of the linear model", limited.collect()),
        nearest("Poles", poles.collect()),
    ]
}

/// A difference that is rounding and no more, or its size.
fn rounding(size: f64) -> String {
    if size < COEFFICIENT_LIMIT {
        "rounding".to_owned()
    } else {
        format!("{size:.0e}")
    }
}

/// Both aircraft around the rectangle and through changes of airspeed.
#[must_use]
pub fn wing_routes(study: &WingRoutesStudy) -> Vec<Finding> {
    let meters = |size: f64| format!("{size:.2} m");
    let sides = Aircraft::ALL.map(|aircraft| {
        let own = study.rectangles.iter();
        let own = own.filter(|flight| flight.aircraft == aircraft);
        let findings = own.map(|flight| {
            let what = aircraft.name();
            Finding::new(what, flight.side_m(), aircraft.side_limit_m(), meters)
        });
        nearest("Beside the rectangle", findings.collect())
    });
    let heights = |flights: &[RouteFlight]| {
        let findings = flights.iter().map(|flight| {
            let what = flight.aircraft.name();
            Finding::new(what, flight.height_m(), HEIGHT_LIMIT_M, meters)
        });
        findings.collect()
    };
    sides
        .into_iter()
        .chain([
            nearest("Height around the rectangle", heights(&study.rectangles)),
            nearest("Height through changes of airspeed", heights(&study.speeds)),
        ])
        .collect()
}

/// The noise that the Allan deviation shows.
#[must_use]
pub fn inertial_sensors(study: &InertialStudy) -> Vec<Finding> {
    let coefficients = study.coefficients.iter().map(|row| {
        let what = format!("{}, {}", row.sensor, row.name);
        let off = (row.recovered / row.configured - 1.0).abs();
        Finding::new(&what, off, row.limit, percent)
    });
    let slopes = study.slopes.iter().map(|row| {
        let off = (row.found - row.wanted).abs();
        Finding::new(row.name, off, SLOPE_LIMIT, |off| format!("{off:.3}"))
    });
    vec![
        nearest("Coefficients recovered", coefficients.collect()),
        nearest("Slopes of each noise alone", slopes.collect()),
    ]
}
