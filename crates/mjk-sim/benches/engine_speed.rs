//! How fast the engine steps, and how often that allocates
//! ([#82](https://github.com/MatthewK84/MJKPhysics/issues/82)).
//!
//! `cargo xtask bench` builds this program natively and for WebAssembly and makes the book's table
//! from what both print, one line of JSON for each flight:
//!
//! ```text
//! {"flight":"Holybro X500 V2, hover","model":"coefficients","steps_per_s":123456,"allocations":0}
//! ```
//!
//! With `batch <threads>` it times a batch of flights on that many threads instead.

use std::error::Error;
use std::num::NonZeroUsize;
use std::time::Instant;

use mjk_alloc_counter::{CountingAllocator, allocations};
use mjk_sim::batch::{BatchPlan, fly_batch};
use mjk_sim::config::load_airframe;
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::run_log::ScenarioSource;

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8_ROUTE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");
const AEROSONDE_ROUTE: &str = include_str!("../../../scenarios/fixed-wing/aerosonde-speeds.toml");

/// Each measurement steps for this long, s, and the fastest of [`ROUNDS`] counts: whatever else the
/// machine does can only make one slower.
const ROUND_S: f64 = 0.2;

/// How often each flight is measured.
const ROUNDS: u32 = 5;

/// The steps flown before measuring, so that the controllers and the wind have begun.
const WARM_UP: u32 = 50;

/// The flights of a batch, and how long each lasts, s.
const BATCH: (u32, f64) = (200, 10.0);

/// One flight to time.
struct Case {
    /// The aircraft and what it does.
    flight: &'static str,
    /// The model of its rotors or propeller.
    model: &'static str,
    airframe: &'static str,
    scenario: String,
}

/// A hover in the open for as long as a scenario may last, with `lines` added to the scenario.
fn hover(top: &str, tables: &str) -> String {
    format!(
        "schema_version = 1\nkind = \"scenario\"\nname = \"bench\"\nairframe = \"own.toml\"\n\
         duration_s = 600.0\nstart_m = [0.0, 0.0, -10.0]\ncruise_m_s = 1.0\n{top}\n\
         {tables}\n[[mission]]\nhold = {{ duration_s = 600.0 }}\n"
    )
}

/// The rotor models, as the table and a scenario name them.
const MODELS: [(&str, &str); 5] = [
    ("coefficients", "rotor_model = \"coefficients\""),
    ("table", "rotor_model = \"table\""),
    ("bemt", "rotor_model = \"bemt\""),
    ("bemt-oblique", "rotor_model = \"bemt-oblique\""),
    (
        "bemt-oblique, dynamic inflow",
        "rotor_model = \"bemt-oblique\"\nrotor_inflow = \"dynamic\"",
    ),
];

/// What else a flight can have, on the X500 with the `coefficients` rotor model.
const EXTRAS: [(&str, &str, &str); 4] = [
    (
        "Holybro X500 V2, hover in turbulence",
        "",
        "[wind]\nspeed_m_s = 8.0\nfrom_deg = 270.0\nturbulence = { spectrum = \"von-karman\" }",
    ),
    (
        "Holybro X500 V2, hover with every sensor",
        "sensors = true\n",
        "",
    ),
    (
        "Holybro X500 V2, hover with a load on a rope",
        "",
        "[payload]\nmass_kg = 0.5\nrope_m = 1.5\nsize_m = [0.15, 0.15, 0.1]\nswing_damping = 0.5",
    ),
    (
        "Holybro X500 V2, hover over ground",
        "",
        "[ground]\nfriction = 0.8",
    ),
];

/// Every flight that is timed, slowest models last.
fn cases() -> Vec<Case> {
    let quads = [
        ("Example quadrotor, hover", EXAMPLE),
        ("Holybro X500 V2, hover", X500),
    ];
    let tiers = quads.into_iter().flat_map(|(flight, airframe)| {
        MODELS.map(|(model, lines)| Case {
            flight,
            model,
            airframe,
            scenario: hover(lines, ""),
        })
    });
    let extras = EXTRAS.map(|(flight, top, tables)| Case {
        flight,
        model: "coefficients",
        airframe: X500,
        scenario: hover(&format!("{top}rotor_model = \"coefficients\""), tables),
    });
    let whole = |flight, model, airframe, scenario: &str| Case {
        flight,
        model,
        airframe,
        scenario: scenario.to_owned(),
    };
    [
        whole("Crazyflie 2.x, hover", "its own", CRAZYFLIE, &hover("", "")),
        whole("Skywalker X8, route", "its own", X8, X8_ROUTE),
        whole("Aerosonde, route", "its own", AEROSONDE, AEROSONDE_ROUTE),
    ]
    .into_iter()
    .chain(tiers)
    .chain(extras)
    .collect()
}

/// `case`, begun and past its first moments.
fn begun(case: &Case) -> Result<AnySession, Box<dyn Error>> {
    let flyable = Flyable::load("scenario", &case.scenario)?;
    let airframe = load_airframe("airframe", case.airframe)?.airframe;
    let mut session = AnySession::new(&flyable, &airframe)?;
    session.step(WARM_UP)?;
    Ok(session)
}

/// The steps per second of `session` over one round, `at_once` steps at a time.
fn round(session: &mut AnySession, at_once: u32) -> Result<f64, Box<dyn Error>> {
    let start = Instant::now();
    let mut steps = 0;
    // bound: every turn takes time, and a flight that is over steps no more
    while start.elapsed().as_secs_f64() < ROUND_S {
        let flown = session.step(at_once)?;
        if flown == 0 {
            return Err("the flight is over before the clock".into());
        }
        steps += flown;
    }
    Ok(f64::from(steps) / start.elapsed().as_secs_f64())
}

/// About a hundredth of a round at `speed`, in steps, so that reading the clock takes no time
/// that matters.
fn hundredth(speed: f64) -> u32 {
    let steps = (0..14).map(|power| 1 << power);
    let few = steps.take_while(|steps| f64::from(*steps) < speed * ROUND_S / 100.0);
    few.last().unwrap_or(1)
}

/// The fastest round of `case`, and the allocations while stepping in all of them.
fn measure(case: &Case) -> Result<(f64, u64), Box<dyn Error>> {
    let mut at_once = 1;
    let mut fastest = 0.0_f64;
    let mut allocated = 0;
    for _ in 0..ROUNDS {
        let mut session = begun(case)?;
        let before = allocations();
        let speed = round(&mut session, at_once)?;
        allocated += allocations() - before;
        fastest = fastest.max(speed);
        at_once = hundredth(speed);
    }
    Ok((fastest, allocated))
}

/// A batch of hovers in turbulence, as `mjk batch` flies them: simulated seconds for each second.
fn time_batch(threads: NonZeroUsize) -> Result<(), Box<dyn Error>> {
    let (runs, each_s) = BATCH;
    let scenario = hover(
        "rotor_model = \"coefficients\"",
        "[wind]\nspeed_m_s = 8.0\nfrom_deg = 270.0\nturbulence = { spectrum = \"dryden\" }\n\
         [dispersions.scenario]\n\"wind.speed_m_s\" = 1.0",
    )
    .replace("600.0", &format!("{each_s:.1}"));
    let source = ScenarioSource {
        scenario_file: "bench.toml".to_owned(),
        scenario_text: scenario,
        airframe_file: "own.toml".to_owned(),
        airframe_text: X500.to_owned(),
        design_text: None,
        terrain: None,
    };
    let plan = BatchPlan::new(source, runs, None)?;
    let start = Instant::now();
    fly_batch(&plan, threads)?;
    let took_s = start.elapsed().as_secs_f64();
    let speed = f64::from(runs) * each_s / took_s;
    println!(
        "{{\"runs\":{runs},\"each_s\":{each_s},\"threads\":{threads},\"took_s\":{took_s:.3},\"times_real\":{speed:.0}}}"
    );
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let words: Vec<String> = std::env::args().skip(1).collect();
    if let [first, threads] = words.as_slice()
        && first == "batch"
    {
        return time_batch(threads.parse()?);
    }
    for case in cases() {
        let (steps_per_s, count) =
            measure(&case).map_err(|error| format!("{}, {}: {error}", case.flight, case.model))?;
        println!(
            "{{\"flight\":\"{}\",\"model\":\"{}\",\"steps_per_s\":{steps_per_s:.0},\"allocations\":{count}}}",
            case.flight, case.model
        );
    }
    Ok(())
}
