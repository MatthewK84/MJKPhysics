//! `mjk batch`: many runs of one scenario with its numbers varied
//! ([#77](https://github.com/MatthewK84/MJKPhysics/issues/77)).
//!
//! It says how often the scenario's assertions hold, and by how much. With `--out` it also writes a
//! table of the runs, `runs.csv`, and one of where they were at each moment, `envelope.csv`. Nothing
//! it prints or writes depends on how many threads fly.

use std::num::NonZeroUsize;
use std::path::Path;
use std::thread;

use mjk_sim::batch::{
    BatchPlan, BatchSummary, CheckSummary, ENVELOPE, PERCENTILES, Percentiles, RunOutcome,
    VariedNumber, chance, fly_batch,
};
use mjk_sim::config::load_airframe;
use mjk_sim::run_log::hex;

use crate::args::BatchOptions;
use crate::exit::{Exit, Failure};
use crate::files;
use crate::run::source;

/// How many of the runs that failed the report names.
const NAMED: usize = 10;

/// Flies the batch, writes its tables and reports it on standard output.
///
/// # Errors
///
/// An input failure if a file is malformed or a number that is to vary is not there, and an I/O failure
/// if a file cannot be read or written.
pub fn run(options: &BatchOptions) -> Result<Exit, Failure> {
    let source = source(&options.scenario)?;
    let name = files::input_name(&options.scenario);
    let loaded = load_airframe(&source.airframe_file, &source.airframe_text);
    let aircraft = loaded
        .map_err(|error| Failure::engine(&error))?
        .airframe
        .name;
    let plan = BatchPlan::new(source, options.runs.get(), options.seed)
        .map_err(|error| Failure::engine(&error))?;
    let summary = fly_batch(&plan, threads(options))
        .map_err(|error| Failure::new(Exit::Input, error.to_string()))?;
    if let Some(dir) = &options.out {
        let dir = Path::new(dir);
        files::create_dir(dir)?;
        let write =
            |file: &str, text: &str| files::write(&dir.join(file).display().to_string(), text);
        write("runs.csv", &runs_table(&plan, &summary))?;
        write("envelope.csv", &envelope_table(&summary))?;
    }
    println!("{name} with {aircraft}: {}", report(&plan, &summary, name));
    if summary.runs.iter().all(RunOutcome::passed) {
        Ok(Exit::Success)
    } else {
        Ok(Exit::Failed)
    }
}

/// How many threads fly: as many as asked for, or one for each processor.
fn threads(options: &BatchOptions) -> NonZeroUsize {
    let asked = options
        .threads
        .and_then(|own| usize::try_from(own.get()).ok());
    let asked = asked.and_then(NonZeroUsize::new);
    asked.unwrap_or_else(|| thread::available_parallelism().unwrap_or(NonZeroUsize::MIN))
}

/// What the batch is, what varies, how each assertion came out, and which runs failed.
fn report(plan: &BatchPlan, summary: &BatchSummary, name: &str) -> String {
    let runs = plan.runs();
    let varied = plan.varied();
    let mut lines = vec![format!(
        "{runs} runs, seed {}, {} numbers vary",
        plan.seed(),
        varied.len()
    )];
    lines.extend(
        varied
            .iter()
            .map(|own| format!("  {}: {} ± {}", title(own), own.middle, own.deviation)),
    );
    let flown = summary.runs.iter().filter(|own| own.ended.is_ok()).count();
    lines.extend(summary.checks.iter().map(|own| check_line(own, flown)));
    let refused = summary
        .runs
        .iter()
        .filter_map(|own| Some((own.run, own.ended.as_ref().err()?)));
    lines.extend(
        refused
            .take(NAMED)
            .map(|(run, error)| format!("run {run} was not flown to its end: {error}")),
    );
    if !summary.checks.is_empty() || flown < summary.runs.len() {
        let [low, high] = chance(summary.passed, runs).map(|share| 100.0 * share);
        lines.push(format!(
            "{} of {runs} runs passed; the chance of a pass is {low:.1} % to {high:.1} %, with 95 % confidence",
            summary.passed
        ));
    }
    let failed: Vec<u32> = summary
        .runs
        .iter()
        .filter(|own| !own.passed())
        .map(|own| own.run)
        .collect();
    if let Some(first) = failed.first() {
        let some: Vec<String> = failed.iter().take(NAMED).map(ToString::to_string).collect();
        let more = if failed.len() > NAMED { ", …" } else { "" };
        lines.push(format!(
            "failed: {}{more}; fly one with `mjk run {name} --seed {} --sample {first}`",
            some.join(", "),
            plan.seed()
        ));
    }
    lines.join("\n")
}

/// The name of a number that varies: its file and its path there.
fn title(number: &VariedNumber) -> String {
    format!("{}: {}", number.file.name(), number.path)
}

fn check_line(own: &CheckSummary, flown: usize) -> String {
    let assertion = &own.assertion;
    let window = format!(
        "{} from {} s to {} s",
        assertion.check, assertion.from_s, assertion.to_s
    );
    let unit = assertion.check.unit();
    let Some([_, _, median, high, most]) = own.worst else {
        return format!("held in {} of {flown} flights: {window}", own.passed);
    };
    format!(
        "held in {} of {flown} flights: {window}: worst {median:.3} {unit} in half of them, {high:.3} in 95 %, {most:.3} in all",
        own.passed
    )
}

/// `cells` as a line of CSV; one with a comma or a quote in it goes into quotes.
fn row(cells: impl IntoIterator<Item = String>) -> String {
    let cells = cells.into_iter().map(|cell| {
        if cell.contains([',', '"', '\n']) {
            format!("\"{}\"", cell.replace('"', "\"\""))
        } else {
            cell
        }
    });
    let mut line = cells.collect::<Vec<String>>().join(",");
    line.push('\n');
    line
}

/// Every run: its numbers, whether it passed, the worst value of each assertion, and how it ended.
fn runs_table(plan: &BatchPlan, summary: &BatchSummary) -> String {
    let checks = summary.checks.len();
    let mut header: Vec<String> = ["run", "seed"].map(str::to_owned).into();
    header.extend(plan.varied().iter().map(title));
    header.push("passed".to_owned());
    header.extend((1..=checks).zip(&summary.checks).map(|(number, own)| {
        format!(
            "worst of assertion {number} ({})",
            own.assertion.check.unit()
        )
    }));
    let end = [
        "crashes",
        "north (m)",
        "east (m)",
        "down (m)",
        "final fingerprint",
        "error",
    ];
    header.extend(end.map(str::to_owned));
    let rows = summary.runs.iter().map(|own| row(run_cells(own, checks)));
    row(header) + &rows.collect::<String>()
}

fn run_cells(own: &RunOutcome, checks: usize) -> Vec<String> {
    let mut cells = vec![own.run.to_string(), own.seed.to_string()];
    cells.extend(own.values.iter().map(|value| format!("{value:?}")));
    cells.push(own.passed().to_string());
    match &own.ended {
        Ok(ended) => {
            cells.extend(
                ended
                    .verdicts
                    .iter()
                    .map(|verdict| format!("{:?}", verdict.worst)),
            );
            cells.push(ended.crashes.to_string());
            cells.extend(ended.position_m.map(|place| format!("{place:?}")));
            cells.extend([hex(ended.final_hash), String::new()]);
        }
        Err(error) => {
            cells.extend((0..checks + 5).map(|_| String::new()));
            cells.push(error.to_string());
        }
    }
    cells
}

/// Every moment: the percentiles of each quantity over the runs.
fn envelope_table(summary: &BatchSummary) -> String {
    let mut header = vec!["time (s)".to_owned()];
    for own in ENVELOPE {
        header
            .extend(PERCENTILES.map(|percent| format!("{} {percent} % ({})", own.name, own.unit)));
    }
    let empty = || PERCENTILES.map(|_| String::new());
    let numbers = |own: Percentiles| own.map(|value| format!("{value:?}"));
    let rows = summary.envelope.iter().map(|own| {
        let each = own
            .quantities
            .iter()
            .flat_map(|all| all.map_or_else(empty, numbers));
        row([format!("{:?}", own.time_s)].into_iter().chain(each))
    });
    row(header) + &rows.collect::<String>()
}
