//! `cargo xtask bench`: how fast the engine runs on this machine, natively and in WebAssembly
//! ([#82](https://github.com/MatthewK84/MJKPhysics/issues/82)).
//!
//! It builds `mjk-sim`'s `engine_speed` for both, runs one after the other so that they do not
//! share the processor, times a batch on one thread and on all of them, and prints the tables of
//! the book's page. With `--book` it writes them there.

use std::fmt;
use std::num::NonZeroUsize;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::{env, fs, io, thread};

use serde_json::Value;

/// The tables' place in the book, from the repository root.
const PAGE: &str = "docs/src/performance-results.md";

/// Steps in a second of flight.
const STEPS_PER_S: f64 = 1000.0;

/// Why the benchmark could not run.
#[derive(Debug)]
pub enum BenchError {
    /// A program that could not be started, and why.
    Start(String, io::Error),
    /// A program that failed, and what it wrote about it.
    Failed(String, String),
    /// Output that is not what the benchmark prints.
    Output(String),
    /// The page could not be written.
    Write(io::Error),
}

impl fmt::Display for BenchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Start(program, error) => write!(f, "could not run {program}: {error}"),
            Self::Failed(program, stderr) => write!(f, "{program} failed: {stderr}"),
            Self::Output(line) => write!(f, "unexpected output of the benchmark: {line}"),
            Self::Write(error) => write!(f, "could not write {PAGE}: {error}"),
        }
    }
}

/// How fast one flight went.
#[derive(Clone, Debug, PartialEq)]
pub struct Speed {
    flight: String,
    model: String,
    steps_per_s: f64,
    allocations: u64,
}

/// How fast a batch went.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Batch {
    threads: u64,
    runs: u64,
    each_s: f64,
    took_s: f64,
}

/// Runs `program` in the repository's root and gives what it printed.
fn output(root: &Path, program: &str, args: &[&str]) -> Result<String, BenchError> {
    let ran = Command::new(program)
        .args(args)
        .current_dir(root)
        .output()
        .map_err(|error| BenchError::Start(program.to_owned(), error))?;
    if ran.status.success() {
        return Ok(String::from_utf8_lossy(&ran.stdout).into_owned());
    }
    let stderr = String::from_utf8_lossy(&ran.stderr).into_owned();
    Err(BenchError::Failed(program.to_owned(), stderr))
}

/// The program that a build's messages name, if they name one.
fn executable(messages: &str) -> Option<String> {
    let parsed = messages
        .lines()
        .filter_map(|line| serde_json::from_str::<Value>(line).ok());
    let mut named = parsed.filter_map(|message| {
        let path = message.get("executable")?.as_str()?;
        Some(path.to_owned())
    });
    named.next()
}

/// Builds the benchmark with `profile` and `target`'s arguments and gives its program.
fn build(root: &Path, profile: &str, target: &[&str]) -> Result<String, BenchError> {
    let cargo = env::var("CARGO").unwrap_or_else(|_| "cargo".to_owned());
    let mut args = vec![
        "build",
        "--package",
        "mjk-sim",
        "--bench",
        "engine_speed",
        "--locked",
        "--message-format",
        "json-render-diagnostics",
        "--profile",
        profile,
    ];
    args.extend(target);
    let messages = output(root, &cargo, &args)?;
    executable(&messages).ok_or_else(|| BenchError::Output("no program was built".to_owned()))
}

/// One line of the benchmark's output.
fn speed(line: &str) -> Option<Speed> {
    let row: Value = serde_json::from_str(line).ok()?;
    let word = |name| Some(row.get(name)?.as_str()?.to_owned());
    Some(Speed {
        flight: word("flight")?,
        model: word("model")?,
        steps_per_s: row.get("steps_per_s")?.as_f64()?,
        allocations: row.get("allocations")?.as_u64()?,
    })
}

/// Every line of the benchmark's output.
fn speeds(printed: &str) -> Result<Vec<Speed>, BenchError> {
    printed
        .lines()
        .map(|line| speed(line).ok_or_else(|| BenchError::Output(line.to_owned())))
        .collect()
}

/// The benchmark's line about a batch.
fn batch(line: &str) -> Option<Batch> {
    let row: Value = serde_json::from_str(line).ok()?;
    Some(Batch {
        threads: row.get("threads")?.as_u64()?,
        runs: row.get("runs")?.as_u64()?,
        each_s: row.get("each_s")?.as_f64()?,
        took_s: row.get("took_s")?.as_f64()?,
    })
}

/// Three figures of `value`, with a comma between thousands.
fn rounded(value: f64) -> String {
    let size = libm::pow(10.0, (libm::log10(value.max(1.0)).floor() - 2.0).max(0.0));
    let plain = format!("{:.0}", (value / size).round() * size);
    let digits: Vec<char> = plain.chars().rev().collect();
    let groups: Vec<String> = digits
        .chunks(3)
        .map(|group| group.iter().collect())
        .collect();
    groups.join(",").chars().rev().collect()
}

/// How many times faster than the flight itself `steps_per_s` is.
fn times_real(steps_per_s: f64) -> String {
    let times = steps_per_s / STEPS_PER_S;
    if times < 10.0 {
        format!("{times:.2}")
    } else {
        rounded(times)
    }
}

/// The table of flights, from the native and the WebAssembly speeds of the same flights.
fn flights_table(native: &[Speed], wasm: &[Speed]) -> String {
    let lines: Vec<String> = native
        .iter()
        .map(|own| {
            let twin = wasm
                .iter()
                .find(|other| other.flight == own.flight && other.model == own.model);
            let browser = twin.map_or(("not run".to_owned(), String::new()), |other| {
                (rounded(other.steps_per_s), times_real(other.steps_per_s))
            });
            let allocations = own.allocations + twin.map_or(0, |other| other.allocations);
            format!(
                "| {} | {} | {} | {} | {} | {} | {allocations} |\n",
                own.flight,
                own.model,
                rounded(own.steps_per_s),
                times_real(own.steps_per_s),
                browser.0,
                browser.1,
            )
        })
        .collect();
    format!(
        "| Flight | Rotor or propeller model | Native, steps/s | Times real time \
         | WebAssembly, steps/s | Times real time | Allocations while stepping |\n\
         |---|---|---:|---:|---:|---:|---:|\n{}",
        lines.concat()
    )
}

/// The table of batches.
fn batches_table(batches: &[Batch]) -> String {
    let lines: Vec<String> = batches
        .iter()
        .map(|batch| {
            let runs = f64::from(u32::try_from(batch.runs).unwrap_or(u32::MAX));
            let per_minute = rounded(60.0 * runs / batch.took_s);
            let speed = rounded(runs * batch.each_s / batch.took_s);
            format!(
                "| {} | {} | {:.0} s | {:.1} s | {per_minute} | {speed} |\n",
                batch.threads, batch.runs, batch.each_s, batch.took_s
            )
        })
        .collect();
    format!(
        "| Threads | Flights | Each lasts | Took | Flights a minute | Times real time |\n\
         |---:|---:|---:|---:|---:|---:|\n{}",
        lines.concat()
    )
}

/// The processor's name, or what is known of it.
fn processor(root: &Path) -> String {
    let linux = fs::read_to_string("/proc/cpuinfo").ok().and_then(|text| {
        let line = text.lines().find(|line| line.starts_with("model name"))?;
        line.split_once(':').map(|(_, name)| name.trim().to_owned())
    });
    linux
        .or_else(|| {
            let args = ["-n", "machdep.cpu.brand_string"];
            let name = output(root, "sysctl", &args).ok()?;
            Some(name.trim().to_owned())
        })
        .or_else(|| env::var("PROCESSOR_IDENTIFIER").ok())
        .unwrap_or_else(|| env::consts::ARCH.to_owned())
}

/// What the numbers were measured on.
fn machine(root: &Path, threads: usize) -> Result<String, BenchError> {
    let rust = output(root, "rustc", &["--version"])?;
    let node = output(root, "node", &["--version"])?;
    Ok(format!(
        "| Measured on | |\n|---|---|\n| Processor | {} |\n| Threads it can run at once | {threads} |\n\
         | System | {}, {} |\n| Compiler | {} |\n| WebAssembly run by | Node {} |\n",
        processor(root),
        env::consts::OS,
        env::consts::ARCH,
        rust.trim(),
        node.trim(),
    ))
}

/// Runs the benchmark and gives its tables.
fn measure(root: &Path) -> Result<String, BenchError> {
    eprintln!("building the benchmark natively and for WebAssembly");
    let native = build(root, "release", &[])?;
    let wasm = build(root, "web", &["--target", "wasm32-wasip1"])?;
    eprintln!("flying natively");
    let native_speeds = speeds(&output(root, &native, &[])?)?;
    eprintln!("flying in WebAssembly");
    let script = "viewer/scripts/run-wasi.mjs";
    let quiet = "--disable-warning=ExperimentalWarning";
    let wasm_speeds = speeds(&output(root, "node", &[quiet, script, &wasm])?)?;
    let threads = thread::available_parallelism().map_or(1, NonZeroUsize::get);
    let mut batches = Vec::new();
    for count in [1, threads].into_iter().take(threads.min(2)) {
        eprintln!("flying a batch on {count} thread(s)");
        let line = output(root, &native, &["batch", &count.to_string()])?;
        batches.push(batch(&line).ok_or(BenchError::Output(line))?);
    }
    Ok(format!(
        "{}\n{}\n{}",
        machine(root, threads)?,
        flights_table(&native_speeds, &wasm_speeds),
        batches_table(&batches)
    ))
}

/// Runs the benchmark and prints its tables, or with `book` writes them into the book.
///
/// # Errors
///
/// [`BenchError`] if a program cannot be built or run, or the page cannot be written.
pub fn run(root: &Path, book: bool) -> Result<(), BenchError> {
    let tables = measure(root)?;
    if !book {
        println!("{tables}");
        return Ok(());
    }
    let page: PathBuf = root.join(PAGE);
    fs::write(page, tables).map_err(BenchError::Write)?;
    println!("wrote {PAGE}");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const LINE: &str =
        r#"{"flight":"X, hover","model":"table","steps_per_s":58351,"allocations":0}"#;

    #[test]
    fn a_line_of_the_benchmark_is_read() {
        let read = speeds(LINE).expect("one line");
        assert_eq!(read.len(), 1);
        assert_eq!(read[0].flight, "X, hover");
        assert!((read[0].steps_per_s - 58351.0).abs() < 1e-9);
        assert!(speeds("fast").is_err());
        assert!(speeds(r#"{"flight":"X"}"#).is_err());
    }

    #[test]
    fn numbers_keep_three_figures() {
        let shown = [
            (166.4, "166"),
            (58351.0, "58,400"),
            (1_234_567.0, "1,230,000"),
            (0.2, "0"),
        ];
        for (value, text) in shown {
            assert_eq!(rounded(value), text);
        }
        assert_eq!(times_real(166.0), "0.17");
        assert_eq!(times_real(58351.0), "58");
    }

    #[test]
    fn a_flight_stands_beside_its_twin() {
        let native = speeds(LINE).expect("one line");
        let table = flights_table(&native, &native);
        let row = "| X, hover | table | 58,400 | 58 | 58,400 | 58 | 0 |\n";
        assert!(table.ends_with(row), "{table}");
        let alone = flights_table(&native, &[]);
        assert!(
            alone.ends_with("| 58,400 | 58 | not run |  | 0 |\n"),
            "{alone}"
        );
    }

    #[test]
    fn a_batch_is_told_by_its_flights_a_minute() {
        let line = r#"{"runs":200,"each_s":10,"threads":4,"took_s":20.0}"#;
        let own = batch(line).expect("a batch");
        let table = batches_table(&[own]);
        assert!(
            table.ends_with("| 4 | 200 | 10 s | 20.0 s | 600 | 100 |\n"),
            "{table}"
        );
        assert!(batch("{}").is_none());
    }

    #[test]
    fn a_builds_messages_name_the_program() {
        let messages = "{\"reason\":\"compiler-artifact\",\"executable\":null}\n\
                        {\"reason\":\"compiler-artifact\",\"executable\":\"/x/engine\"}\n";
        assert_eq!(executable(messages).as_deref(), Some("/x/engine"));
        assert_eq!(executable("{}"), None);
    }
}
