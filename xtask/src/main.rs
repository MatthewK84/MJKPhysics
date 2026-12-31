//! Repository automation. Run tasks with `cargo xtask <task>`.
//!
//! Tasks:
//! - `layering`: checks that workspace crates only depend on what their layer allows.
//! - `equations`: checks equation IDs in `docs/src` and their citations in code.
//! - `standards`: the Power of Ten checks clippy cannot express (recursion, loop bounds,
//!   macros, pointers, assertion density).
//! - `bench`: how fast the engine runs on this machine, natively and in WebAssembly.

mod bench;
mod equations;
mod files;
mod layering;
mod metadata;
mod standards;

use std::process::ExitCode;

const USAGE: &str = "usage: cargo xtask <layering | equations | standards | bench [--book]>";

fn main() -> ExitCode {
    let words: Vec<String> = std::env::args().skip(1).collect();
    let words: Vec<&str> = words.iter().map(String::as_str).collect();
    match words.as_slice() {
        ["layering"] => run_layering(),
        ["equations"] => run_equations(),
        ["standards"] => run_standards(),
        ["bench"] => run_bench(false),
        ["bench", "--book"] => run_bench(true),
        ["--help" | "-h"] => {
            println!("{USAGE}");
            ExitCode::SUCCESS
        }
        _ => {
            eprintln!("{USAGE}");
            ExitCode::from(2)
        }
    }
}

fn run_layering() -> ExitCode {
    let packages = match metadata::workspace_packages() {
        Ok(packages) => packages,
        Err(error) => {
            eprintln!("error: {error}");
            return ExitCode::FAILURE;
        }
    };
    let violations = layering::check(&packages);
    if violations.is_empty() {
        println!("layering ok: {} workspace crates checked", packages.len());
        return ExitCode::SUCCESS;
    }
    for violation in &violations {
        eprintln!("layering violation: {violation}");
    }
    ExitCode::FAILURE
}

/// Source trees whose comments may cite equations, as (directory, file extension).
const CITING_SOURCES: &[(&str, &str)] = &[("crates", "rs"), ("viewer/src", "ts")];

fn run_equations() -> ExitCode {
    let root = files::repo_root();
    let docs = match files::read_tree(&root, "docs/src", "md") {
        Ok(docs) => docs,
        Err(error) => {
            eprintln!("error: reading docs/src: {error}");
            return ExitCode::FAILURE;
        }
    };
    let mut sources = Vec::new();
    for (dir, extension) in CITING_SOURCES {
        match files::read_tree(&root, dir, extension) {
            Ok(found) => sources.extend(found),
            Err(error) => {
                eprintln!("error: reading {dir}: {error}");
                return ExitCode::FAILURE;
            }
        }
    }
    let problems = equations::check(&docs, &sources);
    if problems.is_empty() {
        let tagged: usize = docs
            .iter()
            .map(|(_, text)| equations::tags_in_markdown(text).len())
            .sum();
        println!(
            "equations ok: {tagged} tagged equations in {} pages, {} source files checked",
            docs.len(),
            sources.len()
        );
        return ExitCode::SUCCESS;
    }
    for problem in &problems {
        eprintln!("equation problem: {problem}");
    }
    ExitCode::FAILURE
}

fn run_bench(book: bool) -> ExitCode {
    match bench::run(&files::repo_root(), book) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run_standards() -> ExitCode {
    match standards::run(&files::repo_root()) {
        Ok(0) => {
            println!("standards ok");
            ExitCode::SUCCESS
        }
        Ok(count) => {
            eprintln!("{count} standards problem(s)");
            ExitCode::FAILURE
        }
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}
