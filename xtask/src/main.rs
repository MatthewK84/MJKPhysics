//! Repository automation. Run tasks with `cargo xtask <task>`.
//!
//! Tasks:
//! - `layering`: checks that workspace crates only depend on what their layer allows.
//! - `equations`: checks equation IDs in `docs/src` and their citations in code.
//! - `standards`: the Power of Ten checks clippy cannot express (recursion, loop bounds,
//!   macros, pointers, assertion density).
//! - `links`: checks that the documents' links lead somewhere and that every public model has a page.
//! - `release`: checks that every file says the same version, and prints its tag; or prints what a release
//!   needs to come with: its notes from the change log, and the licenses of the crates in the program.
//! - `bench`: how fast the engine runs on this machine, natively and in WebAssembly.

mod bench;
mod equations;
mod files;
mod layering;
mod links;
mod metadata;
mod models;
mod release;
mod standards;

use std::collections::BTreeMap;
use std::path::Path;
use std::process::ExitCode;
use std::{fs, io};

use release::Versioned;

const USAGE: &str = "usage: cargo xtask <layering | equations | links | standards | bench [--book] | release <check | notes | licenses>>";

fn main() -> ExitCode {
    let words: Vec<String> = std::env::args().skip(1).collect();
    let words: Vec<&str> = words.iter().map(String::as_str).collect();
    match words.as_slice() {
        ["layering"] => run_layering(),
        ["equations"] => run_equations(),
        ["links"] => run_links(),
        ["standards"] => run_standards(),
        ["bench"] => run_bench(false),
        ["bench", "--book"] => run_bench(true),
        ["release", "check"] => print_or_fail(release_tag()),
        ["release", "notes"] => print_or_fail(release_notes()),
        ["release", "licenses"] => print_or_fail(release::licenses()),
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

fn print_or_fail(text: Result<String, String>) -> ExitCode {
    match text {
        Ok(text) => {
            println!("{text}");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}

/// The tag of the version that every file agrees on.
fn release_tag() -> Result<String, String> {
    let files = Versioned::read(&files::repo_root()).map_err(|error| error.to_string())?;
    let problems = files.problems()?;
    if problems.is_empty() {
        return Ok(format!("v{}", files.version()?));
    }
    Err(problems.join("\nerror: "))
}

fn release_notes() -> Result<String, String> {
    let files = Versioned::read(&files::repo_root()).map_err(|error| error.to_string())?;
    let version = files.version()?;
    files
        .notes(&version)
        .ok_or_else(|| format!("CHANGELOG.md has nothing about {version}"))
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

/// Files outside the book's pages that the link check reads too.
const DOCUMENTS: &[&str] = &["README.md", "CONTRIBUTING.md", links::SETTINGS];

/// Every page of the book and the other documents, by path.
fn documents(root: &Path) -> io::Result<BTreeMap<String, String>> {
    let mut pages: BTreeMap<String, String> = files::read_tree(root, "docs/src", "md")?
        .into_iter()
        .collect();
    for name in DOCUMENTS {
        let text = fs::read_to_string(root.join(name))?;
        pages.insert((*name).to_owned(), text);
    }
    Ok(pages)
}

/// Every problem with the documents' links and with models that no page names.
fn link_problems(root: &Path, pages: &BTreeMap<String, String>) -> io::Result<Vec<String>> {
    let mut problems = links::check(pages, |path| root.join(path).exists());
    for name in models::CRATES {
        let source = fs::read_to_string(root.join("crates").join(name).join("src/lib.rs"))?;
        let library = name.replace('-', "_");
        let missing = models::undocumented(pages, &library, &source);
        problems.extend(missing.map_err(io::Error::other)?);
    }
    Ok(problems)
}

fn run_links() -> ExitCode {
    let root = files::repo_root();
    let checked = documents(&root)
        .and_then(|pages| link_problems(&root, &pages).map(|problems| (pages.len(), problems)));
    let (count, problems) = match checked {
        Ok(checked) => checked,
        Err(error) => {
            eprintln!("error: reading the documents: {error}");
            return ExitCode::FAILURE;
        }
    };
    if problems.is_empty() {
        println!("links ok: {count} files checked");
        return ExitCode::SUCCESS;
    }
    for problem in &problems {
        eprintln!("link problem: {problem}");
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
