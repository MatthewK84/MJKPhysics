//! What a release needs to agree on (#85): one version everywhere, notes for it in the change log, and
//! the licenses of the crates that the program is built from.

use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::path::Path;
use std::{fs, io};

use serde_json::Value;

use crate::metadata;

/// The program that a release brings.
const PROGRAM: &str = "mjk-cli";
/// Beginnings of the names of files with a license.
const LICENSE_FILES: &[&str] = &["license", "copying", "copyright", "notice", "unlicense"];

/// Every file that says the project's version.
#[derive(Debug, Clone, Default)]
pub struct Versioned {
    /// `Cargo.toml` of the workspace.
    pub cargo: String,
    /// `viewer/package.json`.
    pub viewer: String,
    /// `viewer/package-lock.json`.
    pub viewer_lock: String,
    /// `CITATION.cff`.
    pub citation: String,
    /// `CHANGELOG.md`.
    pub changelog: String,
}

impl Versioned {
    /// Reads them from the repository at `root`.
    pub fn read(root: &Path) -> io::Result<Self> {
        let text = |path: &str| {
            fs::read_to_string(root.join(path))
                .map_err(|error| io::Error::new(error.kind(), format!("{path}: {error}")))
        };
        Ok(Self {
            cargo: text("Cargo.toml")?,
            viewer: text("viewer/package.json")?,
            viewer_lock: text("viewer/package-lock.json")?,
            citation: text("CITATION.cff")?,
            changelog: text("CHANGELOG.md")?,
        })
    }

    /// The version of the workspace's crates.
    pub fn version(&self) -> Result<String, String> {
        let manifest: toml::Table =
            toml::from_str(&self.cargo).map_err(|error| format!("Cargo.toml: {error}"))?;
        manifest
            .get("workspace")
            .and_then(|workspace| workspace.get("package"))
            .and_then(|package| package.get("version"))
            .and_then(toml::Value::as_str)
            .map(str::to_owned)
            .ok_or_else(|| "Cargo.toml: no workspace.package.version".to_owned())
    }

    /// What the change log says about `version`, without its heading.
    pub fn notes(&self, version: &str) -> Option<String> {
        let heading = format!("## {version} ");
        let mut lines = self.changelog.lines();
        lines.find(|line| line.starts_with(&heading))?;
        let notes: Vec<&str> = lines.take_while(|line| !line.starts_with("## ")).collect();
        let notes = notes.join("\n").trim().to_owned();
        (!notes.is_empty()).then_some(notes)
    }

    /// Every place that does not agree with the version of the crates.
    pub fn problems(&self) -> Result<Vec<String>, String> {
        let version = self.version()?;
        let places = [
            (
                "viewer/package.json",
                json_version(&self.viewer, "/version"),
            ),
            (
                "viewer/package-lock.json",
                json_version(&self.viewer_lock, "/version"),
            ),
            (
                "viewer/package-lock.json, its first package",
                json_version(&self.viewer_lock, "/packages//version"),
            ),
            ("CITATION.cff", cited_version(&self.citation)),
        ];
        let mut problems: Vec<String> = places
            .into_iter()
            .filter(|(_, found)| found.as_deref() != Some(version.as_str()))
            .map(|(place, found)| {
                let found = found.unwrap_or_else(|| "none".to_owned());
                format!("{place}: version {found}, but the crates are at {version}")
            })
            .collect();
        if self.notes(&version).is_none() {
            problems.push(format!("CHANGELOG.md: nothing under `## {version} (date)`"));
        }
        Ok(problems)
    }
}

fn json_version(text: &str, pointer: &str) -> Option<String> {
    let value: Value = serde_json::from_str(text).ok()?;
    value.pointer(pointer)?.as_str().map(str::to_owned)
}

fn cited_version(text: &str) -> Option<String> {
    let version = text
        .lines()
        .find_map(|line| line.strip_prefix("version:"))?;
    Some(version.trim().trim_matches('"').to_owned())
}

/// A crate that others wrote: its name with its version, its license's name and where it is.
type Crate = (String, String, String);

/// The packages that `package` needs to run, as `cargo metadata` resolved them, by ID.
fn needed(metadata: &Value, package: &str) -> Option<BTreeSet<String>> {
    let nodes = metadata.pointer("/resolve/nodes")?.as_array()?;
    let mut found = BTreeSet::new();
    let mut open = vec![package.to_owned()];
    // bound: each package is opened once, because `found` keeps those that were.
    while let Some(id) = open.pop() {
        if !found.insert(id.clone()) {
            continue;
        }
        let node = nodes.iter().find(|node| node["id"].as_str() == Some(&id))?;
        let dependencies = node["deps"].as_array()?.iter().filter(|dependency| {
            let kinds = dependency["dep_kinds"].as_array();
            kinds.is_some_and(|kinds| kinds.iter().any(|kind| kind["kind"].is_null()))
        });
        open.extend(dependencies.filter_map(|it| it["pkg"].as_str().map(str::to_owned)));
    }
    Some(found)
}

/// The crates by others that the program is built from.
fn crates(metadata: &Value) -> Option<Vec<Crate>> {
    let packages = metadata["packages"].as_array()?;
    let program = packages
        .iter()
        .find(|package| package["name"].as_str() == Some(PROGRAM))?;
    let needed = needed(metadata, program["id"].as_str()?)?;
    let theirs = packages.iter().filter(|package| {
        // A crate of this workspace has no source.
        let is_needed = package["id"].as_str().is_some_and(|id| needed.contains(id));
        is_needed && !package["source"].is_null()
    });
    theirs
        .map(|package| {
            let name = format!(
                "{} {}",
                package["name"].as_str()?,
                package["version"].as_str()?
            );
            let license = package["license"].as_str()?.to_owned();
            Some((name, license, package["manifest_path"].as_str()?.to_owned()))
        })
        .collect()
}

/// The license files beside a crate's manifest, in the order of their names.
fn license_texts(manifest: &Path) -> io::Result<Vec<(String, String)>> {
    let folder = manifest.parent().unwrap_or(manifest);
    let mut texts = Vec::new();
    for entry in fs::read_dir(folder)? {
        let entry = entry?;
        let name = entry.file_name().to_string_lossy().into_owned();
        let lower = name.to_lowercase();
        let is_license = LICENSE_FILES.iter().any(|start| lower.starts_with(start));
        if is_license && entry.file_type()?.is_file() {
            texts.push((name, fs::read_to_string(entry.path())?));
        }
    }
    texts.sort();
    Ok(texts)
}

/// The licenses of every crate by others that the program is built from, as one text.
pub fn licenses() -> Result<String, String> {
    let metadata = metadata::resolved_metadata().map_err(|error| error.to_string())?;
    let crates = crates(&metadata).ok_or("unexpected cargo metadata shape")?;
    let mut text =
        "The program mjk contains these crates, each under the license named.\n".to_owned();
    for (name, license, manifest) in crates {
        let files =
            license_texts(Path::new(&manifest)).map_err(|error| format!("{name}: {error}"))?;
        if files.is_empty() {
            return Err(format!("{name}: no license file beside {manifest}"));
        }
        for (file, words) in files {
            let rule = "=".repeat(72);
            write!(
                text,
                "\n{rule}\n{name} ({license}): {file}\n{rule}\n\n{words}"
            )
            .map_err(|error| error.to_string())?;
        }
    }
    Ok(text)
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::{Versioned, crates};

    fn agreeing() -> Versioned {
        Versioned {
            cargo: "[workspace.package]\nversion = \"1.2.3\"\n".to_owned(),
            viewer: r#"{"version": "1.2.3"}"#.to_owned(),
            viewer_lock: r#"{"version": "1.2.3", "packages": {"": {"version": "1.2.3"}}}"#
                .to_owned(),
            citation: "title: \"X\"\nversion: 1.2.3\n".to_owned(),
            changelog:
                "# Changes\n\n## 1.2.3 (2026-01-02)\n\nNew.\n\n## 1.2.2 (2026-01-01)\n\nOld.\n"
                    .to_owned(),
        }
    }

    #[test]
    fn files_that_agree_have_no_problem() {
        assert_eq!(agreeing().problems(), Ok(Vec::new()));
        assert_eq!(agreeing().notes("1.2.3").as_deref(), Some("New."));
        assert_eq!(agreeing().notes("1.2.2").as_deref(), Some("Old."));
    }

    #[test]
    fn each_file_that_lags_behind_is_named() {
        let bumped = Versioned {
            cargo: "[workspace.package]\nversion = \"1.3.0\"\n".to_owned(),
            ..agreeing()
        };
        let problems = bumped.problems().expect("the manifest has a version");
        assert_eq!(problems.len(), 5, "{problems:?}");
        assert!(problems.first().is_some_and(
            |it| it == "viewer/package.json: version 1.2.3, but the crates are at 1.3.0"
        ));
        assert!(
            problems
                .last()
                .is_some_and(|it| it.starts_with("CHANGELOG.md"))
        );
    }

    #[test]
    fn a_version_without_notes_is_a_problem() {
        let silent = Versioned {
            changelog: "## 1.2.3 (2026-01-02)\n\n## 1.2.2 (2026-01-01)\n\nOld.\n".to_owned(),
            ..agreeing()
        };
        assert_eq!(silent.problems().map(|it| it.len()), Ok(1));
        assert!(Versioned::default().problems().is_err());
    }

    #[test]
    fn only_what_the_program_runs_with_is_listed() {
        let package = |name: &str, source: Option<&str>| {
            json!({"id": name, "name": name, "version": "1.0.0", "license": "MIT",
                "source": source, "manifest_path": format!("/{name}/Cargo.toml")})
        };
        let edge = |to: &str, kind: Option<&str>| json!({"pkg": to, "dep_kinds": [{"kind": kind}]});
        let metadata = json!({
            "packages": [package("mjk-cli", None), package("mjk-sim", None),
                package("far", Some("registry")), package("tests", Some("registry"))],
            "resolve": {"nodes": [
                {"id": "mjk-cli", "deps": [edge("mjk-sim", None), edge("tests", Some("dev"))]},
                {"id": "mjk-sim", "deps": [edge("far", None)]},
                {"id": "far", "deps": []},
                {"id": "tests", "deps": []},
            ]},
        });
        let names: Option<Vec<String>> =
            crates(&metadata).map(|found| found.into_iter().map(|(name, ..)| name).collect());
        assert_eq!(names, Some(vec!["far 1.0.0".to_owned()]));
    }
}
