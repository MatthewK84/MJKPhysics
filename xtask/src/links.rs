//! `cargo xtask links`: every link from the book, the README and the contributing guide to our own
//! pages and files leads somewhere, and every public model has a page
//! ([#80](https://github.com/MatthewK84/MJKPhysics/issues/80)).
//!
//! Links to other sites are not followed: whether those answer says nothing about a change, and a
//! check that depends on them fails at random.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Component, Path, PathBuf};

use crate::equations::tags_in_markdown;

/// The book's address, whose pages are the book's own files.
const SITE: &str = "https://matthewk84.github.io/MJKPhysics/";

/// Where GitHub shows the repository's files.
const FILES: &str = "https://github.com/MatthewK84/MJKPhysics/blob/main/";

/// Where GitHub shows its folders.
const FOLDERS: &str = "https://github.com/MatthewK84/MJKPhysics/tree/main/";

/// The book's pages, from the repository root.
const BOOK: &str = "docs/src";

/// The book's settings.
pub const SETTINGS: &str = "docs/book.toml";

/// The demo, which CI builds into the book's folder.
const DEMO: &str = "docs/src/demo";

/// A page's lines outside its blocks of code, numbered from 1.
fn prose(text: &str) -> Vec<(usize, &str)> {
    let mut fence: Option<&str> = None;
    let mut kept = Vec::new();
    for (number, line) in text.lines().enumerate() {
        let start = line.trim_start();
        let ticks = start.len() - start.trim_start_matches('`').len();
        let mark = start.get(..ticks).unwrap_or_default();
        match fence {
            Some(open) if ticks >= open.len() && start.len() == ticks => fence = None,
            Some(_) => {}
            None if ticks >= 3 => fence = Some(mark),
            None => kept.push((number + 1, line)),
        }
    }
    kept
}

/// `line` without what stands between backticks.
fn without_code(line: &str) -> String {
    let parts: Vec<&str> = line.split('`').step_by(2).collect();
    parts.concat()
}

/// What follows each `start` in `line`, up to `end`.
fn between<'a>(line: &'a str, start: &'a str, end: char) -> impl Iterator<Item = &'a str> {
    let rest = line.split(start).skip(1);
    rest.filter_map(move |own| own.split_once(end).map(|(target, _)| target))
}

/// Every link of a page with its line.
fn links(text: &str) -> Vec<(usize, String)> {
    let mut found = Vec::new();
    for (number, line) in prose(text) {
        let plain = without_code(line);
        let inline = between(&plain, "](", ')');
        let html = between(&plain, "href=\"", '"').chain(between(&plain, "src=\"", '"'));
        found.extend(inline.chain(html).map(|target| (number, target.to_owned())));
        let defined = plain.split_once("]: ").filter(|_| plain.starts_with('['));
        found.extend(defined.map(|(_, target)| (number, target.trim().to_owned())));
    }
    found
}

/// The words of a heading as a reader sees them: a link's text without its address.
fn shown(heading: &str) -> String {
    let mut words = String::new();
    for (count, part) in heading.split("](").enumerate() {
        let own = match part.split_once(')') {
            Some((_, rest)) if count > 0 => rest,
            _ => part,
        };
        words.push_str(own);
    }
    words
}

/// The anchor that the book and GitHub give a heading.
fn anchor(heading: &str) -> String {
    let kept = shown(heading).trim().to_lowercase();
    kept.chars()
        .filter(|letter| letter.is_alphanumeric() || " -_".contains(*letter))
        .map(|letter| if letter == ' ' { '-' } else { letter })
        .collect()
}

/// Every anchor of a page: its headings', numbered where two are the same, and its equations'.
fn anchors(text: &str) -> BTreeSet<String> {
    let mut seen: BTreeMap<String, u32> = BTreeMap::new();
    let equations = tags_in_markdown(text);
    let mut found: BTreeSet<String> = equations.iter().map(|(id, _)| format!("eq-{id}")).collect();
    for (_, line) in prose(text) {
        found.extend(between(line, "id=\"", '"').map(str::to_owned));
        let words = line.trim_start_matches('#');
        let level = line.len() - words.len();
        if !(1..=6).contains(&level) || !words.starts_with(' ') {
            continue;
        }
        let own = anchor(words);
        let count = seen.entry(own.clone()).or_insert(0);
        found.insert(match *count {
            0 => own,
            number => format!("{own}-{number}"),
        });
        *count += 1;
    }
    found
}

/// `path` without its `.` and `..`.
fn tidy(path: &Path) -> PathBuf {
    let mut parts = PathBuf::new();
    for part in path.components() {
        match part {
            Component::CurDir => {}
            Component::ParentDir => {
                parts.pop();
            }
            _ => parts.push(part),
        }
    }
    parts
}

/// Where in the repository a link of `page` leads, and the anchor there; `None` if to another site.
fn destination(page: &str, target: &str) -> Option<(PathBuf, String)> {
    let (address, own) = target.split_once('#').unwrap_or((target, ""));
    let path = if let Some(rest) = address.strip_prefix(SITE) {
        let file = match rest.strip_suffix(".html") {
            Some("index") => "README.md".to_owned(),
            Some(stem) => format!("{stem}.md").replace("/index.md", "/README.md"),
            None if rest.is_empty() || rest.starts_with("demo") => rest.to_owned(),
            None => format!("{rest}README.md"),
        };
        Path::new(BOOK).join(file)
    } else if let Some(rest) = address
        .strip_prefix(FILES)
        .or(address.strip_prefix(FOLDERS))
    {
        PathBuf::from(rest)
    } else if address.contains("://") || address.starts_with("mailto:") {
        return None;
    } else if address.is_empty() {
        PathBuf::from(page)
    } else {
        Path::new(page).parent()?.join(address)
    };
    Some((tidy(&path), own.to_owned()))
}

/// `text` with the pages it includes in their places.
fn whole(page: &str, text: &str, pages: &BTreeMap<String, String>) -> String {
    let folder = Path::new(page).parent().unwrap_or(Path::new(""));
    let lines: Vec<String> = text
        .lines()
        .map(|line| {
            let file = between(line, "{{#include ", '}').next();
            let included = file.and_then(|file| {
                let path = tidy(&folder.join(file));
                pages.get(path.to_string_lossy().as_ref())
            });
            format!("{}\n", included.map_or(line, String::as_str))
        })
        .collect();
    lines.concat()
}

/// What is wrong with a link of `page`, if anything is.
fn problem(
    page: &str,
    target: &str,
    pages: &BTreeMap<String, String>,
    exists: impl Fn(&Path) -> bool,
) -> Option<String> {
    let (path, own) = destination(page, target)?;
    let name = path.to_string_lossy().into_owned();
    if name.starts_with(DEMO) {
        return None;
    }
    let from_book = page.starts_with(BOOK) && !target.contains("://");
    if from_book && !name.starts_with(BOOK) {
        return Some("leads out of the book, whose site has nothing there".to_owned());
    }
    if !exists(&path) {
        return Some("leads to nothing".to_owned());
    }
    let text = pages.get(&name).filter(|_| !own.is_empty())?;
    let there = anchors(&whole(&name, text, pages));
    (!there.contains(&own)).then(|| format!("{name} has no heading for #{own}"))
}

/// Every problem with the links of `pages`, by path from the repository's root; `exists` tells whether
/// a path there does.
pub fn check(pages: &BTreeMap<String, String>, exists: impl Fn(&Path) -> bool) -> Vec<String> {
    let mut problems = Vec::new();
    for (page, text) in pages {
        for (line, target) in links(text) {
            let wrong = problem(page, &target, pages, &exists);
            problems.extend(wrong.map(|why| format!("{page}:{line}: {target} {why}")));
        }
    }
    problems.extend(unlisted(pages));
    problems.extend(unredirected(pages));
    problems
}

/// Folders whose README.md the book writes as index.html, but links to as README.html, without a
/// redirect from there.
fn unredirected(pages: &BTreeMap<String, String>) -> Vec<String> {
    let settings = pages.get(SETTINGS).map_or("", String::as_str);
    let folders = pages
        .keys()
        .filter_map(|page| page.strip_prefix(BOOK)?.strip_suffix("README.md"));
    folders
        .map(|folder| format!("\"{folder}README.html\" = \"index.html\""))
        .filter(|line| !settings.contains(line.as_str()))
        .map(|line| format!("{SETTINGS}: [output.html.redirect] lacks {line}"))
        .collect()
}

/// Pages of the book that its summary does not list, and so nobody can open. A page that another
/// one includes is part of that one.
fn unlisted(pages: &BTreeMap<String, String>) -> Vec<String> {
    let summary = format!("{BOOK}/SUMMARY.md");
    let listed: BTreeSet<PathBuf> = pages
        .get(&summary)
        .map(|text| links(text))
        .unwrap_or_default()
        .into_iter()
        .filter_map(|(_, target)| destination(&summary, &target))
        .map(|(path, _)| path)
        .collect();
    let included: BTreeSet<PathBuf> = pages
        .iter()
        .flat_map(|(page, text)| {
            let folder = Path::new(page).parent().unwrap_or(Path::new(""));
            between(text, "{{#include ", '}').map(move |file| tidy(&folder.join(file)))
        })
        .collect();
    let own = pages.keys().filter(|page| page.starts_with(BOOK));
    own.filter(|page| **page != summary)
        .filter(|page| !listed.contains(Path::new(page)) && !included.contains(Path::new(page)))
        .map(|page| format!("{page}: neither in SUMMARY.md nor included by a page"))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pages(own: &[(&str, &str)]) -> BTreeMap<String, String> {
        let named = own
            .iter()
            .map(|(name, text)| (name.to_string(), text.to_string()));
        named.collect()
    }

    fn problems(own: &[(&str, &str)]) -> Vec<String> {
        let all = pages(own);
        check(&all, |path| {
            all.contains_key(path.to_string_lossy().as_ref()) || path == Path::new("LICENSE")
        })
    }

    const SUMMARY: (&str, &str) = ("docs/src/SUMMARY.md", "- [A](a.md)\n- [B](b/README.md)\n");

    #[test]
    fn good_links_pass() {
        let a = "# A page\n[b](b/README.md#two-words) [here](#a-page) [c](b/README.md#same-1)\n\
                 [web](https://example.com/none#x) [demo](demo/index.html?x=1)\n\
                 ```\n[no](none.md)\n```\n`[no](none.md)` {{#include part.md}}\n";
        let b = "## Two `words`\n# Same\n# Same\n[up](../a.md#a-page) [part](../a.md#included)\n";
        let readme = "[a](https://matthewk84.github.io/MJKPhysics/a.html#a-page)\n\
                      [b](https://matthewk84.github.io/MJKPhysics/b/) [l](LICENSE)\n";
        let own = [
            SUMMARY,
            ("docs/src/a.md", a),
            ("docs/src/b/README.md", b),
            ("docs/src/part.md", "# Included\n"),
            ("README.md", readme),
            (SETTINGS, "\"/b/README.html\" = \"index.html\"\n"),
        ];
        assert_eq!(problems(&own), Vec::<String>::new());
    }

    #[test]
    fn each_wrong_link_is_told_with_its_line() {
        let a = "# A\n[gone](gone.md)\n[anchor](#b)\n[out](../../LICENSE)\n<img src=\"x.svg\">\n";
        let own = [
            ("docs/src/SUMMARY.md", "- [A](a.md)\n"),
            ("docs/src/a.md", a),
            ("docs/src/lost.md", "# Lost\n"),
        ];
        let found = problems(&own);
        assert_eq!(
            found,
            [
                "docs/src/a.md:2: gone.md leads to nothing",
                "docs/src/a.md:3: #b docs/src/a.md has no heading for #b",
                "docs/src/a.md:4: ../../LICENSE leads out of the book, whose site has nothing there",
                "docs/src/a.md:5: x.svg leads to nothing",
                "docs/src/lost.md: neither in SUMMARY.md nor included by a page",
            ]
        );
    }

    #[test]
    fn a_folders_page_needs_its_redirect() {
        let own = [
            ("docs/src/SUMMARY.md", "[I](README.md)\n"),
            ("docs/src/README.md", "# I\n"),
        ];
        let line = "\"/README.html\" = \"index.html\"";
        let lacks = format!("{SETTINGS}: [output.html.redirect] lacks {line}");
        assert_eq!(problems(&own), [lacks]);
    }

    #[test]
    fn headings_have_the_books_anchors() {
        let text = "# RK4, [the `method`](x.md) (#12)\n####### no\n#no\n<a id=\"own\"></a>\n\
                    ```math\nx \\\\text{(AB-1)}\n```\n";
        let found: Vec<String> = anchors(text).into_iter().collect();
        assert_eq!(found, ["eq-AB-1", "own", "rk4-the-method-12"]);
    }

    #[test]
    fn a_longer_fence_holds_a_shorter_one() {
        let text = "````markdown\n```math\n```\n[no](x)\n````\n[yes](y)\n[z]: z.md\n";
        let found: Vec<String> = links(text).into_iter().map(|(_, target)| target).collect();
        assert_eq!(found, ["y", "z.md"]);
    }
}
