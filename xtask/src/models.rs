//! Part of `cargo xtask links`: every public module of the crates that hold the engine's models is
//! named by a page of the book, as `mjk_aero::rotor` or by an item that it exports, such as
//! `mjk_contact::HeightField` ([#80](https://github.com/MatthewK84/MJKPhysics/issues/80)).

use std::collections::{BTreeMap, BTreeSet};

use syn::{Item, UseTree, Visibility};

/// The crates whose public modules are models.
pub const CRATES: [&str; 6] = [
    "mjk-dynamics",
    "mjk-env",
    "mjk-aero",
    "mjk-contact",
    "mjk-control",
    "mjk-sensors",
];

/// The names that one tree of a `use` brings in, its own first word left out.
fn exported(tree: &UseTree) -> (String, Vec<String>) {
    let UseTree::Path(path) = tree else {
        return (String::new(), Vec::new());
    };
    let name = |own: &UseTree| match own {
        UseTree::Name(plain) => Some(plain.ident.to_string()),
        UseTree::Rename(other) => Some(other.rename.to_string()),
        _ => None,
    };
    let names = match path.tree.as_ref() {
        UseTree::Group(group) => group.items.iter().filter_map(name).collect(),
        one => name(one).into_iter().collect(),
    };
    (path.ident.to_string(), names)
}

/// The public modules of a crate's `lib.rs`, each with the names that a page may call it by.
fn modules(source: &str) -> Result<BTreeMap<String, BTreeSet<String>>, syn::Error> {
    let file = syn::parse_file(source)?;
    let mut found = BTreeMap::new();
    let public = |visibility: &Visibility| matches!(visibility, Visibility::Public(_));
    for item in &file.items {
        if let Item::Mod(own) = item
            && public(&own.vis)
        {
            let name = own.ident.to_string();
            found.insert(name.clone(), BTreeSet::from([name]));
        }
    }
    for item in &file.items {
        let Item::Use(own) = item else { continue };
        let (module, names) = exported(&own.tree);
        if let Some(known) = found.get_mut(&module) {
            known.extend(names);
        }
    }
    Ok(found)
}

/// Every name that `pages` call by the crate `library`'s path.
fn named<'a>(pages: impl Iterator<Item = &'a String>, library: &str) -> BTreeSet<String> {
    let path = format!("{library}::");
    let mut names = BTreeSet::new();
    for page in pages {
        for rest in page.split(path.as_str()).skip(1) {
            let group = rest.strip_prefix('{').and_then(|own| own.split_once('}'));
            let words = group.map_or(rest, |(own, _)| own);
            let most = if group.is_some() { usize::MAX } else { 1 };
            let split = words.split(|letter: char| !letter.is_alphanumeric() && letter != '_');
            let own = split.filter(|word| !word.is_empty()).take(most);
            names.extend(own.map(str::to_owned));
        }
    }
    names
}

/// The public modules of `library`, whose `lib.rs` is `source`, that no page names.
///
/// # Errors
///
/// If `source` is not Rust.
pub fn undocumented(
    pages: &BTreeMap<String, String>,
    library: &str,
    source: &str,
) -> Result<Vec<String>, syn::Error> {
    let known = named(pages.values(), library);
    let all = modules(source)?.into_iter();
    let missing = all.filter(|(_, names)| names.is_disjoint(&known));
    Ok(missing
        .map(|(module, _)| format!("{library}::{module}: no page of the book names it"))
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_module_is_named_by_its_path_or_by_what_it_exports() {
        let source = "pub mod rotor;\npub mod shape;\npub mod tree;\npub mod lost;\nmod own;\n\
                      pub use shape::{Shape, Hull as Solid};\npub use tree::Tree;\npub use own::Own;";
        let page = "`mjk_x::rotor::Blade`, `mjk_x::{Solid, Other}` and [`mjk_x::Tree`](t.md); lost";
        let pages = BTreeMap::from([("a.md".to_owned(), page.to_owned())]);
        let found = undocumented(&pages, "mjk_x", source).expect("Rust");
        assert_eq!(found, ["mjk_x::lost: no page of the book names it"]);
        assert!(undocumented(&pages, "mjk_x", "pub mod").is_err());
    }
}
