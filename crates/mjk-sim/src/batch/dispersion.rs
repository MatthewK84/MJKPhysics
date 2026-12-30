//! What varies in a batch: numbers found in the text of an airframe file or a scenario, and the same
//! text with other numbers in their places. Everything else in the text stays as it is written.

use core::ops::Range;

use mjk_core::{EngineError, FieldPath};
use mjk_math::Xoshiro256StarStar;
use toml::Spanned;
use toml::de::{DeTable, DeValue};

use crate::config::Spread;

/// A draw is at most this many standard deviations from the middle.
pub const CUT: f64 = 3.0;

/// How often a draw beyond [`CUT`] is drawn again, which 1 in 370 is.
const DRAWS: usize = 32;

/// A value of a TOML document and where it is in the text.
type Node<'a, 'text> = &'a Spanned<DeValue<'text>>;

/// The file a varied number is in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum VariedFile {
    /// The airframe file.
    Airframe,
    /// The scenario or route.
    Scenario,
}

impl VariedFile {
    /// The name of its table in `[dispersions]`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Airframe => "airframe",
            Self::Scenario => "scenario",
        }
    }
}

/// A number that varies.
#[derive(Clone, Debug, PartialEq)]
pub struct VariedNumber {
    /// The file it is in.
    pub file: VariedFile,
    /// Its path there, with an index for an entry of a vector or matrix.
    pub path: String,
    /// The number written in the file, which is the middle of its draws.
    pub middle: f64,
    /// The standard deviation, in the unit of the file.
    pub deviation: f64,
    /// The name of the random stream it is drawn from: entries across a matrix's diagonal share one, so
    /// a symmetric matrix stays symmetric.
    stream: String,
    /// Where it is written.
    place: Range<usize>,
}

impl VariedNumber {
    /// The number in the run seeded with `seed`, Eq. (MC-2).
    #[must_use]
    pub fn draw(&self, seed: u64) -> f64 {
        let mut random = Xoshiro256StarStar::named(seed, &self.stream);
        let draws = (0..DRAWS).map(|_| random.next_gaussian());
        let z = draws.into_iter().find(|own| own.abs() <= CUT);
        self.middle + self.deviation * z.unwrap_or(0.0)
    }
}

/// `text` with `values` in the places of the numbers of `file` in `varied`.
#[must_use]
pub fn rewritten(
    text: &str,
    file: VariedFile,
    varied: &[VariedNumber],
    values: &[f64],
) -> Option<String> {
    let own = varied.iter().zip(values);
    let mut changes: Vec<_> = own.filter(|(number, _)| number.file == file).collect();
    if changes.is_empty() {
        return None;
    }
    changes.sort_by_key(|(number, _)| number.place.start);
    let mut parts = Vec::with_capacity(2 * changes.len() + 1);
    let mut from = 0;
    for (number, value) in changes {
        parts.push(text.get(from..number.place.start)?.to_owned());
        parts.push(format!("{value:?}"));
        from = number.place.end;
    }
    parts.push(text.get(from..)?.to_owned());
    Some(parts.concat())
}

/// A document in which numbers are looked up.
pub struct Document<'text> {
    /// The document's name, for errors.
    pub name: &'text str,
    /// The scenario's name: its `[dispersions]` are at fault if a number cannot vary.
    pub scenario: &'text str,
    /// What it is.
    pub file: VariedFile,
    /// Its text.
    pub text: &'text str,
}

impl Document<'_> {
    /// The error for the dispersion of `path`.
    fn refuse(&self, path: &str, reason: impl Into<String>) -> EngineError {
        let root = FieldPath::root().key("dispersions");
        let place = root.key(self.file.name()).key(path);
        EngineError::config(self.scenario, place, reason)
    }

    fn parse(&self) -> Result<Spanned<DeTable<'_>>, EngineError> {
        DeTable::parse(self.text).map_err(|error| {
            EngineError::config(self.name, FieldPath::root(), error.message().to_owned())
        })
    }

    /// Every number at `path`, which varies by `spread`.
    ///
    /// # Errors
    ///
    /// An [`EngineError`] naming the dispersion if there is nothing at `path`, if it is not made of
    /// numbers, or if `spread` has another number of entries.
    pub fn varied(&self, path: &str, spread: &Spread) -> Result<Vec<VariedNumber>, EngineError> {
        let root = self.parse()?;
        let found = self.find(root.get_ref(), path)?;
        let entries = entries(found);
        let count = entries.len();
        let deviations = spread.entries(count).ok_or_else(|| {
            let reason =
                format!("{path} has {count} entries, and needs a standard deviation for each");
            self.refuse(path, reason)
        })?;
        let each = entries.into_iter().zip(deviations);
        let varied = each.map(|(entry, deviation)| self.number(path, &entry, deviation));
        varied.collect()
    }

    /// Every number of the airframe file with an `uncertainty`, but for those `except` names.
    ///
    /// # Errors
    ///
    /// As [`Document::varied`].
    pub fn uncertain(
        &self,
        except: impl Fn(&str) -> bool,
    ) -> Result<Vec<VariedNumber>, EngineError> {
        let root = self.parse()?;
        let mut varied = Vec::new();
        for (path, table) in tables(root.get_ref()) {
            let (Some(value), Some(own)) = (table.get("value"), table.get("uncertainty")) else {
                continue;
            };
            if except(&path) {
                continue;
            }
            for (entry, spread) in entries(value).iter().zip(entries(own)) {
                let deviation = self.read(&path, spread.node)?.abs();
                varied.push(self.number(&path, entry, deviation)?);
            }
        }
        Ok(varied)
    }

    /// The value at `path`; that of a parameter, `{ value, unit }`, is its `value`.
    fn find<'a, 'own>(
        &self,
        root: &'a DeTable<'own>,
        path: &str,
    ) -> Result<Node<'a, 'own>, EngineError> {
        let mut steps = path.split('.');
        let first = steps.next().unwrap_or_default();
        let mut found = into_key(root, first);
        for step in steps {
            let table = found.and_then(|node| node.get_ref().as_table());
            found = table.and_then(|own| into_key(own, step));
        }
        let node = found.ok_or_else(|| {
            let reason = format!("there is no {path} in {}", self.name);
            self.refuse(path, reason)
        })?;
        let value = node.get_ref().as_table().and_then(|own| own.get("value"));
        Ok(value.unwrap_or(node))
    }

    fn number(
        &self,
        path: &str,
        entry: &Entry<'_, '_>,
        deviation: f64,
    ) -> Result<VariedNumber, EngineError> {
        Ok(VariedNumber {
            file: self.file,
            path: format!("{path}{}", entry.index),
            middle: self.read(path, entry.node)?,
            deviation,
            stream: format!("dispersion of {} {path}{}", self.file.name(), entry.shared),
            place: entry.node.span(),
        })
    }

    /// The number at `node`.
    fn read(&self, path: &str, node: Node<'_, '_>) -> Result<f64, EngineError> {
        let is_number = matches!(node.get_ref(), DeValue::Integer(_) | DeValue::Float(_));
        let written = self.text.get(node.span()).filter(|_| is_number);
        let value = written.and_then(|text| text.replace('_', "").parse::<f64>().ok());
        value.filter(|own| own.is_finite()).ok_or_else(|| {
            let reason = format!("only numbers vary, and {path} is not made of them");
            self.refuse(path, reason)
        })
    }
}

/// The value of `step` in `table`: a key, with any indexes behind it.
fn into_key<'a, 'own>(table: &'a DeTable<'own>, step: &str) -> Option<Node<'a, 'own>> {
    let mut parts = step.split('[');
    let mut found = table.get(parts.next()?)?;
    for part in parts {
        let index: usize = part.strip_suffix(']')?.parse().ok()?;
        found = found.get_ref().as_array()?.get(index)?;
    }
    Some(found)
}

/// A number of a vector or matrix.
struct Entry<'a, 'text> {
    node: Node<'a, 'text>,
    /// Its indexes, as `[1][2]`.
    index: String,
    /// The indexes of the entry whose random stream it shares.
    shared: String,
}

/// The entries of `node`, a matrix's row by row; `node` itself if it is not a list.
fn entries<'a, 'text>(node: Node<'a, 'text>) -> Vec<Entry<'a, 'text>> {
    let Some(rows) = node.get_ref().as_array() else {
        let (index, shared) = (String::new(), String::new());
        return vec![Entry {
            node,
            index,
            shared,
        }];
    };
    let mut all = Vec::new();
    for (row, own) in rows.iter().enumerate() {
        let Some(columns) = own.get_ref().as_array() else {
            all.push(Entry {
                node: own,
                index: format!("[{row}]"),
                shared: format!("[{row}]"),
            });
            continue;
        };
        all.extend(columns.iter().enumerate().map(|(column, entry)| Entry {
            node: entry,
            index: format!("[{row}][{column}]"),
            shared: format!("[{}][{}]", row.min(column), row.max(column)),
        }));
    }
    all
}

/// Every table below `root` with its path, in the order of their paths.
fn tables<'a, 'text>(root: &'a DeTable<'text>) -> Vec<(String, &'a DeTable<'text>)> {
    let mut found = Vec::new();
    let mut open = vec![(String::new(), root)];
    // bound: one pass per table of the document
    while let Some((path, table)) = open.pop() {
        for (key, node) in table {
            let below = if path.is_empty() {
                key.get_ref().to_string()
            } else {
                format!("{path}.{}", key.get_ref())
            };
            let each = node.get_ref().as_array().into_iter().flatten().enumerate();
            let listed = each.filter_map(|(index, own)| {
                Some((format!("{below}[{index}]"), own.get_ref().as_table()?))
            });
            open.extend(listed);
            open.extend(node.get_ref().as_table().map(|own| (below, own)));
        }
        found.push((path, table));
    }
    found.sort_by(|one, other| one.0.cmp(&other.0));
    found
}
