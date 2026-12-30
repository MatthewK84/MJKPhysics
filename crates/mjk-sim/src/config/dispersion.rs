//! The `[dispersions]` table of a scenario or route: what varies from run to run in a batch
//! ([#77](https://github.com/MatthewK84/MJKPhysics/issues/77)). One flight on its own ignores it.

use std::collections::BTreeMap;
use std::fmt;

use mjk_core::{EngineError, FieldPath};
use serde::de::{Deserializer, SeqAccess, Visitor};
use serde::{Deserialize, de};

/// A `[dispersions]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DispersionsConfig {
    /// True if every number of the airframe file with an `uncertainty` varies by it, which it does if
    /// absent.
    #[serde(default = "varies")]
    pub uncertainties: bool,
    /// How far numbers of the airframe file vary, by their paths, in the units of the file.
    #[serde(default)]
    pub airframe: BTreeMap<String, Spread>,
    /// How far numbers of the scenario vary, by their paths.
    #[serde(default)]
    pub scenario: BTreeMap<String, Spread>,
}

const fn varies() -> bool {
    true
}

impl Default for DispersionsConfig {
    fn default() -> Self {
        Self {
            uncertainties: varies(),
            airframe: BTreeMap::new(),
            scenario: BTreeMap::new(),
        }
    }
}

/// Standard deviations.
#[derive(Clone, Debug, PartialEq)]
pub enum Spread {
    /// The same for every entry.
    Same(f64),
    /// One for each entry, a matrix's row by row.
    Each(Vec<f64>),
}

impl Spread {
    /// The standard deviation of each of `count` entries, or `None` if there are not as many.
    #[must_use]
    pub fn entries(&self, count: usize) -> Option<Vec<f64>> {
        match self {
            Self::Same(own) => Some(vec![*own; count]),
            Self::Each(all) => Some(all.clone()).filter(|own| own.len() == count),
        }
    }

    fn is_usable(&self) -> bool {
        let all = match self {
            Self::Same(own) => core::slice::from_ref(own),
            Self::Each(all) => all,
        };
        all.iter().all(|own| own.is_finite() && *own >= 0.0)
    }
}

impl<'de> Deserialize<'de> for Spread {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        deserializer.deserialize_any(SpreadVisitor)
    }
}

struct SpreadVisitor;

impl<'de> Visitor<'de> for SpreadVisitor {
    type Value = Spread;

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("a standard deviation, or a list with one for each entry")
    }

    fn visit_f64<E: de::Error>(self, value: f64) -> Result<Spread, E> {
        Ok(Spread::Same(value))
    }

    fn visit_i64<E: de::Error>(self, value: i64) -> Result<Spread, E> {
        let whole = i32::try_from(value).map_err(|_| E::custom("is too large"))?;
        Ok(Spread::Same(f64::from(whole)))
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Spread, A::Error> {
        let mut all = Vec::new();
        // bound: at most one pass per entry of the list
        while let Some(own) = seq.next_element()? {
            all.push(own);
        }
        Ok(Spread::Each(all))
    }
}

/// Refuses a standard deviation that is not a number from 0 up.
pub(super) fn check_dispersions(
    document: &str,
    dispersions: Option<&DispersionsConfig>,
) -> Result<(), EngineError> {
    let Some(own) = dispersions else {
        return Ok(());
    };
    let root = FieldPath::root().key("dispersions");
    for (name, all) in [("airframe", &own.airframe), ("scenario", &own.scenario)] {
        if let Some((path, _)) = all.iter().find(|(_, spread)| !spread.is_usable()) {
            let reason = "a standard deviation is a finite number from 0 up";
            let place = root.key(name).key(path);
            return Err(EngineError::config(document, place, reason));
        }
    }
    Ok(())
}
