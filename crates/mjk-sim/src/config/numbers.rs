//! Tables of numbers with units, such as a sensor's. They share one reader: one for each kind of
//! table would add tens of kilobytes to the browser's download.

use std::collections::BTreeMap;

use mjk_core::{EngineError, FieldPath};

use super::parameter::{Parameter, Resolver};
use super::units::Quantity;

/// A table of numbers as written, by the name of the field.
pub type Numbers = BTreeMap<String, Parameter<f64>>;

/// Reads the fields of a table of numbers.
pub(super) struct Fields<'r, 'd> {
    numbers: &'r Numbers,
    resolver: &'r mut Resolver<'d>,
    path: &'r FieldPath,
}

impl<'r, 'd> Fields<'r, 'd> {
    /// The fields of the table at `path`, which may have no others than those in `known`.
    pub(super) fn of(
        numbers: &'r Numbers,
        resolver: &'r mut Resolver<'d>,
        path: &'r FieldPath,
        known: &[&str],
    ) -> Result<Self, EngineError> {
        if let Some(name) = numbers.keys().find(|name| !known.contains(&name.as_str())) {
            let expected = known.join("`, `");
            let reason = format!("unknown field `{name}`, expected one of `{expected}`");
            return Err(resolver.error(path.key(name), reason));
        }
        Ok(Self {
            numbers,
            resolver,
            path,
        })
    }

    /// The field `name` in SI units.
    pub(super) fn si(&mut self, name: &str, quantity: Quantity) -> Result<f64, EngineError> {
        let Some(number) = self.numbers.get(name) else {
            let reason = format!("missing field `{name}`");
            return Err(self.resolver.error(self.path.clone(), reason));
        };
        self.resolver.si(&self.path.key(name), number, quantity)
    }
}
