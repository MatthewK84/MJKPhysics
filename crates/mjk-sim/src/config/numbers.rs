//! Tables of numbers with units, such as a sensor's. They share one reader: one for each kind of
//! table would add tens of kilobytes to the browser's download.

use std::collections::BTreeMap;

use mjk_core::{EngineError, FieldPath};
use mjk_math::{Body, Vec3};

use super::parameter::{Parameter, Resolver};
use super::units::Quantity;
use super::units::quantities::RATE_PER_S;
use crate::validation::determinism::PHYSICS_HZ;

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

    /// The field `name` in SI units, or `absent`.
    pub(super) fn or(
        &mut self,
        name: &str,
        quantity: Quantity,
        absent: f64,
    ) -> Result<f64, EngineError> {
        if self.numbers.contains_key(name) {
            return self.si(name, quantity);
        }
        Ok(absent)
    }

    /// The vector of the fields `name_x`, `name_y` and `name_z` in SI units, each zero if absent.
    pub(super) fn vector(
        &mut self,
        name: &str,
        quantity: Quantity,
    ) -> Result<Vec3<Body>, EngineError> {
        let mut own = [0.0; 3];
        for (value, axis) in own.iter_mut().zip(["x", "y", "z"]) {
            *value = self.or(&format!("{name}_{axis}"), quantity, 0.0)?;
        }
        Ok(Vec3::from_array(own))
    }

    /// The field `name`, a whole number of times a second up to the physics rate.
    pub(super) fn rate_hz(&mut self, name: &str) -> Result<u32, EngineError> {
        let rate_hz = self.si(name, RATE_PER_S)?;
        let same = |whole: &u32| f64::from(*whole).total_cmp(&rate_hz).is_eq();
        (1..=PHYSICS_HZ).find(same).ok_or_else(|| {
            let reason = format!("must be a whole number of Hz from 1 to {PHYSICS_HZ}");
            let path = self.path.key(name).key("value");
            self.resolver.error(path, reason)
        })
    }
}
