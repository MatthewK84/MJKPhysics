//! Reads a parsed TOML value into a configuration type
//! ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)).
//!
//! The `toml` crate reads a type through three kinds of table: tables, dates and values with a
//! position. The compiler then builds the reading code of every configuration table three times,
//! which was over half of the browser's download. Documents hold only the first kind, so this
//! reader has one, and that code is built once. For the same reason, an error collects the path to
//! its field on its way out, rather than a wrapper around every type keeping track of it.

use std::fmt;

use mjk_core::Segment;
use serde::de::value::StringDeserializer;
use serde::de::{
    DeserializeSeed, Deserializer, EnumAccess, Error, IntoDeserializer, MapAccess, SeqAccess,
    Unexpected, VariantAccess, Visitor,
};
use serde::forward_to_deserialize_any;
use toml::Spanned;
use toml::de::{DeArray, DeFloat, DeInteger, DeTable, DeValue};

/// Why a value does not fit its type, and where it is.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ReadError {
    /// The reason.
    pub message: String,
    /// The byte offset of the value at fault, once known.
    pub offset: Option<usize>,
    /// The way to it, from the inside out.
    pub inside: Vec<Segment>,
}

impl fmt::Display for ReadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for ReadError {}

impl Error for ReadError {
    fn custom<T: fmt::Display>(message: T) -> Self {
        Self {
            message: message.to_string(),
            offset: None,
            inside: Vec::new(),
        }
    }
}

impl ReadError {
    /// The same error at `offset`, unless a value inside was already at fault.
    fn at(self, offset: usize) -> Self {
        Self {
            offset: self.offset.or(Some(offset)),
            ..self
        }
    }

    /// The same error, of a value in `segment` of another.
    fn within(mut self, segment: Segment) -> Self {
        self.inside.push(segment);
        self
    }
}

/// A value of a document, ready to be read.
pub struct Reader<'i> {
    offset: usize,
    value: DeValue<'i>,
}

impl<'i> Reader<'i> {
    /// Reads the document `root`.
    pub fn new(root: Spanned<DeTable<'i>>) -> Self {
        Self {
            offset: root.span().start,
            value: DeValue::Table(root.into_inner()),
        }
    }

    fn of(value: Spanned<DeValue<'i>>) -> Self {
        Self {
            offset: value.span().start,
            value: value.into_inner(),
        }
    }
}

/// The value of `number`, unless it is too large.
pub fn integer(number: &DeInteger<'_>) -> Option<i64> {
    i64::from_str_radix(number.as_str(), number.radix()).ok()
}

/// What `value` is, for the message that it is not what was wanted.
fn unexpected<'a>(value: &'a DeValue<'_>) -> Unexpected<'a> {
    match value {
        DeValue::String(text) => Unexpected::Str(text),
        DeValue::Integer(number) => {
            integer(number).map_or(Unexpected::Other("integer"), Unexpected::Signed)
        }
        DeValue::Float(number) => {
            let real = number.as_str().parse::<f64>();
            real.map_or(Unexpected::Other("float"), Unexpected::Float)
        }
        DeValue::Boolean(value) => Unexpected::Bool(*value),
        DeValue::Datetime(_) => Unexpected::Other("date"),
        DeValue::Array(_) => Unexpected::Seq,
        DeValue::Table(_) => Unexpected::Map,
    }
}

fn read_integer<'de, V: Visitor<'de>>(
    number: &DeInteger<'_>,
    visitor: V,
) -> Result<V::Value, ReadError> {
    integer(number).map_or_else(
        || Err(ReadError::custom("integer number overflowed")),
        |value| visitor.visit_i64(value),
    )
}

fn read_float<'de, V: Visitor<'de>>(
    number: &DeFloat<'_>,
    visitor: V,
) -> Result<V::Value, ReadError> {
    let text = number.as_str();
    let value = text
        .parse::<f64>()
        .ok()
        .filter(|value| value.is_finite() || text.contains("inf") || text.contains("nan"));
    value.map_or_else(
        || Err(ReadError::custom("floating-point number overflowed")),
        |value| visitor.visit_f64(value),
    )
}

impl<'de> Deserializer<'de> for Reader<'de> {
    type Error = ReadError;

    fn deserialize_any<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value, ReadError> {
        match self.value {
            DeValue::String(text) => visitor.visit_string(text.into_owned()),
            DeValue::Integer(number) => read_integer(&number, visitor),
            DeValue::Float(number) => read_float(&number, visitor),
            DeValue::Boolean(value) => visitor.visit_bool(value),
            DeValue::Datetime(_) => {
                Err(ReadError::invalid_type(Unexpected::Other("date"), &visitor))
            }
            DeValue::Array(entries) => visitor.visit_seq(Entries::new(entries)),
            DeValue::Table(fields) => visitor.visit_map(Fields::new(fields)),
        }
        .map_err(|error| error.at(self.offset))
    }

    fn deserialize_option<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value, ReadError> {
        visitor.visit_some(self)
    }

    fn deserialize_newtype_struct<V: Visitor<'de>>(
        self,
        _name: &'static str,
        visitor: V,
    ) -> Result<V::Value, ReadError> {
        visitor.visit_newtype_struct(self)
    }

    fn deserialize_enum<V: Visitor<'de>>(
        self,
        _name: &'static str,
        _variants: &'static [&'static str],
        visitor: V,
    ) -> Result<V::Value, ReadError> {
        match self.value {
            DeValue::String(text) => visitor.visit_enum(text.into_owned().into_deserializer()),
            DeValue::Table(fields) => visitor.visit_enum(Fields::new(fields)),
            _ => Err(ReadError::custom("wanted string or table")),
        }
        .map_err(|error| error.at(self.offset))
    }

    /// Only a table is one: a list of its fields' values without their names is not.
    fn deserialize_struct<V: Visitor<'de>>(
        self,
        _name: &'static str,
        _fields: &'static [&'static str],
        visitor: V,
    ) -> Result<V::Value, ReadError> {
        match self.value {
            DeValue::Table(fields) => visitor.visit_map(Fields::new(fields)),
            other => Err(ReadError::invalid_type(unexpected(&other), &visitor)),
        }
        .map_err(|error| error.at(self.offset))
    }

    forward_to_deserialize_any! {
        bool i8 i16 i32 i64 i128 u8 u16 u32 u64 u128 f32 f64 char str string bytes byte_buf unit
        unit_struct seq tuple tuple_struct map identifier ignored_any
    }
}

/// The entries of an array, in order.
struct Entries<'i> {
    entries: std::iter::Enumerate<std::vec::IntoIter<Spanned<DeValue<'i>>>>,
}

impl<'i> Entries<'i> {
    fn new(entries: DeArray<'i>) -> Self {
        Self {
            entries: entries.into_iter().enumerate(),
        }
    }
}

impl<'de> SeqAccess<'de> for Entries<'de> {
    type Error = ReadError;

    fn next_element_seed<T: DeserializeSeed<'de>>(
        &mut self,
        seed: T,
    ) -> Result<Option<T::Value>, ReadError> {
        let Some((index, value)) = self.entries.next() else {
            return Ok(None);
        };
        seed.deserialize(Reader::of(value))
            .map(Some)
            .map_err(|error| error.within(Segment::Index(index)))
    }
}

/// The fields of a table.
struct Fields<'i> {
    fields: <DeTable<'i> as IntoIterator>::IntoIter,
    /// The last key read, and its value.
    last: Option<(String, Spanned<DeValue<'i>>)>,
}

impl<'i> Fields<'i> {
    fn new(fields: DeTable<'i>) -> Self {
        Self {
            fields: fields.into_iter(),
            last: None,
        }
    }
}

impl<'de> MapAccess<'de> for Fields<'de> {
    type Error = ReadError;

    fn next_key_seed<K: DeserializeSeed<'de>>(
        &mut self,
        seed: K,
    ) -> Result<Option<K::Value>, ReadError> {
        let Some((key, value)) = self.fields.next() else {
            return Ok(None);
        };
        let offset = key.span().start;
        let name = key.into_inner().into_owned();
        self.last = Some((name.clone(), value));
        let reader: StringDeserializer<ReadError> = name.into_deserializer();
        seed.deserialize(reader)
            .map(Some)
            .map_err(|error| error.at(offset))
    }

    fn next_value_seed<V: DeserializeSeed<'de>>(&mut self, seed: V) -> Result<V::Value, ReadError> {
        let last = self.last.take();
        let (key, value) =
            last.ok_or_else(|| ReadError::custom("a value was read before its key"))?;
        let reader = Reader::of(value);
        let offset = reader.offset;
        seed.deserialize(reader)
            .map_err(|error| error.at(offset).within(Segment::Key(key)))
    }
}

/// A table that holds one key, naming which kind of thing its value is.
impl<'de> EnumAccess<'de> for Fields<'de> {
    type Error = ReadError;
    type Variant = Kind<'de>;

    fn variant_seed<V: DeserializeSeed<'de>>(
        mut self,
        seed: V,
    ) -> Result<(V::Value, Kind<'de>), ReadError> {
        let one = || ReadError::custom("must hold exactly one key, naming its kind");
        if self.fields.len() != 1 {
            return Err(one());
        }
        let kind = self.next_key_seed(seed)?.ok_or_else(one)?;
        let (name, value) = self.last.take().ok_or_else(one)?;
        let content = Reader::of(value);
        Ok((kind, Kind { name, content }))
    }
}

/// Which kind of thing a table holds, and what it says of it.
struct Kind<'i> {
    name: String,
    content: Reader<'i>,
}

impl<'de> VariantAccess<'de> for Kind<'de> {
    type Error = ReadError;

    fn unit_variant(self) -> Result<(), ReadError> {
        Err(ReadError::custom("takes no value: write its name alone")
            .at(self.content.offset)
            .within(Segment::Key(self.name)))
    }

    fn newtype_variant_seed<T: DeserializeSeed<'de>>(self, seed: T) -> Result<T::Value, ReadError> {
        seed.deserialize(self.content)
            .map_err(|error| error.within(Segment::Key(self.name)))
    }

    fn tuple_variant<V: Visitor<'de>>(
        self,
        _len: usize,
        visitor: V,
    ) -> Result<V::Value, ReadError> {
        let read = self.content.deserialize_any(visitor);
        read.map_err(|error| error.within(Segment::Key(self.name)))
    }

    fn struct_variant<V: Visitor<'de>>(
        self,
        fields: &'static [&'static str],
        visitor: V,
    ) -> Result<V::Value, ReadError> {
        let read = self.content.deserialize_struct("", fields, visitor);
        read.map_err(|error| error.within(Segment::Key(self.name)))
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use mjk_core::FieldPath;
    use serde::Deserialize;
    use toml::de::DeTable;

    use super::{ReadError, Reader};

    #[derive(Debug, PartialEq, Deserialize)]
    #[serde(rename_all = "lowercase")]
    enum Shape {
        Flat,
        Round(f64),
        Boxed { width: i64 },
        Pair(i64, i64),
    }

    #[derive(Debug, PartialEq, Deserialize)]
    struct Meters(f64);

    #[derive(Debug, PartialEq, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct Everything {
        text: String,
        whole: i64,
        real: f64,
        yes: bool,
        list: Vec<f64>,
        fixed: [i64; 2],
        table: BTreeMap<String, i64>,
        maybe: Option<i64>,
        absent: Option<i64>,
        wrapped: Meters,
        shapes: Vec<Shape>,
    }

    fn read<'de, T: Deserialize<'de>>(text: &'de str) -> Result<T, ReadError> {
        let root = DeTable::parse(text).map_err(|error| ReadError {
            message: error.message().to_owned(),
            offset: Some(usize::MAX),
            inside: Vec::new(),
        })?;
        T::deserialize(Reader::new(root))
    }

    /// The message and offset a table is refused with.
    fn refusal<'de, T: Deserialize<'de>>(text: &'de str) -> Option<(String, Option<usize>)> {
        let error = read::<T>(text).err()?;
        Some((error.to_string(), error.offset))
    }

    fn at(message: &str, offset: usize) -> (String, Option<usize>) {
        (message.to_owned(), Some(offset))
    }

    #[test]
    fn every_kind_of_value_is_read() -> Result<(), ReadError> {
        let text = "text = \"a\\tb\"\nwhole = 0x1f\nreal = -2.5e3\nyes = true\n\
                    list = [1, 2.5, inf]\nfixed = [3, 4]\ntable = { a = 1, b = -2 }\nmaybe = 7\n\
                    wrapped = 1.5\n\
                    shapes = [\"flat\", { round = 2 }, { boxed = { width = 3 } }, { pair = [1, 2] }]\n";
        let expected = Everything {
            text: "a\tb".to_owned(),
            whole: 31,
            real: -2500.0,
            yes: true,
            list: vec![1.0, 2.5, f64::INFINITY],
            fixed: [3, 4],
            table: BTreeMap::from([("a".to_owned(), 1), ("b".to_owned(), -2)]),
            maybe: Some(7),
            absent: None,
            wrapped: Meters(1.5),
            shapes: vec![
                Shape::Flat,
                Shape::Round(2.0),
                Shape::Boxed { width: 3 },
                Shape::Pair(1, 2),
            ],
        };
        assert_eq!(read::<Everything>(text)?, expected);
        let list: BTreeMap<String, Vec<f64>> = read("a = [nan, -inf]")?;
        let read_back = list.get("a").map(Vec::as_slice);
        assert!(matches!(read_back, Some([a, b]) if a.is_nan() && *b < f64::MIN));
        Ok(())
    }

    #[test]
    fn errors_point_at_the_innermost_value_at_fault() {
        let nested = refusal::<BTreeMap<String, Vec<bool>>>("a = [true, 5]");
        let expected = "invalid type: integer `5`, expected a boolean";
        assert_eq!(nested, Some(at(expected, 11)));
        let key = refusal::<Everything>("text = \"a\"\nextra = 1");
        assert!(matches!(key, Some((message, Some(11))) if message.starts_with("unknown field")));
        let missing = refusal::<BTreeMap<String, Everything>>("ab = { text = \"a\" }");
        assert_eq!(missing, Some(at("missing field `whole`", 5)));
    }

    /// The way to the value a table is refused for, from the outside in.
    fn way<'de, T: Deserialize<'de>>(text: &'de str) -> Option<String> {
        let inside = read::<T>(text).err()?.inside;
        Some(FieldPath::from_segments(inside.into_iter().rev().collect()).to_string())
    }

    #[test]
    fn errors_know_the_way_to_the_value_at_fault() {
        let nested = way::<BTreeMap<String, Vec<bool>>>("a = [true, true, 5]");
        assert_eq!(nested.as_deref(), Some("a[2]"));
        let shapes = way::<BTreeMap<String, Vec<Shape>>>;
        for (text, expected) in [
            ("a = [\"flat\", { flat = 1 }]", "a[1].flat"),
            ("a = [{ round = true }]", "a[0].round"),
            ("a = [{ boxed = { width = 1.5 } }]", "a[0].boxed.width"),
            ("a = [{ pair = [1, \"b\"] }]", "a[0].pair[1]"),
        ] {
            assert_eq!(shapes(text).as_deref(), Some(expected), "{text}");
        }
    }

    #[test]
    fn only_a_table_is_a_struct() {
        for (value, found) in [
            ("\"b\"", "string \"b\""),
            ("0x1f", "integer `31`"),
            ("9223372036854775808", "integer"),
            ("2.5", "floating point `2.5`"),
            ("true", "boolean `true`"),
            ("2026-01-02", "date"),
            ("[\"b\", 1]", "sequence"),
        ] {
            let refused = refusal::<BTreeMap<String, Everything>>(&format!("a = {value}"));
            let message = format!("invalid type: {found}, expected struct Everything");
            assert_eq!(refused, Some(at(&message, 4)));
        }
        let boxed = refusal::<BTreeMap<String, Shape>>("a = { boxed = [1] }");
        let message = "invalid type: sequence, expected struct variant Shape::Boxed";
        assert_eq!(boxed, Some(at(message, 14)));
    }

    #[test]
    fn numbers_too_large_and_dates_are_refused() {
        let whole = refusal::<BTreeMap<String, i64>>("a = 9223372036854775808");
        assert_eq!(whole, Some(at("integer number overflowed", 4)));
        let real = refusal::<BTreeMap<String, f64>>("a = 1e999");
        assert_eq!(real, Some(at("floating-point number overflowed", 4)));
        let date = refusal::<BTreeMap<String, f64>>("a = 2026-01-02");
        assert_eq!(date, Some(at("invalid type: date, expected f64", 4)));
    }

    #[test]
    fn a_kind_is_a_name_or_a_table_of_one_key() {
        let shape = refusal::<BTreeMap<String, Shape>>;
        let one = "must hold exactly one key, naming its kind";
        assert_eq!(shape("a = {}"), Some(at(one, 4)));
        assert_eq!(shape("a = { round = 1, flat = 2 }"), Some(at(one, 4)));
        assert_eq!(shape("a = 3"), Some(at("wanted string or table", 4)));
        let named = "takes no value: write its name alone";
        assert_eq!(shape("a = { flat = 1 }"), Some(at(named, 13)));
    }
}
