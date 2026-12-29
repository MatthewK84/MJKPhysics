//! A run as an MCAP file that Foxglove and `PlotJuggler` read: messages in JSON, each topic with a JSON
//! Schema whose descriptions give the units.

use mjk_mcap::{McapError, Topic, Writer};
use serde_json::Value;

use super::table::{Column, Event, Kind, Level, Recording, Row, Table, nanoseconds};
use crate::exit::{Exit, Failure};

/// A line of Foxglove's log panel, <https://docs.foxglove.dev/docs/sdk/schemas/log>.
const LOG_SCHEMA: &str = r#"{"title":"foxglove.Log","type":"object","properties":{"timestamp":{"type":"object","title":"time","properties":{"sec":{"type":"integer","minimum":0},"nsec":{"type":"integer","minimum":0,"maximum":999999999}}},"level":{"type":"integer","description":"1 debug, 2 info, 3 warning, 4 error, 5 fatal"},"message":{"type":"string"},"name":{"type":"string","description":"The kind of event"},"file":{"type":"string"},"line":{"type":"integer","minimum":0}}}"#;

/// The bytes of the file.
///
/// # Errors
///
/// An I/O failure if the run is too long for the format.
pub fn mcap(recording: &Recording) -> Result<Vec<u8>, Failure> {
    written(recording)
        .map_err(|error| Failure::new(Exit::Io, format!("cannot write the MCAP file: {error}")))
}

/// A message that waits: when, on which topic, and what it says.
type Waiting = (u64, usize, Vec<u8>);

fn written(recording: &Recording) -> Result<Vec<u8>, McapError> {
    let library = concat!("mjk ", env!("CARGO_PKG_VERSION"));
    let mut file = Writer::new(Vec::new(), library)?;
    let mut topics = Vec::new();
    let mut waiting: Vec<Waiting> = Vec::new();
    for (place, table) in recording.tables.iter().enumerate() {
        topics.push(file.topic(&Topic {
            name: &table.topic,
            encoding: "json",
            schema: &schema_name(&table.topic),
            schema_encoding: "jsonschema",
            schema_text: &schema(table),
        })?);
        let rows = table.rows.iter();
        waiting.extend(rows.map(|row| (nanoseconds(row.time_s), place, message(table, row))));
    }
    topics.push(file.topic(&Topic {
        name: "/events",
        encoding: "json",
        schema: "foxglove.Log",
        schema_encoding: "jsonschema",
        schema_text: LOG_SCHEMA,
    })?);
    let last = recording.tables.len();
    let events = recording.events.iter();
    waiting.extend(events.map(|event| (nanoseconds(event.time_s), last, log_line(event))));
    // Readers look for messages in order of time. The sort keeps the order of those at one time.
    waiting.sort_by_key(|(time_ns, ..)| *time_ns);
    for (time_ns, place, bytes) in waiting {
        if let Some(topic) = topics.get(place) {
            file.message(*topic, time_ns, &bytes)?;
        }
    }
    file.finish()
}

/// `/sensors/imu` has messages called `mjk.sensors.imu`.
fn schema_name(topic: &str) -> String {
    format!("mjk{}", topic.replace('/', "."))
}

/// `text` as a JSON string.
fn quoted(text: &str) -> String {
    Value::from(text).to_string()
}

/// The JSON Schema of a table's messages. None of the columns is required: one whose value is missing is
/// left out of the message.
fn schema(table: &Table) -> String {
    let time = Column::number("time", "s");
    let properties: Vec<String> = std::iter::once(&time)
        .chain(&table.columns)
        .map(|column| {
            let kind = match column.kind {
                Kind::Number => "number",
                Kind::Flag => "boolean",
            };
            let about = quoted(&column.description);
            format!(
                "{}:{{\"type\":\"{kind}\",\"description\":{about}}}",
                quoted(&column.name)
            )
        })
        .collect();
    format!(
        "{{\"title\":{},\"description\":{},\"type\":\"object\",\"properties\":{{{}}}}}",
        quoted(&schema_name(&table.topic)),
        quoted(table.about),
        properties.join(",")
    )
}

/// A row as JSON.
fn message(table: &Table, row: &Row) -> Vec<u8> {
    let values = table.columns.iter().zip(&row.values);
    let told = values.filter_map(|(column, value)| {
        let text = column.text(*value)?;
        Some(format!(",\"{}\":{text}", column.name))
    });
    let time = format!("{{\"time_s\":{:?}", row.time_s);
    (time + &told.collect::<String>() + "}").into_bytes()
}

/// An event as a line of the log panel.
fn log_line(event: &Event) -> Vec<u8> {
    let time_ns = nanoseconds(event.time_s);
    let level = match event.level {
        Level::Info => 2,
        Level::Warning => 3,
        Level::Error => 4,
    };
    format!(
        "{{\"timestamp\":{{\"sec\":{},\"nsec\":{}}},\"level\":{level},\"message\":{},\"name\":{},\
         \"file\":\"\",\"line\":0}}",
        time_ns / 1_000_000_000,
        time_ns % 1_000_000_000,
        quoted(&event.message),
        quoted(&event.name),
    )
    .into_bytes()
}
