//! What is exported of a run: tables of numbers and events, each row with its time.

use std::time::Duration;

/// What the values of a column are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Numbers; one that is not finite is missing.
    Number,
    /// True or false: 1 or 0.
    Flag,
}

/// A column after the time.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Column {
    /// Its name, which ends in its unit, such as `velocity_north_m_s`.
    pub name: String,
    /// What it is, with its unit.
    pub description: String,
    /// What its values are.
    pub kind: Kind,
}

impl Column {
    /// The quantity called `name` in `unit`, which is `1` if it has none.
    pub fn number(name: &str, unit: &str) -> Self {
        let words = name.replace('_', " ");
        if unit == "1" {
            return Self {
                name: name.to_owned(),
                description: format!("{words}, dimensionless"),
                kind: Kind::Number,
            };
        }
        let suffix = unit
            .to_lowercase()
            .replace(['/', '·'], "_")
            .replace('²', "2");
        Self {
            name: format!("{name}_{suffix}"),
            description: format!("{words}, {unit}"),
            kind: Kind::Number,
        }
    }

    /// Something that is so or not.
    pub fn flag(name: &str) -> Self {
        Self {
            name: name.to_owned(),
            description: name.replace('_', " "),
            kind: Kind::Flag,
        }
    }

    /// `value` as JSON and CSV write it, or `None` if it is missing.
    pub fn text(&self, value: f64) -> Option<String> {
        match self.kind {
            Kind::Flag => Some((value > 0.5).to_string()),
            Kind::Number => value.is_finite().then(|| format!("{value:?}")),
        }
    }
}

/// The values at one time.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    /// When, s.
    pub time_s: f64,
    /// A value for each column.
    pub values: Vec<f64>,
}

/// A topic: columns of values that belong together.
#[derive(Clone, Debug, PartialEq)]
pub struct Table {
    /// Its name, such as `/sensors/imu`.
    pub topic: String,
    /// What it holds.
    pub about: &'static str,
    /// The columns after the time.
    pub columns: Vec<Column>,
    /// The rows, in order of time.
    pub rows: Vec<Row>,
}

impl Table {
    pub fn new(topic: &str, about: &'static str, columns: Vec<Column>) -> Self {
        Self {
            topic: topic.to_owned(),
            about,
            columns,
            rows: Vec::new(),
        }
    }

    pub fn push(&mut self, time_s: f64, values: Vec<f64>) {
        debug_assert_eq!(values.len(), self.columns.len(), "a value for each column");
        self.rows.push(Row { time_s, values });
    }

    /// The table without the columns that have no value in any row: this aircraft lacks what they tell.
    /// `None` if none is left.
    pub fn trimmed(self) -> Option<Self> {
        let told: Vec<bool> = (0..self.columns.len())
            .map(|place| self.rows.iter().any(|row| has(row, place)))
            .collect();
        let columns: Vec<Column> = kept(&told, self.columns);
        let rows = self.rows.into_iter().map(|row| Row {
            time_s: row.time_s,
            values: kept(&told, row.values),
        });
        (!columns.is_empty()).then(|| Self {
            topic: self.topic,
            about: self.about,
            columns,
            rows: rows.collect(),
        })
    }

    /// The table as CSV; a missing value is an empty field.
    pub fn csv(&self) -> String {
        let names = self.columns.iter().map(|column| column.name.clone());
        let header: Vec<String> = std::iter::once("time_s".to_owned()).chain(names).collect();
        let mut text = header.join(",") + "\n";
        for row in &self.rows {
            let cells = self.columns.iter().zip(&row.values);
            let cells = cells.map(|(column, value)| column.text(*value).unwrap_or_default());
            let time = std::iter::once(format!("{:?}", row.time_s));
            text.push_str(&time.chain(cells).collect::<Vec<_>>().join(","));
            text.push('\n');
        }
        text
    }
}

fn has(row: &Row, place: usize) -> bool {
    row.values.get(place).is_some_and(|value| value.is_finite())
}

/// Those of `all` for which `told` is true.
fn kept<T>(told: &[bool], all: Vec<T>) -> Vec<T> {
    let pairs = all.into_iter().zip(told);
    pairs
        .filter_map(|(own, keep)| keep.then_some(own))
        .collect()
}

/// How much an event matters, as Foxglove counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Info,
    Warning,
    Error,
}

/// Something that happened.
#[derive(Clone, Debug, PartialEq)]
pub struct Event {
    /// When, s.
    pub time_s: f64,
    pub level: Level,
    /// What kind it is, in one word.
    pub name: String,
    /// What happened.
    pub message: String,
}

/// What is exported of a run.
#[derive(Clone, Debug, PartialEq)]
pub struct Recording {
    pub tables: Vec<Table>,
    pub events: Vec<Event>,
}

impl Recording {
    /// A CSV file for each topic, with its name.
    pub fn csv(&self) -> Vec<(String, String)> {
        let file = |topic: &str| topic.trim_start_matches('/').replace('/', "-") + ".csv";
        let tables = self.tables.iter();
        let mut files: Vec<(String, String)> = tables
            .map(|table| (file(&table.topic), table.csv()))
            .collect();
        let mut events = "time_s,level,name,message\n".to_owned();
        for event in &self.events {
            let level = match event.level {
                Level::Info => "info",
                Level::Warning => "warning",
                Level::Error => "error",
            };
            let message = event.message.replace('"', "\"\"");
            let line = format!("{:?},{level},{},\"{message}\"\n", event.time_s, event.name);
            events.push_str(&line);
        }
        files.push(("events.csv".to_owned(), events));
        files
    }
}

/// `time_s` in nanoseconds, to the nearest.
pub fn nanoseconds(time_s: f64) -> u64 {
    let time = Duration::try_from_secs_f64(time_s).unwrap_or_default();
    u64::try_from(time.as_nanos()).unwrap_or(u64::MAX)
}
