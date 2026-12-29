//! Writes [MCAP](https://mcap.dev) files, which hold timestamped messages of many topics
//! ([#79](https://github.com/MatthewK84/MJKPhysics/issues/79)): Foxglove and `PlotJuggler` open them.
//!
//! A [`Writer`] follows the [specification](https://mcap.dev/spec) for version 0 of the format: the
//! messages go into chunks of about a megabyte, each with an index, and a summary at the end tells
//! readers where everything is. Chunks are not compressed. What the messages hold is the
//! caller's: each topic has a schema, such as a JSON Schema for messages in JSON.

mod crc;
mod record;

use std::collections::BTreeMap;
use std::fmt;
use std::io::{self, Write};

use crc::Crc;
use record::{Fields, Op, long};

/// The bytes that a file begins and ends with.
const MAGIC: [u8; 8] = [0x89, b'M', b'C', b'A', b'P', b'0', b'\r', b'\n'];

/// How long a chunk grows before it is written.
const CHUNK_BYTES: usize = 1 << 20;

/// Why a file could not be written.
#[derive(Debug)]
pub enum McapError {
    /// The output refused it.
    Io(io::Error),
    /// Something is longer than the format can say, or there are more than 65,535 topics.
    TooLong,
}

impl fmt::Display for McapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(error) => write!(f, "{error}"),
            Self::TooLong => f.write_str("the log is too long for an MCAP file"),
        }
    }
}

impl std::error::Error for McapError {}

impl From<io::Error> for McapError {
    fn from(error: io::Error) -> Self {
        Self::Io(error)
    }
}

/// A stream of messages of one kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Topic<'a> {
    /// Its name, such as `/state`.
    pub name: &'a str,
    /// How its messages are written, such as `json`.
    pub encoding: &'a str,
    /// The name of its messages' schema.
    pub schema: &'a str,
    /// How the schema is written, such as `jsonschema`.
    pub schema_encoding: &'a str,
    /// The schema.
    pub schema_text: &'a str,
}

/// A topic of a file being written.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct TopicId(u16);

/// The output, with how much has gone there and its checksum.
#[derive(Debug)]
struct Sink<W> {
    out: W,
    written: u64,
    crc: Crc,
}

impl<W: Write> Sink<W> {
    fn put(&mut self, bytes: &[u8]) -> Result<(), McapError> {
        self.out.write_all(bytes)?;
        self.written += long(bytes.len())?;
        self.crc = self.crc.with(bytes);
        Ok(())
    }
}

/// The first and the last of some moments, ns.
#[derive(Clone, Copy, Debug, Default)]
struct Span(Option<[u64; 2]>);

impl Span {
    fn with(self, time_ns: u64) -> Self {
        let [first, last] = self.0.unwrap_or([time_ns, time_ns]);
        Self(Some([first.min(time_ns), last.max(time_ns)]))
    }

    /// Both ends; zero without a moment.
    fn ends(self) -> [u64; 2] {
        self.0.unwrap_or_default()
    }
}

/// The messages that wait to be written.
#[derive(Debug, Default)]
struct Chunk {
    records: Vec<u8>,
    /// For each topic, the time and the place in the chunk of its messages.
    index: BTreeMap<TopicId, Fields>,
    span: Span,
}

/// What the summary tells.
#[derive(Debug, Default)]
struct Summary {
    schemas: Vec<u8>,
    channels: Vec<u8>,
    chunks: Vec<u8>,
    chunk_count: u32,
    /// The messages of each topic, in the order of the topics.
    counts: Vec<u32>,
    span: Span,
}

/// Writes one MCAP file.
#[derive(Debug)]
pub struct Writer<W: Write> {
    sink: Sink<W>,
    chunk: Chunk,
    summary: Summary,
}

impl<W: Write> Writer<W> {
    /// Begins a file in `out`, written by `library`.
    ///
    /// # Errors
    ///
    /// [`McapError::Io`] if `out` refuses it.
    pub fn new(out: W, library: &str) -> Result<Self, McapError> {
        let mut sink = Sink {
            out,
            written: 0,
            crc: Crc::new(),
        };
        sink.put(&MAGIC)?;
        // No profile: the messages follow no outside convention.
        let header = Fields::default()
            .counted(b"")?
            .counted(library.as_bytes())?;
        sink.put(&header.record(Op::Header)?)?;
        Ok(Self {
            sink,
            chunk: Chunk::default(),
            summary: Summary::default(),
        })
    }

    /// Adds a topic, whose messages follow.
    ///
    /// # Errors
    ///
    /// [`McapError::TooLong`] for more topics than the format can tell apart, and
    /// [`McapError::Io`] if the output refuses it.
    pub fn topic(&mut self, topic: &Topic<'_>) -> Result<TopicId, McapError> {
        // From 1: a schema of number 0 is none.
        let number = self.summary.counts.len() + 1;
        let id = u16::try_from(number).map_err(|_| McapError::TooLong)?;
        let schema = Fields::default()
            .u16(id)
            .counted(topic.schema.as_bytes())?
            .counted(topic.schema_encoding.as_bytes())?
            .counted(topic.schema_text.as_bytes())?
            .record(Op::Schema)?;
        let channel = Fields::default()
            .u16(id)
            .u16(id)
            .counted(topic.name.as_bytes())?
            .counted(topic.encoding.as_bytes())?
            .counted(b"")?
            .record(Op::Channel)?;
        self.sink.put(&schema)?;
        self.sink.put(&channel)?;
        self.summary.schemas.extend(schema);
        self.summary.channels.extend(channel);
        self.summary.counts.push(0);
        Ok(TopicId(id))
    }

    /// Adds a message of `topic` at `time_ns`.
    ///
    /// # Errors
    ///
    /// [`McapError::Io`] if the output refuses it.
    pub fn message(
        &mut self,
        topic: TopicId,
        time_ns: u64,
        message: &[u8],
    ) -> Result<(), McapError> {
        let place = usize::from(topic.0).saturating_sub(1);
        let count = self.summary.counts.get_mut(place);
        let sequence = count.map_or(0, |own| {
            *own += 1;
            *own
        });
        let offset = long(self.chunk.records.len())?;
        let record = Fields::default()
            .u16(topic.0)
            .u32(sequence)
            .u64(time_ns)
            .u64(time_ns)
            .raw(message)
            .record(Op::Message)?;
        self.chunk.records.extend(record);
        let index = self.chunk.index.entry(topic).or_default();
        *index = std::mem::take(index).u64(time_ns).u64(offset);
        self.chunk.span = self.chunk.span.with(time_ns);
        self.summary.span = self.summary.span.with(time_ns);
        if self.chunk.records.len() < CHUNK_BYTES {
            return Ok(());
        }
        self.flush()
    }

    /// Writes the chunk that waits, if it has messages, and its indexes.
    fn flush(&mut self) -> Result<(), McapError> {
        let chunk = std::mem::take(&mut self.chunk);
        if chunk.records.is_empty() {
            return Ok(());
        }
        let [first_ns, last_ns] = chunk.span.ends();
        let size = long(chunk.records.len())?;
        let record = Fields::default()
            .u64(first_ns)
            .u64(last_ns)
            .u64(size)
            .u32(Crc::new().with(&chunk.records).value())
            .counted(b"")?
            .u64(size)
            .raw(&chunk.records)
            .record(Op::Chunk)?;
        let start = self.sink.written;
        self.sink.put(&record)?;
        let index_start = self.sink.written;
        let mut offsets = Fields::default();
        for (topic, messages) in &chunk.index {
            offsets = offsets.u16(topic.0).u64(self.sink.written);
            let index = Fields::default().u16(topic.0).counted(messages.bytes())?;
            self.sink.put(&index.record(Op::MessageIndex)?)?;
        }
        let entry = Fields::default()
            .u64(first_ns)
            .u64(last_ns)
            .u64(start)
            .u64(index_start - start)
            .counted(offsets.bytes())?
            .u64(self.sink.written - index_start)
            .counted(b"")?
            .u64(size)
            .u64(size);
        self.summary.chunks.extend(entry.record(Op::ChunkIndex)?);
        self.summary.chunk_count += 1;
        Ok(())
    }

    /// Writes what waits and the summary, and gives the output back.
    ///
    /// # Errors
    ///
    /// [`McapError::Io`] if the output refuses it.
    pub fn finish(mut self) -> Result<W, McapError> {
        self.flush()?;
        let data_crc = self.sink.crc.value();
        let end = Fields::default().u32(data_crc).record(Op::DataEnd)?;
        self.sink.put(&end)?;
        let start = self.sink.written;
        self.sink.crc = Crc::new();
        let summary = std::mem::take(&mut self.summary);
        let statistics = summary.statistics()?;
        let mut offsets = Vec::new();
        for (op, records) in [
            (Op::Schema, summary.schemas),
            (Op::Channel, summary.channels),
            (Op::Statistics, statistics),
            (Op::ChunkIndex, summary.chunks),
        ] {
            let group = Fields::default()
                .u8(op.code())
                .u64(self.sink.written)
                .u64(long(records.len())?);
            self.sink.put(&records)?;
            if !records.is_empty() {
                offsets.extend(group.record(Op::SummaryOffset)?);
            }
        }
        let offsets_start = self.sink.written;
        self.sink.put(&offsets)?;
        // The checksum goes to the end of the footer's second field.
        let footer = Fields::default().u64(start).u64(offsets_start);
        let whole = footer.clone().u32(0).record(Op::Footer)?;
        let (before_crc, _) = whole.split_at(whole.len() - 4);
        self.sink.put(before_crc)?;
        let crc = self.sink.crc.value();
        self.sink.put(&crc.to_le_bytes())?;
        self.sink.put(&MAGIC)?;
        self.sink.out.flush()?;
        Ok(self.sink.out)
    }
}

impl Summary {
    /// The statistics record.
    fn statistics(&self) -> Result<Vec<u8>, McapError> {
        let topics = u16::try_from(self.counts.len()).map_err(|_| McapError::TooLong)?;
        let messages = self.counts.iter().copied().map(u64::from).sum();
        let mut counts = Fields::default();
        for (id, count) in (1_u16..).zip(&self.counts) {
            counts = counts.u16(id).u64(u64::from(*count));
        }
        let [first_ns, last_ns] = self.span.ends();
        Fields::default()
            .u64(messages)
            .u16(topics)
            .u32(u32::from(topics))
            // No attachments and no metadata.
            .u32(0)
            .u32(0)
            .u32(self.chunk_count)
            .u64(first_ns)
            .u64(last_ns)
            .counted(counts.bytes())?
            .record(Op::Statistics)
    }
}
