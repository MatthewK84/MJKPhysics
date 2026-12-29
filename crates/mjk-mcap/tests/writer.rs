//! The MCAP writer (#79): files read back record by record, with every length, place, count and checksum
//! compared to what the specification (<https://mcap.dev/spec>) says it must be.

use std::collections::BTreeMap;
use std::error::Error;
use std::io::{self, Write};

use mjk_mcap::{McapError, Topic, Writer};

const MAGIC: &[u8] = b"\x89MCAP0\r\n";
/// Bytes of a message record around the message.
const AROUND: usize = 31;

const STATE: Topic<'static> = Topic {
    name: "/state",
    encoding: "json",
    schema: "State",
    schema_encoding: "jsonschema",
    schema_text: "{\"type\":\"object\"}",
};
const EVENTS: Topic<'static> = Topic {
    name: "/events",
    encoding: "text",
    schema: "Event",
    schema_encoding: "",
    schema_text: "",
};

type Outcome<T> = Result<T, Box<dyn Error>>;

/// CRC-32 bit by bit, apart from the crate's table.
fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for byte in bytes {
        crc ^= u32::from(*byte);
        for _ in 0..8 {
            let odd = crc & 1;
            crc = (crc >> 1) ^ (0xEDB8_8320 * odd);
        }
    }
    !crc
}

/// Reads fields one after another.
struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, count: usize) -> Outcome<&'a [u8]> {
        let (own, rest) = self.0.split_at_checked(count).ok_or("too short")?;
        self.0 = rest;
        Ok(own)
    }

    fn u16(&mut self) -> Outcome<u16> {
        Ok(u16::from_le_bytes(self.take(2)?.try_into()?))
    }

    fn u32(&mut self) -> Outcome<u32> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into()?))
    }

    fn u64(&mut self) -> Outcome<u64> {
        Ok(u64::from_le_bytes(self.take(8)?.try_into()?))
    }

    /// Bytes after their 32-bit length.
    fn counted(&mut self) -> Outcome<&'a [u8]> {
        let count = usize::try_from(self.u32()?)?;
        self.take(count)
    }

    fn text(&mut self) -> Outcome<&'a str> {
        Ok(std::str::from_utf8(self.counted()?)?)
    }
}

/// A record and where it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Record<'a> {
    op: u8,
    at: u64,
    length: u64,
    content: &'a [u8],
}

/// The records in `bytes`, the first of which is at `start`.
fn records(bytes: &[u8], start: u64) -> Outcome<Vec<Record<'_>>> {
    let mut reader = Reader(bytes);
    let mut found = Vec::new();
    let mut at = start;
    while !reader.0.is_empty() {
        let [op] = reader.take(1)?.try_into()?;
        let size = reader.u64()?;
        let content = reader.take(usize::try_from(size)?)?;
        let length = size + 9;
        found.push(Record {
            op,
            at,
            length,
            content,
        });
        at += length;
    }
    Ok(found)
}

/// The records of a whole file.
fn whole(file: &[u8]) -> Outcome<Vec<Record<'_>>> {
    let inner = file.strip_prefix(MAGIC).ok_or("no magic first")?;
    records(inner.strip_suffix(MAGIC).ok_or("no magic last")?, 8)
}

fn ops(records: &[Record<'_>]) -> Vec<u8> {
    records.iter().map(|record| record.op).collect()
}

/// Two topics and three messages, in one chunk.
fn small() -> Outcome<Vec<u8>> {
    let mut writer = Writer::new(Vec::new(), "a test")?;
    let state = writer.topic(&STATE)?;
    let events = writer.topic(&EVENTS)?;
    writer.message(state, 2_000, b"{\"a\":1}")?;
    writer.message(events, 1_000, b"up")?;
    writer.message(state, 3_000, b"{}")?;
    Ok(writer.finish()?)
}

#[test]
fn the_checksum_is_the_standard_one() {
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
}

#[test]
fn a_file_has_its_records_in_the_specified_order() -> Outcome<()> {
    let file = small()?;
    let all = whole(&file)?;
    let data = [0x01, 0x03, 0x04, 0x03, 0x04, 0x06, 0x07, 0x07, 0x0F];
    let summary = [
        0x03, 0x03, 0x04, 0x04, 0x0B, 0x08, 0x0E, 0x0E, 0x0E, 0x0E, 0x02,
    ];
    assert_eq!(ops(&all), [&data[..], &summary].concat());
    let mut header = Reader(all.first().ok_or("no header")?.content);
    assert_eq!((header.text()?, header.text()?), ("", "a test"));
    assert!(header.0.is_empty());
    Ok(())
}

#[test]
fn topics_have_their_schemas() -> Outcome<()> {
    let file = small()?;
    let all = whole(&file)?;
    let of = |op: u8| all.iter().filter(move |record| record.op == op);
    let schemas: Vec<&Record<'_>> = of(0x03).collect();
    let channels: Vec<&Record<'_>> = of(0x04).collect();
    for (place, (id, topic)) in [(1, STATE), (2, EVENTS), (1, STATE), (2, EVENTS)]
        .into_iter()
        .enumerate()
    {
        let mut schema = Reader(schemas.get(place).ok_or("too few schemas")?.content);
        assert_eq!(schema.u16()?, id);
        assert_eq!(schema.text()?, topic.schema);
        assert_eq!(schema.text()?, topic.schema_encoding);
        assert_eq!(schema.text()?, topic.schema_text);
        assert!(schema.0.is_empty());
        let mut channel = Reader(channels.get(place).ok_or("too few channels")?.content);
        assert_eq!((channel.u16()?, channel.u16()?), (id, id));
        assert_eq!(channel.text()?, topic.name);
        assert_eq!(channel.text()?, topic.encoding);
        assert_eq!(channel.counted()?, b"", "no metadata");
        assert!(channel.0.is_empty());
    }
    Ok(())
}

/// A chunk's messages, each with its place in the chunk: topic, sequence, time and text.
type Said<'a> = (u64, u16, u32, u64, &'a [u8]);

/// What a chunk says of itself, and its messages.
fn chunk(content: &[u8]) -> Outcome<([u64; 2], Vec<Said<'_>>)> {
    let mut reader = Reader(content);
    let span = [reader.u64()?, reader.u64()?];
    let size = reader.u64()?;
    let crc = reader.u32()?;
    assert_eq!(reader.text()?, "", "not compressed");
    assert_eq!(reader.u64()?, size);
    let inner = reader.0;
    assert_eq!(u64::try_from(inner.len())?, size);
    assert_eq!(crc, crc32(inner));
    let mut said = Vec::new();
    for record in records(inner, 0)? {
        assert_eq!(record.op, 0x05);
        let mut message = Reader(record.content);
        let (topic, sequence) = (message.u16()?, message.u32()?);
        let time_ns = message.u64()?;
        assert_eq!(message.u64()?, time_ns, "published when logged");
        said.push((record.at, topic, sequence, time_ns, message.0));
    }
    Ok((span, said))
}

#[test]
fn a_chunk_holds_the_messages_and_indexes_follow_it() -> Outcome<()> {
    let file = small()?;
    let all = whole(&file)?;
    let own = all.iter().find(|record| record.op == 0x06);
    let (span, said) = chunk(own.ok_or("no chunk")?.content)?;
    assert_eq!(span, [1_000, 3_000]);
    let second = 7 + u64::try_from(AROUND)?;
    let third = second + 2 + u64::try_from(AROUND)?;
    let expected: [Said<'_>; 3] = [
        (0, 1, 1, 2_000, b"{\"a\":1}"),
        (second, 2, 1, 1_000, b"up"),
        (third, 1, 2, 3_000, b"{}"),
    ];
    assert_eq!(said, expected);
    let indexes = all.iter().filter(|record| record.op == 0x07);
    let mut found = Vec::new();
    for record in indexes {
        let mut index = Reader(record.content);
        let topic = index.u16()?;
        let mut entries = Reader(index.counted()?);
        assert!(index.0.is_empty());
        while !entries.0.is_empty() {
            found.push((topic, entries.u64()?, entries.u64()?));
        }
    }
    assert_eq!(
        found,
        [(1, 2_000, 0), (1, 3_000, third), (2, 1_000, second)]
    );
    Ok(())
}

/// Every index of a chunk in the summary, checked against the chunk and the indexes after it.
fn check_chunk_indexes(all: &[Record<'_>]) -> Outcome<usize> {
    let entries: Vec<&Record<'_>> = all.iter().filter(|record| record.op == 0x08).collect();
    for entry in &entries {
        let mut index = Reader(entry.content);
        let span = [index.u64()?, index.u64()?];
        let (start, length) = (index.u64()?, index.u64()?);
        let place = all.iter().position(|record| record.at == start);
        let place = place.ok_or("no record there")?;
        let own = all.get(place).ok_or("no record there")?;
        assert_eq!((own.op, own.length), (0x06, length));
        assert_eq!(chunk(own.content)?.0, span);
        let mut offsets = Reader(index.counted()?);
        let mut total = 0;
        let mut next = all.iter().skip(place + 1);
        while !offsets.0.is_empty() {
            let (topic, at) = (offsets.u16()?, offsets.u64()?);
            let follower = next.next().ok_or("no index after the chunk")?;
            assert_eq!((follower.op, follower.at), (0x07, at));
            assert_eq!(Reader(follower.content).u16()?, topic);
            total += follower.length;
        }
        assert!(next.next().is_some_and(|record| record.op != 0x07));
        assert_eq!(index.u64()?, total);
        assert_eq!(index.text()?, "");
        let mut content = Reader(own.content);
        content.take(16)?;
        let size = content.u64()?;
        assert_eq!((index.u64()?, index.u64()?), (size, size));
        assert!(index.0.is_empty());
    }
    Ok(entries.len())
}

/// The checksums, and the footer's and the offsets' places.
fn check_ends(file: &[u8]) -> Outcome<()> {
    let all = whole(file)?;
    let upto = |at: u64| Ok::<_, Box<dyn Error>>(file.get(..usize::try_from(at)?).unwrap_or(&[]));
    let end = all.iter().position(|record| record.op == 0x0F);
    let end = end.ok_or("no end of data")?;
    let data_end = all.get(end).ok_or("no end of data")?;
    assert_eq!(Reader(data_end.content).u32()?, crc32(upto(data_end.at)?));
    let summary = all.get(end + 1..).ok_or("no summary")?;
    let footer = summary.last().ok_or("no footer")?;
    let mut fields = Reader(footer.content);
    let start = fields.u64()?;
    assert_eq!(start, data_end.at + data_end.length);
    let first_offset = summary.iter().find(|record| record.op == 0x0E);
    assert_eq!(fields.u64()?, first_offset.ok_or("no offsets")?.at);
    let crc = fields.u32()?;
    assert!(fields.0.is_empty());
    let checked = upto(footer.at + 9 + 16)?.get(usize::try_from(start)?..);
    assert_eq!(crc, crc32(checked.ok_or("no summary")?));

    let mut groups: BTreeMap<u8, (u64, u64)> = BTreeMap::new();
    for record in summary.iter().filter(|record| record.op != 0x0E) {
        groups.entry(record.op).or_insert((record.at, 0)).1 += record.length;
    }
    let mut told = BTreeMap::new();
    for record in summary.iter().filter(|record| record.op == 0x0E) {
        let mut offset = Reader(record.content);
        let [op] = offset.take(1)?.try_into()?;
        told.insert(op, (offset.u64()?, offset.u64()?));
    }
    groups.remove(&0x02);
    assert_eq!(told, groups);
    Ok(())
}

/// Messages, schemas, channels and chunks, then the span and the messages of each topic.
type Counts = (u64, u16, u32, u32, [u64; 2], Vec<(u16, u64)>);

fn statistics(all: &[Record<'_>]) -> Outcome<Counts> {
    let record = all.iter().find(|record| record.op == 0x0B);
    let mut reader = Reader(record.ok_or("no statistics")?.content);
    let (messages, schemas, channels) = (reader.u64()?, reader.u16()?, reader.u32()?);
    assert_eq!((reader.u32()?, reader.u32()?), (0, 0), "nothing attached");
    let chunks = reader.u32()?;
    let span = [reader.u64()?, reader.u64()?];
    let mut each = Reader(reader.counted()?);
    let mut counts = Vec::new();
    while !each.0.is_empty() {
        counts.push((each.u16()?, each.u64()?));
    }
    assert!(reader.0.is_empty());
    Ok((messages, schemas, channels, chunks, span, counts))
}

#[test]
fn the_summary_says_where_everything_is() -> Outcome<()> {
    let file = small()?;
    check_ends(&file)?;
    let all = whole(&file)?;
    assert_eq!(check_chunk_indexes(&all)?, 1);
    let counts = vec![(1, 2), (2, 1)];
    assert_eq!(statistics(&all)?, (3, 2, 2, 1, [1_000, 3_000], counts));
    Ok(())
}

#[test]
fn a_chunk_ends_at_a_megabyte() -> Outcome<()> {
    let mut writer = Writer::new(Vec::new(), "")?;
    let state = writer.topic(&STATE)?;
    let events = writer.topic(&EVENTS)?;
    let full = vec![b' '; (1 << 20) - AROUND];
    writer.message(state, 5, &full)?;
    writer.message(events, 6, b"one byte short of it")?;
    writer.message(state, 7, &vec![b' '; (1 << 20) - 1 - 20 - 2 * AROUND])?;
    writer.message(state, 8, b"last")?;
    let file = writer.finish()?;
    check_ends(&file)?;
    let all = whole(&file)?;
    assert_eq!(check_chunk_indexes(&all)?, 2);
    let mut sizes = Vec::new();
    for record in all.iter().filter(|record| record.op == 0x06) {
        let (span, said) = chunk(record.content)?;
        sizes.push((span, said.len()));
    }
    assert_eq!(sizes, [([5, 5], 1), ([6, 8], 3)]);
    let counts = vec![(1, 3), (2, 1)];
    assert_eq!(statistics(&all)?, (4, 2, 2, 2, [5, 8], counts));
    Ok(())
}

#[test]
fn a_file_without_messages_has_no_chunk() -> Outcome<()> {
    let file = Writer::new(Vec::new(), "")?.finish()?;
    check_ends(&file)?;
    let all = whole(&file)?;
    assert_eq!(ops(&all), [0x01, 0x0F, 0x0B, 0x0E, 0x02]);
    assert_eq!(statistics(&all)?, (0, 0, 0, 0, [0, 0], Vec::new()));
    Ok(())
}

#[test]
fn there_is_no_room_for_a_topic_too_many() -> Outcome<()> {
    let mut writer = Writer::new(Vec::new(), "")?;
    for _ in 0..u16::MAX {
        writer.topic(&EVENTS)?;
    }
    let refused = writer.topic(&EVENTS);
    assert!(matches!(refused, Err(McapError::TooLong)));
    let message = McapError::TooLong.to_string();
    assert_eq!(message, "the log is too long for an MCAP file");
    Ok(())
}

/// An output with room for so many bytes, which may refuse to flush.
struct Small {
    room: usize,
    flushes: bool,
}

impl Write for Small {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        let left = self.room.checked_sub(bytes.len());
        self.room = left.ok_or_else(|| io::Error::other("the disk is full"))?;
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        self.flushes
            .then_some(())
            .ok_or_else(|| io::Error::other("the disk is gone"))
    }
}

#[test]
fn an_output_that_fails_is_reported() -> Outcome<()> {
    let small = |room, flushes| Small { room, flushes };
    let full = Writer::new(small(3, true), "").err().ok_or("it had room")?;
    assert_eq!(full.to_string(), "the disk is full");
    let writer = Writer::new(small(1_000, false), "")?;
    let gone = writer.finish().err().ok_or("it was flushed")?;
    assert_eq!(gone.to_string(), "the disk is gone");
    assert!(Writer::new(small(1_000, true), "")?.finish().is_ok());
    Ok(())
}
