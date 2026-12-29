//! The records of an MCAP file and how their fields are written.

use crate::McapError;

/// The first byte of a record, which says what it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Op {
    Header,
    Footer,
    Schema,
    Channel,
    Message,
    Chunk,
    MessageIndex,
    ChunkIndex,
    Statistics,
    SummaryOffset,
    DataEnd,
}

impl Op {
    pub const fn code(self) -> u8 {
        match self {
            Self::Header => 0x01,
            Self::Footer => 0x02,
            Self::Schema => 0x03,
            Self::Channel => 0x04,
            Self::Message => 0x05,
            Self::Chunk => 0x06,
            Self::MessageIndex => 0x07,
            Self::ChunkIndex => 0x08,
            Self::Statistics => 0x0B,
            Self::SummaryOffset => 0x0E,
            Self::DataEnd => 0x0F,
        }
    }
}

/// `length` as the 32-bit number that comes before what has that length.
pub fn short(length: usize) -> Result<u32, McapError> {
    u32::try_from(length).map_err(|_| McapError::TooLong)
}

/// `length` as a 64-bit number.
pub fn long(length: usize) -> Result<u64, McapError> {
    u64::try_from(length).map_err(|_| McapError::TooLong)
}

/// The fields of a record, all little-endian.
#[derive(Clone, Debug, Default)]
pub struct Fields(Vec<u8>);

impl Fields {
    pub fn u8(mut self, value: u8) -> Self {
        self.0.push(value);
        self
    }

    pub fn u16(mut self, value: u16) -> Self {
        self.0.extend(value.to_le_bytes());
        self
    }

    pub fn u32(mut self, value: u32) -> Self {
        self.0.extend(value.to_le_bytes());
        self
    }

    pub fn u64(mut self, value: u64) -> Self {
        self.0.extend(value.to_le_bytes());
        self
    }

    /// Bytes as they are.
    pub fn raw(mut self, bytes: &[u8]) -> Self {
        self.0.extend(bytes);
        self
    }

    /// A text, a map or a list, after its length in bytes.
    pub fn counted(self, bytes: &[u8]) -> Result<Self, McapError> {
        Ok(self.u32(short(bytes.len())?).raw(bytes))
    }

    /// The fields alone.
    pub fn bytes(&self) -> &[u8] {
        &self.0
    }

    /// The whole record.
    pub fn record(&self, op: Op) -> Result<Vec<u8>, McapError> {
        let length = long(self.0.len())?;
        Ok(Self::default().u8(op.code()).u64(length).raw(&self.0).0)
    }
}
