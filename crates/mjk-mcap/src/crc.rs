//! CRC-32 as in Ethernet and zlib, which MCAP checks its parts with.

/// The remainder of each byte, from the polynomial `0x04C1_1DB7` with its bits turned round.
const TABLE: [u32; 256] = table();

const fn table() -> [u32; 256] {
    let mut table = [0; 256];
    let mut rest = table.as_mut_slice();
    let mut byte = 0_u32;
    while let Some((first, others)) = rest.split_first_mut() {
        let mut value = byte;
        let mut bit = 0;
        while bit < 8 {
            let odd = value & 1 == 1;
            value >>= 1;
            if odd {
                value ^= 0xEDB8_8320;
            }
            bit += 1;
        }
        *first = value;
        rest = others;
        byte += 1;
    }
    table
}

/// A checksum in the making.
#[derive(Clone, Copy, Debug)]
pub struct Crc(u32);

impl Crc {
    pub const fn new() -> Self {
        Self(u32::MAX)
    }

    /// The checksum with `bytes` after what it has seen.
    pub fn with(self, bytes: &[u8]) -> Self {
        let step = |crc: u32, byte: &u8| {
            let [low, ..] = crc.to_le_bytes();
            let remainder = TABLE.get(usize::from(low ^ byte)).copied();
            (crc >> 8) ^ remainder.unwrap_or_default()
        };
        Self(bytes.iter().fold(self.0, step))
    }

    pub const fn value(self) -> u32 {
        !self.0
    }
}
