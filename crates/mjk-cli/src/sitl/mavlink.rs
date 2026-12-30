//! `MAVLink`'s second version, as far as an autopilot needs it from us: packets, and the fields in them.
//!
//! A packet is a header, a payload and a checksum. The fields are where the message definitions of the
//! project put them, <https://mavlink.io/en/messages/common.html>: the longest types first, and all the
//! least significant byte first. Zeros at the end of a payload may be left out.

use std::array;

/// What a packet begins with.
const MAGIC: u8 = 0xFD;
/// Bytes before the payload: the magic number, the length, two of flags, the sequence number, the sender's
/// two and the message's three.
const HEADER: usize = 10;
/// Bytes of the checksum.
const CHECKSUM: usize = 2;
/// The longest payload.
const LONGEST: usize = 255;

/// The messages that we read or write, by their number and their extra byte: the checksum has it, so that
/// two sides whose definitions differ do not understand each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Heartbeat,
    MissionRequest,
    MissionCount,
    MissionAck,
    MissionRequestInt,
    MissionItemInt,
    CommandLong,
    CommandAck,
    HilActuatorControls,
    HilSensor,
    HilGps,
    DistanceSensor,
}

impl Kind {
    const ALL: [Self; 12] = [
        Self::Heartbeat,
        Self::MissionRequest,
        Self::MissionCount,
        Self::MissionAck,
        Self::MissionRequestInt,
        Self::MissionItemInt,
        Self::CommandLong,
        Self::CommandAck,
        Self::HilActuatorControls,
        Self::HilSensor,
        Self::HilGps,
        Self::DistanceSensor,
    ];

    /// The message's number and its extra byte.
    const fn numbers(self) -> (u8, u8) {
        match self {
            Self::Heartbeat => (0, 50),
            Self::MissionRequest => (40, 230),
            Self::MissionCount => (44, 221),
            Self::MissionAck => (47, 153),
            Self::MissionRequestInt => (51, 196),
            Self::MissionItemInt => (73, 38),
            Self::CommandLong => (76, 152),
            Self::CommandAck => (77, 143),
            Self::HilActuatorControls => (93, 47),
            Self::HilSensor => (107, 108),
            Self::HilGps => (113, 124),
            Self::DistanceSensor => (132, 85),
        }
    }

    /// The message whose number has the bytes `number`, the least significant first.
    fn numbered(number: [u8; 3]) -> Option<Self> {
        let [low, 0, 0] = number else {
            return None;
        };
        Self::ALL.into_iter().find(|kind| kind.numbers().0 == low)
    }
}

/// Who sends a packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sender {
    /// The system.
    pub system: u8,
    /// Its component.
    pub component: u8,
}

/// A payload that grows field by field, in the order that the wire has them.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Payload(Vec<u8>);

impl Payload {
    /// Adds the bytes of a number, the least significant first.
    #[must_use]
    pub fn with<const N: usize>(mut self, bytes: [u8; N]) -> Self {
        self.0.extend(bytes);
        self
    }

    /// Adds `values` as numbers of single precision.
    #[must_use]
    pub fn floats(self, values: impl IntoIterator<Item = f64>) -> Self {
        let bytes = values.into_iter().map(|value| single(value).to_le_bytes());
        bytes.fold(self, Self::with)
    }

    /// The packet with this as its payload, the sender's `sequence`th.
    #[must_use]
    pub fn packet(&self, kind: Kind, from: Sender, sequence: u8) -> Vec<u8> {
        let (number, extra) = kind.numbers();
        let kept = self.0.iter().rposition(|byte| *byte != 0).unwrap_or(0) + 1;
        let payload = self.0.get(..kept).unwrap_or_default();
        let length = u8::try_from(payload.len()).unwrap_or(u8::MAX);
        let Sender { system, component } = from;
        let mut packet = vec![
            MAGIC, length, 0, 0, sequence, system, component, number, 0, 0,
        ];
        packet.extend(payload);
        let sum = checksum(packet.iter().skip(1), extra);
        packet.extend(sum.to_le_bytes());
        packet
    }
}

/// A message that has come in.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Message {
    /// Which it is.
    pub kind: Kind,
    /// Its payload, with the zeros at its end that were left out.
    payload: [u8; LONGEST],
}

impl Message {
    /// The `N` bytes of a field that begins at `at`; zeros beyond the longest payload.
    #[must_use]
    pub fn bytes<const N: usize>(&self, at: usize) -> [u8; N] {
        array::from_fn(|own| self.payload.get(at + own).copied().unwrap_or(0))
    }
}

/// Takes packets out of the bytes that come in.
#[derive(Clone, Debug, Default)]
pub struct Reader {
    waiting: Vec<u8>,
}

/// What stands at the beginning of the bytes that wait.
enum Next {
    /// A packet of so many bytes, with a message that we read if there is one.
    Packet(usize, Option<Box<Message>>),
    /// So many bytes that are no packet.
    Noise(usize),
    /// A packet that has not all come in.
    Unfinished,
}

impl Reader {
    /// Adds bytes that have come in.
    pub fn take(&mut self, bytes: &[u8]) {
        self.waiting.extend(bytes);
    }

    /// The next message among the bytes, if one is complete. Those that we do not read, and what is no
    /// packet, are passed over.
    pub fn message(&mut self) -> Option<Message> {
        // bound: every pass but the last takes at least a byte out.
        loop {
            let (length, message) = match next(&self.waiting) {
                Next::Packet(length, message) => (length, message),
                Next::Noise(length) => (length, None),
                Next::Unfinished => return None,
            };
            self.waiting.drain(..length.min(self.waiting.len()));
            if message.is_some() {
                return message.map(|own| *own);
            }
        }
    }
}

/// What `bytes` begin with.
fn next(bytes: &[u8]) -> Next {
    let start = bytes.iter().position(|byte| *byte == MAGIC);
    let start = start.unwrap_or(bytes.len());
    if start > 0 {
        return Next::Noise(start);
    }
    let Some((header, rest)) = bytes.split_at_checked(HEADER) else {
        return Next::Unfinished;
    };
    let [_, length, flags, _, _, _, _, number @ ..] = header else {
        return Next::Unfinished;
    };
    if *flags != 0 {
        // It is signed, or in some later form.
        return Next::Noise(1);
    }
    let length = usize::from(*length);
    let Some((payload, [low, high, ..])) = rest.split_at_checked(length) else {
        return Next::Unfinished;
    };
    let number = number.try_into().unwrap_or([u8::MAX; 3]);
    let whole = HEADER + length + CHECKSUM;
    let Some(kind) = Kind::numbered(number) else {
        return Next::Packet(whole, None);
    };
    let sum = checksum(header.iter().skip(1).chain(payload), kind.numbers().1);
    if sum != u16::from_le_bytes([*low, *high]) {
        return Next::Noise(1);
    }
    let payload = array::from_fn(|at| payload.get(at).copied().unwrap_or(0));
    Next::Packet(whole, Some(Box::new(Message { kind, payload })))
}

/// The checksum of `bytes` and the message's `extra` one, CRC-16/MCRF4XX.
fn checksum<'a>(bytes: impl Iterator<Item = &'a u8>, extra: u8) -> u16 {
    bytes.copied().chain([extra]).fold(u16::MAX, |sum, byte| {
        let [low, high] = sum.to_le_bytes();
        let mixed = byte ^ low;
        let mixed = u16::from(mixed ^ (mixed << 4));
        u16::from(high) ^ (mixed << 8) ^ (mixed << 3) ^ (mixed >> 4)
    })
}

/// `value` in single precision, the nearest.
fn single(value: f64) -> f32 {
    value.to_string().parse().unwrap_or(f32::NAN)
}

/// `value` as a whole number, the nearest; the type's `T::default()` if it does not fit.
pub fn whole<T: std::str::FromStr + Default>(value: f64) -> T {
    format!("{value:.0}").parse().unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::{Kind, Message, Payload, Reader, Sender, checksum, whole};

    const FROM: Sender = Sender {
        system: 7,
        component: 9,
    };

    fn messages(bytes: &[u8]) -> Vec<Message> {
        let mut reader = Reader::default();
        reader.take(bytes);
        std::iter::from_fn(|| reader.message()).collect()
    }

    /// The published check value of CRC-16/MCRF4XX.
    #[test]
    fn the_checksum_is_the_published_one() {
        assert_eq!(checksum(b"12345678".iter(), b'9'), 0x6F91);
    }

    #[test]
    fn a_packet_has_a_header_and_leaves_out_the_zeros_at_its_end() {
        let packet = Payload::default()
            .with([1, 0, 2, 0, 0])
            .packet(Kind::CommandAck, FROM, 200);
        let (head, sum) = packet.split_at(packet.len() - 2);
        assert_eq!(head, [0xFD, 3, 0, 0, 200, 7, 9, 77, 0, 0, 1, 0, 2]);
        let wanted = checksum(head[1..].iter(), 143);
        assert_eq!(sum, wanted.to_le_bytes());
        // One byte is always there.
        let empty = Payload::default().with([0; 9]);
        assert_eq!(empty.packet(Kind::Heartbeat, FROM, 0).len(), 13);
    }

    #[test]
    fn what_is_written_reads_back_whole_and_in_pieces() {
        let packet = Payload::default()
            .with(500_u16.to_le_bytes())
            .floats([-1.5, 0.1])
            .with([0; 4])
            .packet(Kind::MissionCount, FROM, 1);
        let mut reader = Reader::default();
        for byte in &packet[..packet.len() - 1] {
            reader.take(&[*byte]);
            assert_eq!(reader.message(), None);
        }
        reader.take(&packet[packet.len() - 1..]);
        let message = reader.message();
        let message = message.expect("the packet is complete");
        assert_eq!(message.kind, Kind::MissionCount);
        assert_eq!(u16::from_le_bytes(message.bytes(0)), 500);
        assert_eq!(
            f32::from_le_bytes(message.bytes(2)).to_bits(),
            (-1.5_f32).to_bits()
        );
        assert_eq!(
            f32::from_le_bytes(message.bytes(6)).to_bits(),
            0.1_f32.to_bits()
        );
        assert_eq!(message.bytes(10), [0; 4]);
        assert_eq!(message.bytes(254), [0; 2], "beyond its end");
        assert_eq!(reader.message(), None);
    }

    #[test]
    fn what_is_no_message_of_ours_is_passed_over() {
        let good = Payload::default().with([1, 2]);
        let good = good.packet(Kind::CommandAck, FROM, 0);
        assert_eq!(messages(&good).len(), 1);
        let mut damaged = good.clone();
        damaged[10] ^= 1;
        let mut signed = good.clone();
        signed[2] = 1;
        // A message that we do not know, and one whose number is ours but for its higher bytes.
        let mut unknown = good.clone();
        unknown[7] = 78;
        let mut high = good.clone();
        high[8] = 1;
        for bad in [damaged, signed, unknown, high, b"hello".to_vec()] {
            assert_eq!(messages(&bad), [], "{bad:?}");
            let both = [bad, good.clone()].concat();
            assert_eq!(messages(&both), messages(&good), "{both:?}");
        }
    }

    #[test]
    fn a_number_becomes_the_nearest_whole_one_that_fits() {
        let whole_i16 = [-2.6, 0.4, 32767.4, 32768.0, f64::NAN].map(whole::<i16>);
        assert_eq!(whole_i16, [-3, 0, 32767, 0, 0]);
        assert_eq!(whole::<u16>(-1.0), 0);
        assert_eq!(whole::<i32>(473_977_419.7), 473_977_420);
    }
}
