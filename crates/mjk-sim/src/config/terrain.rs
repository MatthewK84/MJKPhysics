//! Terrain files ([#62](https://github.com/MatthewK84/MJKPhysics/issues/62)): the heights of real
//! ground on a square grid, too many to write in a scenario.
//!
//! A file is a header of 40 bytes and then one 16-bit whole number for each height, in rows from
//! the south, each from west to east. Every number is little-endian:
//!
//! | Bytes | Type | Meaning |
//! |---|---|---|
//! | 0–7 | text | `MJKTERR1` |
//! | 8–11 | `u32` | Heights from south to north |
//! | 12–15 | `u32` | Heights from west to east |
//! | 16–23 | `f64` | Distance between two heights, m |
//! | 24–31 | `f64` | The lowest height, m above sea level |
//! | 32–39 | `f64` | How much one step of a height is, m |
//!
//! `mjk terrain import` writes one from a survey.

use mjk_contact::{HeightField, TerrainError};
use mjk_core::{EngineError, FieldPath};
use mjk_math::{StateHasher, Vec3};
use toml::de::{DeTable, DeValue};

/// What a terrain file starts with; the last digit is the format's version.
const MAGIC: &[u8; 8] = b"MJKTERR1";

/// The header's size, bytes.
const HEADER: usize = 40;

/// Steps between the lowest height and the highest.
const STEPS: f64 = 65_535.0;

/// The finest step written, m.
const FINEST_STEP_M: f64 = 0.01;

/// The heights of a piece of the Earth, above sea level.
#[derive(Clone, Debug, PartialEq)]
pub struct Elevations {
    spacing_m: f64,
    points: [usize; 2],
    heights_m: Vec<f64>,
}

impl Elevations {
    /// Heights `spacing_m` apart, `points` of them to the north and to the east, in rows from the
    /// south, each from west to east.
    ///
    /// # Errors
    ///
    /// As [`HeightField::new`].
    pub fn new(
        spacing_m: f64,
        points: [usize; 2],
        heights_m: Vec<f64>,
    ) -> Result<Self, TerrainError> {
        HeightField::new(Vec3::zero(), spacing_m, points, &heights_m)?;
        Ok(Self {
            spacing_m,
            points,
            heights_m,
        })
    }

    /// The heights in the terrain file `bytes`, which errors call `document`.
    ///
    /// # Errors
    ///
    /// An [`EngineError::Config`] if it is not a terrain file, or is cut short or too long, or its
    /// heights cannot be used.
    pub fn read(document: &str, bytes: &[u8]) -> Result<Self, EngineError> {
        let refuse = |reason: String| EngineError::config(document, FieldPath::root(), reason);
        let header = Header::read(bytes).ok_or_else(|| {
            refuse("is not a terrain file: `mjk terrain import` writes one".into())
        })?;
        let body = bytes.get(HEADER..).unwrap_or_default();
        let [north, east] = header.points;
        let wanted = north.checked_mul(east).and_then(|all| all.checked_mul(2));
        if wanted != Some(body.len()) {
            let found = body.len() / 2;
            return Err(refuse(format!(
                "says it has {north} by {east} heights; found {found}"
            )));
        }
        let steps = body.iter().step_by(2).zip(body.iter().skip(1).step_by(2));
        let heights_m = steps
            .map(|(low, high)| u16::from_le_bytes([*low, *high]))
            .map(|step| header.lowest_m + header.step_m * f64::from(step))
            .collect();
        Self::new(header.spacing_m, header.points, heights_m)
            .map_err(|error| refuse(error.to_string()))
    }

    /// The terrain file with these heights, each within half a step of what it was. A step is a
    /// centimeter, or what it takes for the highest to be 65,535 of them above the lowest.
    #[must_use]
    pub fn write(&self) -> Vec<u8> {
        let [lowest_m, highest_m] = self.range_m();
        let step_m = mjk_math::larger((highest_m - lowest_m) / STEPS, FINEST_STEP_M);
        let mut bytes = Vec::with_capacity(HEADER + 2 * self.heights_m.len());
        bytes.extend(MAGIC);
        for count in self.points {
            bytes.extend(u32::try_from(count).unwrap_or(u32::MAX).to_le_bytes());
        }
        for value in [self.spacing_m, lowest_m, step_m] {
            bytes.extend(value.to_le_bytes());
        }
        for height_m in &self.heights_m {
            bytes.extend(steps_above(height_m - lowest_m, step_m).to_le_bytes());
        }
        bytes
    }

    /// Heights to the north and to the east.
    #[must_use]
    pub const fn points(&self) -> [usize; 2] {
        self.points
    }

    /// The distance between two heights, m.
    #[must_use]
    pub const fn spacing_m(&self) -> f64 {
        self.spacing_m
    }

    /// The lowest height and the highest, m above sea level.
    #[must_use]
    pub fn range_m(&self) -> [f64; 2] {
        let start = [f64::INFINITY, f64::NEG_INFINITY];
        self.heights_m.iter().fold(start, |[low, high], own| {
            [mjk_math::smaller(low, *own), mjk_math::larger(high, *own)]
        })
    }

    /// The ground with the world's origin on it, `origin_m` north and east of its southwest corner;
    /// `None` if that is beyond it.
    #[must_use]
    pub fn around(&self, origin_m: [f64; 2]) -> Option<HeightField> {
        let [north_m, east_m] = origin_m;
        let field = |corner_m| {
            HeightField::new(corner_m, self.spacing_m, self.points, &self.heights_m).ok()
        };
        let level_m = field(Vec3::zero())?.height_m(north_m, east_m)?;
        field(Vec3::new(-north_m, -east_m, level_m))
    }
}

/// The start of a terrain file.
struct Header {
    points: [usize; 2],
    spacing_m: f64,
    lowest_m: f64,
    step_m: f64,
}

impl Header {
    /// The header `bytes` start with; `None` if they do not start with one.
    fn read(bytes: &[u8]) -> Option<Self> {
        let rest = bytes.strip_prefix(MAGIC)?;
        let (north, rest) = rest.split_first_chunk::<4>()?;
        let (east, rest) = rest.split_first_chunk::<4>()?;
        let (spacing, rest) = rest.split_first_chunk::<8>()?;
        let (lowest, rest) = rest.split_first_chunk::<8>()?;
        let (step, _) = rest.split_first_chunk::<8>()?;
        Some(Self {
            points: [
                usize::try_from(u32::from_le_bytes(*north)).ok()?,
                usize::try_from(u32::from_le_bytes(*east)).ok()?,
            ],
            spacing_m: f64::from_le_bytes(*spacing),
            lowest_m: f64::from_le_bytes(*lowest),
            step_m: f64::from_le_bytes(*step),
        })
    }
}

/// The whole number of steps nearest to `above_m`, found one binary digit at a time.
fn steps_above(above_m: f64, step_m: f64) -> u16 {
    let wanted = above_m / step_m + 0.5;
    (0..u16::BITS).rev().fold(0, |found, digit| {
        let next = found + (1 << digit);
        if f64::from(next) <= wanted {
            next
        } else {
            found
        }
    })
}

/// The fingerprint of a terrain file, by which a run log knows the one it was flown over.
#[must_use]
pub fn fingerprint(bytes: &[u8]) -> u64 {
    let mut hasher = StateHasher::new();
    hasher.write_bytes(bytes);
    hasher.finish()
}

/// The terrain file that the scenario or route in `text` names, relative to its own; `None` if it
/// names none, or cannot be read, which loading it reports.
#[must_use]
pub fn terrain_file(text: &str) -> Option<String> {
    let table = DeTable::parse(text).ok()?.into_inner();
    let ground = table.get("ground")?.get_ref();
    match ground.get("terrain")?.get_ref().get("file")?.get_ref() {
        DeValue::String(name) => Some(name.to_string()),
        _ => None,
    }
}
