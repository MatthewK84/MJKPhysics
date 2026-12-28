//! `mjk terrain import`: a survey of real ground as a terrain file
//! ([#62](https://github.com/MatthewK84/MJKPhysics/issues/62)).
//!
//! It reads an uncompressed `GeoTIFF` of heights in meters on a map projected in meters, such as the
//! ones that the U.S. Geological Survey's elevation service exports.

use std::io::Cursor;
use std::ops::RangeInclusive;

use mjk_sim::config::{Elevations, fingerprint};
use mjk_sim::run_log::hex;
use tiff::decoder::{Decoder, DecodingResult};
use tiff::tags::Tag;

use crate::exit::{Exit, Failure};
use crate::files;

/// The heights that ground on the Earth can have, m above sea level. Surveys mark a missing height
/// with a number far beyond them.
const POSSIBLE_M: RangeInclusive<f64> = -500.0..=9_000.0;

/// How far apart the two spacings of a square grid may be, as a share of one.
const SQUARE_WITHIN: f64 = 1e-6;

/// The `GeoTIFF` key for the kind of coordinates, and its value for a projected map.
const MODEL_TYPE: (u32, u32) = (1024, 1);

/// The `GeoTIFF` key for the unit of a projected map, and its value for meters.
const LINEAR_UNIT: (u32, u32) = (3076, 9001);

/// Writes the heights in the `GeoTIFF` at `survey` to the terrain file `out`, and says what is in it.
///
/// # Errors
///
/// An input failure if the survey is not a map of heights this can read, and an I/O failure if a
/// file cannot be read or written.
pub fn import(survey: &str, out: &str) -> Result<Exit, Failure> {
    let terrain = read(&files::read_bytes(survey)?)
        .map_err(|reason| Failure::new(Exit::Input, format!("{survey}: {reason}")))?;
    let bytes = terrain.write();
    files::write_bytes(out, &bytes)?;
    let [north, east] = terrain.points();
    let [lowest_m, highest_m] = terrain.range_m();
    println!(
        "{out}: {north} by {east} heights {} m apart, from {lowest_m:.1} m to {highest_m:.1} m, \
         fingerprint {}",
        terrain.spacing_m(),
        hex(fingerprint(&bytes))
    );
    Ok(Exit::Success)
}

/// The heights in the `GeoTIFF` `bytes`, or why they cannot be used.
fn read(bytes: &[u8]) -> Result<Elevations, String> {
    let mut decoder = Decoder::new(Cursor::new(bytes)).map_err(|error| error.to_string())?;
    check_projection(&keys(&mut decoder)?)?;
    let spacing_m = spacing_m(&mut decoder)?;
    let (east, north) = decoder.dimensions().map_err(|error| error.to_string())?;
    let image = decoder.read_image().map_err(|error| error.to_string())?;
    let rows =
        heights_m(image).ok_or("its heights are neither 16-bit whole numbers nor fractions")?;
    let [north, east] = [north, east].map(|count| usize::try_from(count).unwrap_or(usize::MAX));
    if let Some(at) = rows.iter().position(|own| !POSSIBLE_M.contains(own)) {
        let (row, column) = (at / east + 1, at % east + 1);
        return Err(format!("there is no height in row {row}, column {column}"));
    }
    // A picture's first row is its north edge; a terrain file's is its south edge.
    let heights: Vec<f64> = rows.chunks(east).rev().flatten().copied().collect();
    Elevations::new(spacing_m, [north, east], heights).map_err(|error| error.to_string())
}

/// The keys that say what the map's coordinates are, four numbers each, the first of them the key and
/// the last its value.
fn keys(decoder: &mut Decoder<Cursor<&[u8]>>) -> Result<Vec<u32>, String> {
    decoder
        .get_tag_u32_vec(Tag::GeoKeyDirectoryTag)
        .map_err(|_| "it does not say where on the Earth it is".to_owned())
}

/// The map must be projected, in meters: on one in degrees, a step east is shorter than one north.
fn check_projection(keys: &[u32]) -> Result<(), String> {
    let value = |wanted: u32| {
        let mut entries = keys.chunks_exact(4);
        let entry = entries.find(|entry| entry.first() == Some(&wanted));
        entry.and_then(<[u32]>::last).copied()
    };
    let (key, projected) = MODEL_TYPE;
    if value(key) != Some(projected) {
        return Err("it is not projected in meters: ask for a UTM zone".to_owned());
    }
    let (unit, meter) = LINEAR_UNIT;
    if value(unit).is_some_and(|own| own != meter) {
        return Err("it is projected in another unit than meters".to_owned());
    }
    Ok(())
}

/// The distance between two heights, which must be the same both ways.
fn spacing_m(decoder: &mut Decoder<Cursor<&[u8]>>) -> Result<f64, String> {
    let scale = decoder.get_tag_f64_vec(Tag::ModelPixelScaleTag);
    let scale = scale.map_err(|_| "it does not say how far apart its heights are".to_owned())?;
    match scale.as_slice() {
        [east, north, ..] if (east - north).abs() <= SQUARE_WITHIN * east.abs() => Ok(*east),
        [east, north, ..] => Err(format!(
            "its heights are {east} m apart one way and {north} m the other"
        )),
        _ => Err("it does not say how far apart its heights are".to_owned()),
    }
}

/// The heights in an image, m; `None` for a kind that surveys do not use.
fn heights_m(image: DecodingResult) -> Option<Vec<f64>> {
    match image {
        DecodingResult::F32(own) => Some(own.into_iter().map(f64::from).collect()),
        DecodingResult::F64(own) => Some(own),
        DecodingResult::I16(own) => Some(own.into_iter().map(f64::from).collect()),
        DecodingResult::U16(own) => Some(own.into_iter().map(f64::from).collect()),
        _ => None,
    }
}
