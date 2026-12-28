# Terrain files

A terrain file holds the heights of a piece of real ground on a square grid, for a
[scenario](scenarios.md#uneven-ground) to fly over. The project ships one,
`terrain/boulder-foothills.terrain`: 10 km by 10 km of Colorado, with the plain that the city of Boulder
stands on in the east and mountains up to 2,600 m in the west.

## The shipped terrain

| | |
|---|---|
| Source | U.S. Geological Survey, 3D Elevation Program (3DEP), as served on December 27, 2026 |
| License | Public domain, as a work of the U.S. government |
| Map | UTM zone 13 north, WGS 84: 472,000 m to 482,000 m east, 4,420,000 m to 4,430,000 m north |
| Heights | 1,001 by 1,001, one every 10 m, from 1,585.9 m to 2,600.4 m above sea level |
| Rounded | to 15.5 mm, so each is within 7.8 mm of the survey's |
| Size | 2.0 MB |

A height every 10 m has the mountains and valleys, and misses what is smaller: rocks, ditches, houses and
trees. South Boulder Peak is 6 m lower than it is, because no height was taken on its summit.

## Getting another

Any square of the United States can be had in the same way. The four numbers of `bbox` are the west, south,
east and north edges in meters, on the map whose number is given twice, here UTM zone 13 (32613). The edges
lie half a step beyond the outer heights.

```bash
curl -G -o survey.tif "https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage" \
  -d bbox=471995,4419995,482005,4430005 -d bboxSR=32613 -d imageSR=32613 -d size=1001,1001 \
  -d format=tiff -d pixelType=F32 -d interpolation=RSP_BilinearInterpolation -d f=image
```

```bash
mjk terrain import survey.tif terrain/boulder-foothills.terrain
```

The import reads a GeoTIFF of heights in meters. It refuses one that

- is compressed,
- is on a map in degrees or feet, on which a step north and a step east are not the same,
- has other steps to the north than to the east, or
- has a height missing.

## The format

A header of 40 bytes, and then one 16-bit whole number for each height, in rows from the south, each from
west to east. Every number is little-endian.

| Bytes | Type | Meaning |
|---|---|---|
| 0–7 | text | `MJKTERR1`; the last digit is the format's version |
| 8–11 | `u32` | Heights from south to north |
| 12–15 | `u32` | Heights from west to east |
| 16–23 | `f64` | From one height to the next, m |
| 24–31 | `f64` | The lowest height $`h_0`$, m above sea level |
| 32–39 | `f64` | How much one step $`s`$ is, m |

The number $`n`$ stands for the height $`h_0 + n\,s`$. A step is 1 cm, or more if the highest would
otherwise be over 65,535 steps up.

## What a flight does with it

- **Heights count from the ground at the scenario's origin.** `z = 0` is there, not at the sea.
- **The air is still that at sea level.** The origin's height above the sea changes nothing about the air
  yet.
- **A run log has the file's name and fingerprint,** not its heights. A replay reads the file again and
  refuses one with another fingerprint.
- **There is nothing beyond the edge.** An aircraft that leaves the grid finds no ground under it.

## Checks

| Check | Limit | Found |
|---|---|---|
| Heights in the shipped file against the survey, by a separate program | half a step, 7.8 mm | 7.7 mm |
| A field of a million cells against the same ground as a small field: how it pushes a ball | same to the last bit | same |
| A flight over a terrain file, replayed | same to the last bit | same |

`crates/mjk-sim/tests/terrain_file.rs`, `crates/mjk-contact/tests/terrain.rs` and
`crates/mjk-cli/tests/terrain.rs` hold these and the refusals.
