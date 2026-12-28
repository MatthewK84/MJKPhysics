//! `mjk terrain import` (#62), and `mjk run` and `mjk replay` over what it writes.

use std::path::{Path, PathBuf};
use std::process::{self, Command, Output};
use std::{env, fs, io};

fn mjk(args: &[&str]) -> io::Result<Output> {
    Command::new(env!("CARGO_BIN_EXE_mjk")).args(args).output()
}

/// An empty scratch directory for one test.
fn scratch(test: &str) -> io::Result<PathBuf> {
    let dir = env::temp_dir().join(format!("mjk-terrain-{}-{test}", process::id()));
    if dir.exists() {
        fs::remove_dir_all(&dir)?;
    }
    fs::create_dir_all(&dir)?;
    Ok(dir)
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

/// What a survey says of itself.
#[derive(Clone, Copy)]
struct Survey {
    /// Heights from west to east, and from north to south.
    size: [u32; 2],
    /// Their distances, m.
    scale: [f64; 2],
    /// The kind of its coordinates: 1 for a projected map.
    model: u16,
    /// The unit of those: 9001 for meters.
    unit: u16,
}

const SURVEY: Survey = Survey {
    size: [3, 2],
    scale: [10.0, 10.0],
    model: 1,
    unit: 9001,
};

/// The bytes of a `GeoTIFF` of 32-bit heights in rows from the north. Its header is 8 bytes; then come
/// the directory, the numbers too long for it, and the heights.
fn geotiff(survey: Survey, heights: &[f32]) -> Vec<u8> {
    let keys: [u16; 12] = [
        1,
        1,
        0,
        2,
        1024,
        0,
        1,
        survey.model,
        3076,
        0,
        1,
        survey.unit,
    ];
    let [width, height] = survey.size;
    let entries: u32 = 12;
    let scale_at = 8 + 2 + 12 * entries + 4;
    let keys_at = scale_at + 24;
    let heights_at = keys_at + 24;
    let bytes_long = 4 * width * height;
    // Each entry: the tag, the type of its values (3 for 16 bits, 4 for 32, 12 for 64 and a fraction),
    // how many there are, and the value or where it is.
    let directory: [(u16, u16, u32, u32); 12] = [
        (256, 4, 1, width),
        (257, 4, 1, height),
        (258, 3, 1, 32),
        (259, 3, 1, 1),
        (262, 3, 1, 1),
        (273, 4, 1, heights_at),
        (277, 3, 1, 1),
        (278, 4, 1, height),
        (279, 4, 1, bytes_long),
        (339, 3, 1, 3),
        (33550, 12, 3, scale_at),
        (34735, 3, 12, keys_at),
    ];
    let mut bytes = b"II\x2a\x00\x08\x00\x00\x00\x0c\x00".to_vec();
    for (tag, kind, count, value) in directory {
        bytes.extend(tag.to_le_bytes());
        bytes.extend(kind.to_le_bytes());
        bytes.extend(count.to_le_bytes());
        bytes.extend(value.to_le_bytes());
    }
    bytes.extend([0; 4]);
    let [east, north] = survey.scale;
    bytes.extend([east, north, 0.0].into_iter().flat_map(f64::to_le_bytes));
    bytes.extend(keys.into_iter().flat_map(u16::to_le_bytes));
    bytes.extend(heights.iter().flat_map(|own| own.to_le_bytes()));
    bytes
}

/// Imports `survey` and gives the exit code and what was printed, with the paths left out.
fn import(dir: &Path, survey: &[u8]) -> io::Result<(Option<i32>, String)> {
    let (from, to) = (dir.join("survey.tif"), dir.join("hill.terrain"));
    fs::write(&from, survey)?;
    let run = mjk(&[
        "terrain",
        "import",
        &from.to_string_lossy(),
        &to.to_string_lossy(),
    ])?;
    let printed = text(&run.stdout) + &text(&run.stderr);
    let place = format!("{}/", dir.display());
    Ok((run.status.code(), printed.replace(&place, "")))
}

/// The first row of a survey is its north edge, and of a terrain file its south edge.
#[test]
fn a_survey_becomes_a_terrain_file() -> io::Result<()> {
    let dir = scratch("import")?;
    let survey = geotiff(SURVEY, &[7.0, 8.0, 9.0, 5.0, 5.5, 6.0]);
    let (code, printed) = import(&dir, &survey)?;
    assert_eq!(code, Some(0), "{printed}");
    let wanted = "hill.terrain: 2 by 3 heights 10 m apart, from 5.0 m to 9.0 m, fingerprint ";
    assert!(printed.starts_with(wanted), "{printed}");
    let bytes = fs::read(dir.join("hill.terrain"))?;
    let steps: Vec<u16> = bytes
        .get(40..)
        .unwrap_or_default()
        .chunks(2)
        .map(|own| {
            own.iter()
                .rev()
                .fold(0, |sum, byte| sum * 256 + u16::from(*byte))
        })
        .collect();
    assert_eq!(steps, [0, 50, 100, 200, 300, 400]);
    fs::remove_dir_all(&dir)
}

/// Surveys that cannot be used, and why.
fn unusable() -> [(Vec<u8>, &'static str); 6] {
    let level = [5.0; 6];
    let mut gap = level;
    if let Some(own) = gap.get_mut(4) {
        *own = -999_999.0;
    }
    [
        (b"a picture".to_vec(), "TIFF signature not found"),
        (
            geotiff(Survey { model: 2, ..SURVEY }, &level),
            "it is not projected in meters: ask for a UTM zone",
        ),
        (
            geotiff(
                Survey {
                    unit: 9002,
                    ..SURVEY
                },
                &level,
            ),
            "it is projected in another unit than meters",
        ),
        (
            geotiff(
                Survey {
                    scale: [10.0, 12.0],
                    ..SURVEY
                },
                &level,
            ),
            "its heights are 10 m apart one way and 12 m the other",
        ),
        (
            geotiff(SURVEY, &gap),
            "there is no height in row 2, column 2",
        ),
        (
            geotiff(
                Survey {
                    size: [6, 1],
                    ..SURVEY
                },
                &level,
            ),
            "a grid needs 2 points or more each way",
        ),
    ]
}

#[test]
fn a_survey_that_cannot_be_used_is_refused() -> io::Result<()> {
    let dir = scratch("refused")?;
    for (survey, wanted) in unusable() {
        let (code, printed) = import(&dir, &survey)?;
        assert_eq!(code, Some(3), "{printed}");
        assert!(printed.starts_with("error: survey.tif: "), "{printed}");
        assert!(printed.contains(wanted), "{printed}");
        assert!(!dir.join("hill.terrain").exists());
    }
    fs::remove_dir_all(&dir)
}

#[test]
fn an_import_takes_a_survey_that_exists_and_a_file() -> io::Result<()> {
    let missing = mjk(&["terrain", "import", "no-such.tif", "out"])?;
    assert_eq!(missing.status.code(), Some(5));
    let usage = mjk(&["terrain", "import", "one.tif"])?;
    assert_eq!(usage.status.code(), Some(2));
    assert!(text(&usage.stderr).contains("takes a survey, then the file to write"));
    Ok(())
}

/// A scenario names its terrain relative to itself; the log names the file that was read, and a replay
/// reads it again.
#[test]
fn a_run_reads_the_terrain_its_scenario_names() -> io::Result<()> {
    let dir = scratch("run")?;
    let survey = geotiff(SURVEY, &[7.0, 7.0, 7.0, 5.0, 5.0, 5.0]);
    assert_eq!(import(&dir, &survey)?.0, Some(0));
    let airframe = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../airframes/holybro-x500-v2.toml"
    );
    let scenario = format!(
        "schema_version = 1\nkind = \"scenario\"\nname = \"hill\"\nairframe = \"{airframe}\"\n\
         rotor_model = \"coefficients\"\nduration_s = 1.0\nstart_m = [0.0, 0.0, -2.0]\n\
         cruise_m_s = 1.0\n[ground]\nfriction = 0.8\n[ground.terrain]\nfile = \"hill.terrain\"\n\
         origin_m = [5.0, 10.0]\n[[mission]]\nhold = {{ duration_s = 1.0 }}\n"
    );
    let (file, log) = (dir.join("hill.toml"), dir.join("run.json"));
    fs::write(&file, scenario)?;
    let [file, log] = [file, log].map(|own| own.to_string_lossy().into_owned());
    let run = mjk(&["run", &file, "--log", &log])?;
    assert!(run.status.success(), "{run:?}");
    let replay = mjk(&["replay", &log])?;
    assert!(replay.status.success(), "{replay:?}");
    assert!(
        mjk(&["trace", &file, &format!("{log}.trace")])?
            .status
            .success()
    );

    // Other ground, and then none.
    assert_eq!(import(&dir, &geotiff(SURVEY, &[5.0; 6]))?.0, Some(0));
    let other = mjk(&["replay", &log])?;
    assert_eq!(other.status.code(), Some(3));
    assert!(text(&other.stderr).contains("source.terrain.hash: the run was flown over"));
    fs::remove_file(dir.join("hill.terrain"))?;
    for args in [["replay", &log], ["run", &file]] {
        assert_eq!(mjk(&args)?.status.code(), Some(5), "{args:?}");
    }
    fs::remove_dir_all(&dir)
}
