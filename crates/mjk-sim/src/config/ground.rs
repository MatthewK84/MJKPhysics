//! The `[ground]` table of a scenario or route
//! ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)): ground that the vehicle can touch,
//! level at height 0 or a slope through the world's origin.

use mjk_contact::{HeightField, Material, TerrainError};
use mjk_core::{EngineError, FieldPath};
use mjk_math::{EulerAngles, Frame, Rotation, Vec3, World};
use serde::Deserialize;

use super::terrain::Elevations;

/// The largest coefficient of friction a file may give.
const MAX_FRICTION: f64 = 5.0;

/// The steepest slope a file may give, degrees.
const MAX_SLOPE_DEG: f64 = 60.0;

/// A `[ground]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroundConfig {
    /// The coefficient of friction.
    pub friction: f64,
    /// The share of the speed at which it is hit that it gives back; 0 if absent.
    #[serde(default)]
    pub restitution: f64,
    /// How steep it is, degrees; level if absent.
    #[serde(default)]
    pub slope_deg: f64,
    /// The heading that leads straight up it, degrees clockwise from north; north if absent.
    #[serde(default)]
    pub uphill_deg: f64,
    /// True if the vehicle starts standing on it with its motors stopped.
    #[serde(default)]
    pub standing: bool,
    /// Its heights, if it is uneven; it is flat if absent.
    pub terrain: Option<TerrainConfig>,
}

/// Uneven ground as written: heights on a square grid, in a terrain file with `file` and `origin_m`, or
/// here with the other three.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TerrainConfig {
    /// The terrain file, relative to the file that names it.
    pub file: Option<String>,
    /// The place in the terrain file where the world's origin is: north and east of its southwest
    /// corner, m. The origin is on the ground.
    pub origin_m: Option<[f64; 2]>,
    /// The southwest corner of the heights here: north, east, m.
    pub southwest_m: Option<[f64; 2]>,
    /// The distance between two heights here, to the north and to the east, m.
    pub spacing_m: Option<f64>,
    /// The heights, m: rows from the south, each from west to east.
    pub heights_m: Option<Vec<Vec<f64>>>,
}

/// A scenario's ground, checked.
#[derive(Clone, Debug, PartialEq)]
pub struct Ground {
    /// What it is made of.
    pub material: Material,
    /// How much it rises for each meter north, and for each meter east, m.
    pub rise: [f64; 2],
    /// True if the vehicle starts standing on it.
    pub standing: bool,
    /// Its heights, if it is uneven; there is nothing beyond them.
    pub terrain: Option<HeightField>,
}

impl Ground {
    /// Its height at a point of the map, m; minus infinity beyond uneven ground.
    #[must_use]
    pub fn height_m(&self, place_m: Vec3<World>) -> f64 {
        if let Some(field) = &self.terrain {
            let found = field.height_m(place_m.x, place_m.y);
            return found.unwrap_or(f64::NEG_INFINITY);
        }
        let [north, east] = self.rise;
        north * place_m.x + east * place_m.y
    }

    /// The attitude of what stands on it heading north: its z axis into the ground.
    #[must_use]
    pub fn attitude<F: Frame>(&self) -> Rotation<World, F> {
        let [north, east] = self.rise;
        let steepness = (1.0 + north * north + east * east).sqrt();
        Rotation::from_euler(EulerAngles {
            yaw_rad: 0.0,
            pitch_rad: libm::atan(north),
            roll_rad: -libm::asin(east / steepness),
        })
    }
}

impl GroundConfig {
    /// The ground, checked.
    ///
    /// # Errors
    ///
    /// An [`EngineError::Config`] naming the field that cannot be used.
    pub(super) fn resolve(
        &self,
        document: &str,
        terrain: Option<&Elevations>,
    ) -> Result<Ground, EngineError> {
        let fields = [
            ("friction", self.friction, MAX_FRICTION),
            ("restitution", self.restitution, 1.0),
            ("slope_deg", self.slope_deg, MAX_SLOPE_DEG),
        ];
        for (name, value, most) in fields {
            if !(0.0..=most).contains(&value) {
                let path = FieldPath::root().key("ground").key(name);
                let reason = format!("must be from 0 to {most}; found {value}");
                return Err(EngineError::config(document, path, reason));
            }
        }
        if !self.uphill_deg.is_finite() {
            let path = FieldPath::root().key("ground").key("uphill_deg");
            return Err(EngineError::config(document, path, "must be finite"));
        }
        let rise = libm::tan(self.slope_deg.to_radians());
        let uphill_rad = self.uphill_deg.to_radians();
        Ok(Ground {
            material: Material {
                friction: self.friction,
                restitution: self.restitution,
                spring: None,
            },
            rise: [rise * libm::cos(uphill_rad), rise * libm::sin(uphill_rad)],
            standing: self.standing,
            terrain: self.terrain(document, terrain)?,
        })
    }

    /// Its heights, checked.
    fn terrain(
        &self,
        document: &str,
        read: Option<&Elevations>,
    ) -> Result<Option<HeightField>, EngineError> {
        let Some(own) = &self.terrain else {
            return Ok(None);
        };
        let path = FieldPath::root().key("ground");
        let clash = [
            ("standing", self.standing),
            ("slope_deg", self.slope_deg > 0.0),
        ];
        if let Some((name, _)) = clash.into_iter().find(|(_, given)| *given) {
            let reason = "uneven ground has none: it is for flat ground";
            return Err(EngineError::config(document, path.key(name), reason));
        }
        let path = path.key("terrain");
        let field = match &own.file {
            Some(file) => own.in_file(document, &path, (file, read)),
            None => own.written(document, &path),
        };
        field.map(Some)
    }
}

/// The value of a field of the table at `path`, which has to be there.
fn given<'a, T>(
    (document, path): (&str, &FieldPath),
    name: &'static str,
    value: Option<&'a T>,
) -> Result<&'a T, EngineError> {
    let reason = "is missing: uneven ground needs `file` and `origin_m`, or `southwest_m`, `spacing_m` \
                  and `heights_m`";
    value.ok_or_else(|| EngineError::config(document, path.key(name), reason))
}

impl TerrainConfig {
    /// The heights in `file`, which a front end has `read`, around the world's origin.
    fn in_file(
        &self,
        document: &str,
        path: &FieldPath,
        (file, read): (&str, Option<&Elevations>),
    ) -> Result<HeightField, EngineError> {
        let others = [
            ("southwest_m", self.southwest_m.is_some()),
            ("spacing_m", self.spacing_m.is_some()),
            ("heights_m", self.heights_m.is_some()),
        ];
        if let Some((name, _)) = others.into_iter().find(|(_, is_given)| *is_given) {
            let reason = "is in the terrain file, so it must not be here too";
            return Err(EngineError::config(document, path.key(name), reason));
        }
        let origin_m = *given((document, path), "origin_m", self.origin_m.as_ref())?;
        let Some(own) = read else {
            let reason = format!("the heights in {file} were not given to the engine");
            return Err(EngineError::config(document, path.key("file"), reason));
        };
        own.around(origin_m).ok_or_else(|| {
            let [north_m, east_m] = own.points().map(|count| {
                own.spacing_m() * f64::from(u32::try_from(count).unwrap_or(1).saturating_sub(1))
            });
            let reason = format!("must be on the terrain, which is {north_m} m by {east_m} m");
            EngineError::config(document, path.key("origin_m"), reason)
        })
    }

    /// The heights written here, checked.
    fn written(&self, document: &str, path: &FieldPath) -> Result<HeightField, EngineError> {
        if self.origin_m.is_some() {
            let reason = "is a place in a terrain file, so it needs `file`";
            return Err(EngineError::config(document, path.key("origin_m"), reason));
        }
        let table = (document, path);
        let [south_m, west_m] = *given(table, "southwest_m", self.southwest_m.as_ref())?;
        let spacing_m = *given(table, "spacing_m", self.spacing_m.as_ref())?;
        let rows = given(table, "heights_m", self.heights_m.as_ref())?;
        let east = rows.first().map_or(0, Vec::len);
        if let Some(row) = rows.iter().position(|row| row.len() != east) {
            let at = path.key("heights_m").index(row);
            let reason = format!("every row needs as many heights as the first, {east}");
            return Err(EngineError::config(document, at, reason));
        }
        let origin_m = Vec3::new(south_m, west_m, 0.0);
        let heights: Vec<f64> = rows.iter().flatten().copied().collect();
        let field = HeightField::new(origin_m, spacing_m, [rows.len(), east], &heights);
        field.map_err(|error| {
            let name = if matches!(error, TerrainError::Spacing(_)) {
                "spacing_m"
            } else {
                "heights_m"
            };
            EngineError::config(document, path.key(name), error.to_string())
        })
    }
}

/// A flight over uneven ground has to start above it.
pub(super) fn check_above(
    document: &str,
    ground: Option<&Ground>,
    start_m: Vec3<World>,
) -> Result<(), EngineError> {
    let Some(own) = ground.filter(|own| own.terrain.is_some()) else {
        return Ok(());
    };
    let height_m = own.height_m(start_m);
    if height_m.is_finite() && -start_m.z > height_m {
        return Ok(());
    }
    let path = FieldPath::root().key("start_m");
    let reason = format!("must be above the uneven ground, whose height here is {height_m:.3} m");
    Err(EngineError::config(document, path, reason))
}
