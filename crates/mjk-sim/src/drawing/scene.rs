//! What stands around a flight, and what it carries, for whoever draws it
//! ([#83](https://github.com/MatthewK84/MJKPhysics/issues/83)). What is drawn is what is touched: every
//! size and place is that of a shape of the contact solver.

use mjk_contact::{HeightField, Shape};
use mjk_math::{Part, Rotation, Vec3, World};

use crate::config::{Airframe, Obstacle, ObstacleKind, Wind};
use crate::flyable::Flyable;
use mjk_env::wind::{Gust, GustShape};

/// Which part of an obstacle a solid is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolidKind {
    /// A box.
    Building,
    /// An upright bar with round ends.
    Pole,
    /// The same, under a crown.
    Trunk,
    /// A ball.
    Crown,
    /// A thin upright box.
    Net,
}

impl SolidKind {
    /// Its name for a front end.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Building => "building",
            Self::Pole => "pole",
            Self::Trunk => "trunk",
            Self::Crown => "crown",
            Self::Net => "net",
        }
    }
}

/// A solid that stands still.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DrawnSolid {
    /// What it is.
    pub kind: SolidKind,
    /// Its center, world axes, m.
    pub center_m: Vec3<World>,
    /// How far it reaches along its own axes, from side to side, m.
    pub size_m: [f64; 3],
    /// Its own axes.
    pub q_wp: Rotation<World, Part>,
}

/// Uneven ground: the heights that things come to rest on.
#[derive(Clone, Debug, PartialEq)]
pub struct TerrainDrawing {
    /// The southwest corner: north and east of the world's origin, m.
    pub southwest_m: [f64; 2],
    /// The distance between two heights, m.
    pub spacing_m: f64,
    /// Heights to the north and to the east.
    pub points: [usize; 2],
    /// The heights, m above the world's origin, in rows from the south, each from west to east. Each
    /// cell between them is two triangles that meet along its diagonal toward the northeast.
    pub heights_m: Vec<f64>,
}

impl From<&HeightField> for TerrainDrawing {
    fn from(field: &HeightField) -> Self {
        Self {
            southwest_m: field.southwest_m(),
            spacing_m: field.spacing_m(),
            points: field.points(),
            heights_m: field.heights_m().collect(),
        }
    }
}

/// What a flight's surroundings look like.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SceneDrawing {
    /// The obstacles' solids.
    pub solids: Vec<DrawnSolid>,
    /// The sides of the box on the rope, m; none for a point or without a load.
    pub load_m: Option<[f64; 3]>,
    /// The rope's length, m, if there is one.
    pub rope_m: Option<f64>,
    /// The sides of the battery that can come off, m.
    pub battery_m: Option<[f64; 3]>,
    /// How much the ground rises for each meter north, and for each meter east, m; 0 if it is uneven.
    pub rise: [f64; 2],
    /// The heights of uneven ground.
    pub terrain: Option<TerrainDrawing>,
    /// The wind, if there is any.
    pub wind: Option<WindDrawing>,
}

/// The height of the wind that moves plants, m: where the wind over a field is measured.
const LOW_M: f64 = 2.0;

/// The wind over the ground.
#[derive(Clone, Debug, PartialEq)]
pub struct WindDrawing {
    /// The steady wind 2 m above the ground, m/s.
    pub low_m_s: Vec3<World>,
    /// The gusts, in the order of the telemetry's `gust_crossed`.
    pub gusts: Vec<DrawnGust>,
}

/// A gust that passes, [Eqs. (WIND-18) and (WIND-19)](mjk_env::wind::Gust).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DrawnGust {
    /// When the aircraft meets it, s.
    pub start_s: f64,
    /// Its velocity at its peak, m/s.
    pub peak_m_s: Vec3<World>,
    /// The air from its start to its peak, m.
    pub length_m: f64,
    /// True if it falls again after its peak.
    pub falls: bool,
}

impl From<&Gust> for DrawnGust {
    fn from(gust: &Gust) -> Self {
        Self {
            start_s: gust.start_s(),
            peak_m_s: gust.peak_m_s(),
            length_m: gust.length_m(),
            falls: gust.shape() == GustShape::Pulse,
        }
    }
}

impl From<&Wind> for WindDrawing {
    fn from(wind: &Wind) -> Self {
        Self {
            low_m_s: wind.steady.velocity_m_s(LOW_M),
            gusts: wind.gusts.iter().map(DrawnGust::from).collect(),
        }
    }
}

/// How far `shape` reaches along its own axes, from side to side, m. Every shape here is the same on
/// both sides of its center.
fn size_m(shape: &Shape) -> [f64; 3] {
    let round_m = match shape {
        Shape::Round(round) => round.radius_m(),
        Shape::Hull(_) | Shape::HalfSpace => 0.0,
    };
    let reach = |x: f64, y: f64, z: f64| {
        let axis = Vec3::<Part>::new(x, y, z);
        2.0 * (shape.core_support_m(axis).dot(axis) + round_m)
    };
    [
        reach(1.0, 0.0, 0.0),
        reach(0.0, 1.0, 0.0),
        reach(0.0, 0.0, 1.0),
    ]
}

/// What the parts of an obstacle of `kind` are, from its foot up.
const fn kinds(kind: ObstacleKind) -> [SolidKind; 2] {
    match kind {
        ObstacleKind::Building => [SolidKind::Building; 2],
        ObstacleKind::Pole => [SolidKind::Pole; 2],
        ObstacleKind::Tree => [SolidKind::Trunk, SolidKind::Crown],
        ObstacleKind::Net => [SolidKind::Net; 2],
    }
}

fn solids(obstacle: &Obstacle) -> impl Iterator<Item = DrawnSolid> {
    let parts = obstacle.parts.iter().zip(kinds(obstacle.kind));
    parts.map(|(part, kind)| DrawnSolid {
        kind,
        center_m: part.position_m,
        size_m: size_m(&part.shape),
        q_wp: part.q_wp,
    })
}

impl SceneDrawing {
    /// What is around `airframe` when it flies `flyable`.
    #[must_use]
    pub fn new(flyable: &Flyable, airframe: &Airframe) -> Self {
        let (obstacles, ground, payload, wind) = match flyable {
            Flyable::Scenario(own) => {
                let payload = own.payload.as_ref();
                (&own.obstacles, &own.ground, payload, &own.wind)
            }
            Flyable::Route(own) => (&own.obstacles, &own.ground, None, &own.wind),
        };
        let crash = airframe.crash.as_ref();
        let terrain = ground.as_ref().and_then(|own| own.terrain.as_ref());
        let battery = crash.and_then(|own| own.battery.as_ref());
        Self {
            solids: obstacles.iter().flat_map(solids).collect(),
            load_m: payload.and_then(|own| own.shape.as_ref()).map(size_m),
            rope_m: payload.map(|own| own.rope_m),
            battery_m: battery.map(|own| size_m(&own.shape)),
            rise: ground.as_ref().map_or([0.0; 2], |own| own.rise),
            terrain: terrain.map(TerrainDrawing::from),
            wind: wind.as_ref().map(WindDrawing::from),
        }
    }
}
