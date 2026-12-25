//! The nondimensional coefficients of a fixed-wing aircraft
//! ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)).
//!
//! Angles and deflections are in radians. The rates are `p·b/2V`, `q·c/2V` and `r·b/2V`, with the
//! span `b` for roll and yaw and the mean aerodynamic chord `c` for pitch. A coefficient a source
//! does not give is zero.

/// What the coefficients are made nondimensional with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reference {
    /// Wing area `S`, m².
    pub area_m2: f64,
    /// Mean aerodynamic chord `c`, m.
    pub chord_m: f64,
    /// Span `b`, m.
    pub span_m: f64,
}

impl Reference {
    /// Span squared over area.
    #[must_use]
    pub fn aspect_ratio(&self) -> f64 {
        self.span_m * self.span_m / self.area_m2
    }
}

/// The axes in which the source defines lift, drag and side force.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ForceAxes {
    /// Drag and lift turned from body axes by the angle of attack alone, side force along the
    /// body's y axis.
    Stability,
    /// All three turned by the angle of attack and the sideslip.
    Wind,
}

impl ForceAxes {
    /// Both.
    pub const ALL: [Self; 2] = [Self::Stability, Self::Wind];

    /// As written in a file.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Stability => "stability",
            Self::Wind => "wind",
        }
    }

    /// The axes `name` names, if any.
    #[must_use]
    pub fn named(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|axes| axes.name() == name)
    }
}

/// The terms of a longitudinal coefficient: lift or pitching moment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Longitudinal {
    /// At zero angle of attack.
    pub zero: f64,
    /// Per angle of attack.
    pub alpha: f64,
    /// Per nondimensional pitch rate.
    pub pitch_rate: f64,
    /// Per elevator deflection.
    pub elevator: f64,
}

/// The terms of a lateral coefficient: side force, rolling moment or yawing moment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lateral {
    /// Without sideslip.
    pub zero: f64,
    /// Per sideslip.
    pub beta: f64,
    /// Per nondimensional roll rate.
    pub roll_rate: f64,
    /// Per nondimensional yaw rate.
    pub yaw_rate: f64,
    /// Per aileron deflection.
    pub aileron: f64,
    /// Per rudder deflection.
    pub rudder: f64,
}

/// The terms of the drag coefficient. Sources build it differently, so a file gives the terms its
/// source has.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DragTerms {
    /// Always there.
    pub zero: f64,
    /// Per angle of attack.
    pub alpha: f64,
    /// Per angle of attack squared.
    pub alpha_squared: f64,
    /// Per sideslip.
    pub beta: f64,
    /// Per sideslip squared.
    pub beta_squared: f64,
    /// Per nondimensional pitch rate.
    pub pitch_rate: f64,
    /// Per elevator deflection.
    pub elevator: f64,
    /// Per elevator deflection squared.
    pub elevator_squared: f64,
    /// Per lift coefficient.
    pub lift: f64,
    /// Per lift coefficient squared.
    pub lift_squared: f64,
    /// Per thrust coefficient of the propeller, `C_T = T/(ρn²D⁴)`.
    pub thrust: f64,
    /// Oswald's efficiency `e` of the drag `C_L²/(πeA)` induced by the lift of the linear model
    /// at this angle of attack alone, without its rate and elevator terms, `A` the aspect ratio;
    /// no such drag if `None`.
    pub oswald_efficiency: Option<f64>,
}

/// Where the linear lift model gives way to a flat plate's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stall {
    /// The angle of attack at the middle of the change, rad; the same on both sides of zero.
    pub angle_rad: f64,
    /// How sharp the change is, 1/rad.
    pub sharpness_per_rad: f64,
}

/// Every coefficient of a fixed-wing aircraft.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Coefficients {
    /// The axes of the forces.
    pub force_axes: ForceAxes,
    /// Lift.
    pub lift: Longitudinal,
    /// Drag.
    pub drag: DragTerms,
    /// Side force.
    pub side_force: Lateral,
    /// Rolling moment.
    pub roll: Lateral,
    /// Pitching moment.
    pub pitch: Longitudinal,
    /// Yawing moment.
    pub yaw: Lateral,
    /// The stall; the lift stays linear if `None`.
    pub stall: Option<Stall>,
}
