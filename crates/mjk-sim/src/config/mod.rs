//! Configuration documents: TOML text in, validated data out.
//!
//! Engine crates do no I/O, so loaders take the document's text and a name to use in error
//! messages, usually its file path. Front ends read the file. Every document starts with a
//! header:
//!
//! ```toml
//! schema_version = 2
//! kind = "airframe"
//! ```
//!
//! Unknown fields are rejected, and every error is an [`EngineError::Config`] naming the exact
//! field, for example `mass.inertia.value[1][0]`. In an airframe, every number is a parameter
//! table with a unit and a source ([`Parameter`]); loading converts it to SI. The format is
//! described in the book's *Configuration files* page.
//!
//! [`EngineError::Config`]: mjk_core::EngineError::Config

mod airframe;
mod body;
mod collision;
mod crash;
mod dispersion;
mod document;
mod drive;
mod fault;
mod fixed_wing;
mod fuselage;
mod ground;
mod home;
mod inflow;
mod launch;
mod mass;
mod numbers;
mod obstacle;
mod page;
mod parameter;
mod payload;
mod plausibility;
mod propulsion;
mod reader;
mod rotor_model;
mod rotors;
mod route;
mod scenario;
mod sensor_fault;
mod sensors;
mod sources;
mod terrain;
pub mod units;
mod visual;
mod wind;

pub use airframe::{Airframe, AirframeConfig, LoadedAirframe, load_airframe};
pub use body::{BodyDrag, CASCADED_PID, Controller, ControllerConfig, DragConfig, GEOMETRIC_SE3};
pub use collision::{
    Collision, CollisionConfig, CollisionKind, CollisionPart, CollisionPartConfig,
};
pub(crate) use crash::disks;
pub use crash::{
    Crash, CrashConfig, LooseBattery, LooseBatteryConfig, LoosePropellers, LoosePropellersConfig,
};
pub use dispersion::{DispersionsConfig, Spread};
pub use document::{DocumentKind, OLDEST_SCHEMA_VERSION, field_at};
pub(crate) use document::{is_kind, parse_document};
pub(crate) use drive::turned_inertia;
pub use drive::{DriveError, DriveTrain, battery_model, drive_train, steady_drive, turns_inertia};
pub use fault::{
    CellFailureConfig, EscDesyncConfig, Fault, MotorFailureConfig, PropellerDamageConfig,
};
pub use fixed_wing::{
    AerodynamicsConfig, ControlSurface, ControlSurfaceConfig, DragTermsConfig, FixedWing,
    FixedWingConfig, LateralConfig, LongitudinalConfig, Panel, PanelConfig, ReferenceConfig, Servo,
    ServoConfig, Side, StallConfig, Wing, WingConfig,
};
pub use fuselage::{
    CrossSection, CrossSectionConfig, Fuselage, FuselageConfig, MAX_CROSS_SECTIONS,
};
pub use ground::{Ground, GroundConfig, TerrainConfig};
pub use home::HomeConfig;
pub use inflow::{InflowKind, RotorChoice, blade_spread, inflow_profile};
pub use launch::{Launch, LaunchConfig, PushConfig};
pub use mass::{ComponentConfig, MassConfig, ShapeKind};
pub use numbers::Numbers;
pub use obstacle::{
    MAX_OBSTACLES, NET_THICKNESS_M, Obstacle, ObstacleConfig, ObstacleKind, ObstaclePart,
};
pub use page::airframe_page;
pub use parameter::{
    ConfigWarning, Format, MISSING_UNIT, Parameter, ParameterRecord, Resolver, Value, plain,
    significant,
};
pub use payload::{Payload, PayloadConfig};
pub use plausibility::{COPLANAR_M, check_rotors, thrust_to_weight};
pub use propulsion::{
    Battery, BatteryConfig, Braking, Esc, EscConfig, Motor, MotorConfig, OcvPointConfig, Supply,
    SupplyConfig,
};
pub use rotor_model::{
    AdvancePointConfig, BLADE_ANNULI, BladeConfig, BladeGeometry, CoefficientsConfig, FlapConfig,
    GENERATED_MAX_ADVANCE_RATIO, GENERATED_TABLE_POINTS, ModelData, PolynomialsConfig,
    RotorModelError, StationConfig, bladed_propeller, hover_calibration, hover_thrust_n,
    rotor_model, sea_level,
};
pub use rotors::{Propeller, PropellerConfig, Rotor, RotorConfig, Spin};
pub use route::{
    ROUTE_LIMITS, RouteAssertionConfig, RouteConfig, RouteScenario, RouteStepConfig, load_route,
    load_route_over,
};
pub use scenario::{
    Action, Assertion, AssertionConfig, Check, Event, EventConfig, MAX_DURATION_S, Scenario,
    ScenarioConfig, StepConfig, load_scenario, load_scenario_over, tick_at_or_after,
};
pub use sensor_fault::{Failing, FaultMode, SENSORS, Sensor, SensorFault, SensorFaultConfig};
pub use sensors::{Sensors, SensorsConfig};
pub use sources::Source;
pub use terrain::{Elevations, fingerprint, terrain_file};
pub use visual::{Cuboid, FrameMaterial, LandingGear, Visual, VisualConfig};
pub use wind::{
    GustConfig, GustTable, ProfileConfig, REPORTED_M, TurbulenceConfig, Wind, WindConfig,
    rotor_span_m,
};
