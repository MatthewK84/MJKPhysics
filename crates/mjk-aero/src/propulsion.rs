//! Propulsion: the brushless motor, its ESC, and the loads it turns
//! ([#19](https://github.com/MatthewK84/MJKPhysics/issues/19)), and the battery that drives them
//! ([#20](https://github.com/MatthewK84/MJKPhysics/issues/20)). The book's *Motor and ESC* and
//! *Battery* pages give the equations, MOT-1 to MOT-13 and BAT-1 to BAT-9, and the validation.

mod battery;
mod esc;
mod motor;
mod power;
mod steady;
mod system;

pub use battery::{
    BatteryError, BatteryState, Cell, ConstantCurrent, MAX_OCV_POINTS, OcvTable, Pack, RcPair,
};

pub use esc::{Esc, EscError, EscState};
pub use motor::{
    Braking, DcMotor, Drive, DriveInput, LagMotor, MAX_SPEED_MAP_POINTS, MotorError, MotorModel,
    OperatingPoint, SpeedMap, SpeedMapError,
};
pub use power::{Bus, BusRotor, CutoffEvent, PowerState, PowerSystem};
pub use steady::SteadyMotor;
pub use system::{ConstantLoad, LoadTorque, MotorSpeed, MotorSystem, PropellerLoad};
