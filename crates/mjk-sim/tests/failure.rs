//! What kind of failure each error is, for front ends whose errors have names (#32, #78).

use mjk_core::{EngineError, FieldPath};
use mjk_sim::autopilot::OutputError;
use mjk_sim::failure::FailureKind;
use mjk_sim::scenario::FlyError;

#[test]
fn every_error_has_a_kind() {
    let config = || EngineError::config("x.toml", FieldPath::root(), "wrong");
    let numerical = EngineError::Numerical {
        sim_time_s: None,
        quantity: "speed",
        value: f64::NAN,
    };
    let convergence = EngineError::Convergence {
        solver: "trim",
        iterations: 9,
        residual: 1.0,
    };
    assert_eq!(FailureKind::from(&config()), FailureKind::Config);
    assert_eq!(FailureKind::from(&numerical), FailureKind::Numerical);
    assert_eq!(FailureKind::from(&convergence), FailureKind::Convergence);
    let of = |error: FlyError| FailureKind::from(&error);
    assert_eq!(of(FlyError::State(numerical)), FailureKind::Numerical);
    assert_eq!(of(FlyError::State(config())), FailureKind::Config);
    assert_eq!(of(FlyError::Unsensed), FailureKind::Config);
    assert_eq!(of(FlyError::Rotors { found: 6 }), FailureKind::Config);
    assert_eq!(of(FlyError::Unpiloted), FailureKind::Simulation);
    assert_eq!(of(FlyError::Piloted), FailureKind::Simulation);
    let output = OutputError::Motor {
        index: 2,
        value: 3.0,
    };
    assert_eq!(of(FlyError::Output(output)), FailureKind::Config);
}

#[test]
fn every_kind_has_a_name() {
    let kinds = [
        (FailureKind::Config, "ConfigError"),
        (FailureKind::Numerical, "NumericalError"),
        (FailureKind::Convergence, "ConvergenceError"),
        (FailureKind::Simulation, "SimulationError"),
    ];
    assert!(kinds.iter().all(|(kind, name)| kind.name() == *name));
}
