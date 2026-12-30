"""Fly MJKPhysics scenarios from Python.

A `Sim` flies a scenario as `mjk run` does, with the same numbers to the last bit.
`mjkphysics.env` has an environment for Gymnasium.
"""

from mjkphysics._engine import ConfigError, ConvergenceError, NumericalError, SimulationError
from mjkphysics.sim import (
    STATE_FIELDS,
    STATE_UNITS,
    TELEMETRY_FIELDS,
    TELEMETRY_UNITS,
    Files,
    Mode,
    Sim,
)

__all__ = [
    "STATE_FIELDS",
    "STATE_UNITS",
    "TELEMETRY_FIELDS",
    "TELEMETRY_UNITS",
    "ConfigError",
    "ConvergenceError",
    "Files",
    "Mode",
    "NumericalError",
    "Sim",
    "SimulationError",
]
