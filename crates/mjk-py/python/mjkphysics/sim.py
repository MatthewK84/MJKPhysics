"""A scenario in flight."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Final, Literal, Self

import numpy as np

from mjkphysics import _engine

if TYPE_CHECKING:
    from os import PathLike

    from numpy.typing import NDArray

type Mode = Literal["acro", "angle", "altitude", "position"]
"""What a pilot's sticks ask for."""

STATE_FIELDS: Final[tuple[str, ...]] = tuple(name for name, _ in _engine.snapshot_fields())
"""The names of the numbers in `Sim.state`, in order."""

STATE_UNITS: Final[tuple[str, ...]] = tuple(unit for _, unit in _engine.snapshot_fields())
"""The units of the numbers in `Sim.state`."""

TELEMETRY_FIELDS: Final[tuple[str, ...]] = tuple(name for name, _ in _engine.telemetry_fields())
"""The names of the numbers in `Sim.telemetry`, in order."""

TELEMETRY_UNITS: Final[tuple[str, ...]] = tuple(unit for _, unit in _engine.telemetry_fields())
"""The units of the numbers in `Sim.telemetry`."""

TICKS_PER_S: Final = 1000
"""Physics steps in a second."""


@dataclass(frozen=True, slots=True)
class Files:
    """What a flight is flown from."""

    scenario_file: str
    """What errors and run logs call the scenario."""
    scenario: str
    """The text of the scenario or route file."""
    airframe: str
    """The text of the airframe file."""
    terrain: bytes | None = None
    """The contents of the terrain file, if the scenario names one."""

    @classmethod
    def read(cls, path: str | PathLike[str]) -> Self:
        """The scenario or route file at `path` and the files that it names, relative to itself.

        Raises `ConfigError` for a malformed scenario and `OSError` for a file that cannot be read.
        """
        own = Path(path)
        scenario = own.read_text(encoding="utf-8")
        airframe = own.parent / _engine.airframe_file(str(own), scenario)
        terrain = _engine.terrain_file(scenario)
        return cls(
            scenario_file=str(own),
            scenario=scenario,
            airframe=airframe.read_text(encoding="utf-8"),
            terrain=None if terrain is None else (own.parent / terrain).read_bytes(),
        )


class Sim:
    """A scenario or a route in flight, stepped by a millisecond at a time.

    A flight with the same files and seed, stepped in any portions, ends in the same state to the
    last bit, here and with `mjk run`.
    """

    def __init__(self, files: Files | str | PathLike[str], *, seed: int | None = None) -> None:
        """Starts the flight. `seed` replaces the scenario's own.

        Raises `ConfigError` if a file is malformed and `SimulationError` if the aircraft cannot
        fly.
        """
        self._files = files if isinstance(files, Files) else Files.read(files)
        self._engine = self._start(seed)
        self._tick = 0

    def _start(self, seed: int | None) -> _engine.Engine:
        files = self._files
        return _engine.Engine(
            files.scenario_file, files.scenario, files.airframe, files.terrain, seed
        )

    def reset(self, *, seed: int | None = None) -> None:
        """Starts again, with `seed` or with the one it has."""
        self._engine = self._start(self.seed if seed is None else seed)
        self._tick = 0

    def step(self, ticks: int = 1) -> int:
        """Advances by `ticks` milliseconds, or by as many as are left, and says how many it flew.

        Raises `NumericalError` if the state stops being finite.
        """
        flown = self._engine.step(ticks)
        self._tick += flown
        return flown

    def command(
        self,
        mode: Mode,
        *,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
        throttle: float = 0.0,
    ) -> None:
        """Takes over from the scenario's mission. The sticks stand until the next call.

        Each stick goes from -1 to 1: right is positive, back for `pitch` and up for `throttle`.
        In the mode `"acro"` the first three are body rates, rad/s. The engine looks at the sticks
        every 20 ticks. Raises `ConfigError` for a value out of range, and `SimulationError` for a
        route.
        """
        self._engine.command(mode, roll, pitch, yaw, throttle)

    def state(self) -> NDArray[np.float64]:
        """The state now, a number for each of `STATE_FIELDS`, in a read-only array."""
        return np.frombuffer(self._engine.snapshot(), dtype=np.float64)

    def telemetry(self) -> NDArray[np.float64]:
        """What the instruments show now, a number for each of `TELEMETRY_FIELDS`, as `state`.

        A quantity that the flight does not have is NaN.
        """
        return np.frombuffer(self._engine.telemetry(), dtype=np.float64)

    def run_log(self) -> str:
        """The flight so far as a run log in JSON, for `mjk replay` and `mjk export`."""
        return self._engine.run_log()

    @property
    def name(self) -> str:
        """The scenario's name."""
        return self._engine.name

    @property
    def seed(self) -> int:
        """The master seed it flies with."""
        return self._engine.seed

    @property
    def tick(self) -> int:
        """The ticks flown so far."""
        return self._tick

    @property
    def ticks(self) -> int:
        """The ticks from the scenario's start to its end."""
        return self._engine.length

    @property
    def time_s(self) -> float:
        """The time since the start, s."""
        return self._tick / TICKS_PER_S

    @property
    def finished(self) -> bool:
        """True at the scenario's end, or where a piloted flight came down."""
        return self._engine.finished()

    @property
    def touchdown_speed_m_s(self) -> float | None:
        """How fast a piloted flight was when it came down to height 0; none before that."""
        return self._engine.touchdown_speed()

    @property
    def state_hash(self) -> str:
        """The fingerprint of the state now, as `mjk run` prints it."""
        return self._engine.state_hash()
