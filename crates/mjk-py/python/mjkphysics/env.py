"""An environment for Gymnasium: an agent flies a scenario's multirotor as its pilot.

Needs the extra `mjkphysics[gymnasium]`.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING, Any, Final

import gymnasium
import numpy as np
from numpy.typing import NDArray

from mjkphysics.sim import STATE_FIELDS, Files, Mode, Sim

if TYPE_CHECKING:
    from os import PathLike

type Vector = NDArray[np.float64]
type Reward = Callable[[Vector, Vector], float]
"""The reward for an observation and the action that led to it."""

OBSERVED: Final[tuple[str, ...]] = (
    "north",
    "east",
    "down",
    "velocity_north",
    "velocity_east",
    "velocity_down",
    "attitude_w",
    "attitude_x",
    "attitude_y",
    "attitude_z",
    "roll_rate",
    "pitch_rate",
    "yaw_rate",
)
"""The numbers in an observation. The first three are from where the flight started."""

STICK_TICKS: Final = 20
"""How often the engine looks at the sticks, in ticks."""

_PLACES: Final[tuple[int, ...]] = tuple(STATE_FIELDS.index(name) for name in OBSERVED)


def hover_reward(observation: Vector, _action: Vector) -> float:
    """Less the farther the vehicle is from where it started, in m."""
    return -float(np.linalg.norm(observation[:3]))


class FlightEnv(gymnasium.Env[Vector, Vector]):
    """A scenario flown by an agent.

    An action is the four sticks, each from -1 to 1: roll, pitch, yaw and throttle, as
    `Sim.command` takes them. In the mode `"acro"`, 1 is a body rate of `acro_rate_rad_s`. An
    observation has `OBSERVED`. An episode terminates when the vehicle comes down to height 0, and
    is truncated at the scenario's end.
    """

    def __init__(
        self,
        scenario: Files | str | PathLike[str],
        *,
        mode: Mode = "angle",
        ticks: int = STICK_TICKS,
        acro_rate_rad_s: float = 2.0 * np.pi,
        reward: Reward = hover_reward,
    ) -> None:
        """Flies `scenario` in steps of `ticks`, which must be a multiple of `STICK_TICKS`."""
        if ticks < STICK_TICKS or ticks % STICK_TICKS != 0:
            message = f"ticks must be a multiple of {STICK_TICKS}; found {ticks}"
            raise ValueError(message)
        self.action_space = gymnasium.spaces.Box(-1.0, 1.0, (4,), np.float64)
        self.observation_space = gymnasium.spaces.Box(
            -np.inf, np.inf, (len(OBSERVED),), np.float64
        )
        self.sim = Sim(scenario)
        self._mode: Mode = mode
        self._ticks = ticks
        self._reward = reward
        turn = acro_rate_rad_s if mode == "acro" else 1.0
        self._scale: Vector = np.array([turn, turn, turn, 1.0])
        self._start: Vector = self._place()

    def _place(self) -> Vector:
        return self.sim.state()[list(_PLACES[:3])]

    def _observe(self) -> Vector:
        observation = self.sim.state()[list(_PLACES)]
        observation[:3] -= self._start
        return observation

    def reset(
        self, *, seed: int | None = None, options: dict[str, Any] | None = None
    ) -> tuple[Vector, dict[str, Any]]:
        """Starts an episode, with a seed of its own for wind and sensors, drawn from `seed`."""
        super().reset(seed=seed, options=options)
        self.sim.reset(seed=int(self.np_random.integers(2**53)))
        self._start = self._place()
        return self._observe(), {}

    def step(self, action: Vector) -> tuple[Vector, float, bool, bool, dict[str, Any]]:
        """Flies on with the sticks in `action`.

        Raises `ConfigError` for a stick out of range and `NumericalError` if the state stops
        being finite.
        """
        roll, pitch, yaw, throttle = (self._scale * action).tolist()
        self.sim.command(self._mode, roll=roll, pitch=pitch, yaw=yaw, throttle=throttle)
        self.sim.step(self._ticks)
        observation = self._observe()
        terminated = self.sim.touchdown_speed_m_s is not None
        truncated = self.sim.finished and not terminated
        reward = self._reward(observation, np.asarray(action, dtype=np.float64))
        return observation, reward, terminated, truncated, {}
