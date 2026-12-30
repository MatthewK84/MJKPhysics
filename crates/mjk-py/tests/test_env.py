"""The environment for Gymnasium (#78)."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env
from mjkphysics.env import OBSERVED, FlightEnv, Vector

if TYPE_CHECKING:
    from mjkphysics import Mode

HOVER = Path(__file__).resolve().parents[3] / "scenarios/windy-hover.toml"


@pytest.mark.parametrize("mode", ["acro", "angle", "altitude", "position"])
def test_gymnasium_accepts_the_environment(mode: Mode) -> None:
    """Gymnasium's own checks of spaces, seeds and return values."""
    check_env(FlightEnv(HOVER, mode=mode), skip_render_check=True)


def test_released_sticks_hold_the_place() -> None:
    """An agent that does nothing in the mode `position` stays near the start until time is up."""
    env = FlightEnv(HOVER, mode="position", ticks=100)
    observation, _ = env.reset(seed=1)
    assert observation.shape == (len(OBSERVED),)
    assert observation[:3].tolist() == [0.0, 0.0, 0.0]
    rewards: list[float] = []
    over = False
    while not over:
        observation, reward, terminated, over, _ = env.step(np.zeros(4))
        rewards.append(reward)
        assert not terminated
        assert reward == -float(np.linalg.norm(observation[:3]))
    assert len(rewards) == env.sim.ticks // 100
    assert -2.0 < min(rewards) < 0.0


def test_a_vehicle_that_comes_down_ends_the_episode() -> None:
    """Full throttle down, with a reward of the user's own."""

    def height(observation: Vector, action: Vector) -> float:
        return -float(observation[2]) + float(action[3])

    env = FlightEnv(HOVER, mode="altitude", reward=height)
    env.reset(seed=1)
    terminated = truncated = False
    reward = 0.0
    while not (terminated or truncated):
        observation, reward, terminated, truncated, _ = env.step(np.array([0.0, 0.0, 0.0, -1.0]))
        assert reward == -observation[2] - 1.0
    assert terminated
    assert env.sim.touchdown_speed_m_s is not None
    assert reward < -9.0


def test_seeds_repeat_an_episode() -> None:
    """The seed gives the whole series of episodes."""
    env = FlightEnv(HOVER)

    def episodes(seed: int) -> list[int]:
        env.reset(seed=seed)
        first = env.sim.seed
        env.reset()
        return [first, env.sim.seed]

    assert episodes(5) == episodes(5)
    assert len({*episodes(5), *episodes(6)}) == 4


@pytest.mark.parametrize("ticks", [0, 10, 30])
def test_a_step_is_a_whole_number_of_looks_at_the_sticks(ticks: int) -> None:
    """Otherwise the engine would see some actions late or not at all."""
    with pytest.raises(ValueError, match=f"multiple of 20; found {ticks}"):
        FlightEnv(HOVER, ticks=ticks)
