"""A flight from Python is the flight that `mjk run` flies (#78)."""

from __future__ import annotations

import json
import os
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import cast

import mjkphysics
import numpy as np
import pytest
from mjkphysics import STATE_FIELDS, Files, Mode, Sim

REPOSITORY = Path(__file__).resolve().parents[3]
SCENARIOS = REPOSITORY / "scenarios"
# Turbulence, a landing, a crash, uneven ground from a file, and a fixed-wing aircraft.
FLOWN = [
    "windy-hover.toml",
    "x500-landing.toml",
    "x500-crash.toml",
    "x500-hillside.toml",
    "fixed-wing/x8-rectangle.toml",
]


def mjk(*args: str) -> str:
    """What the command-line tool says, which `MJK` names."""
    tool = os.environ.get("MJK", str(REPOSITORY / "target/debug/mjk"))
    done = subprocess.run([tool, *args], check=False, capture_output=True, text=True)
    assert done.returncode in {0, 1}, done.stderr
    return done.stdout


@pytest.mark.parametrize("file", FLOWN)
def test_a_flight_ends_as_mjk_run_ends_it(file: str) -> None:
    """The acceptance criterion of #78."""
    path = SCENARIOS / file
    sim = Sim(path)
    # Portions of no particular size.
    while not sim.finished:
        sim.step(777)
    told = re.search(r"final fingerprint (\w{16})", mjk("run", str(path)))
    assert told is not None
    assert sim.state_hash == told[1]
    assert sim.tick == sim.ticks


def test_a_run_log_replays(tmp_path: Path) -> None:
    """A piloted flight, recorded here, is flown again by the command-line tool."""
    sim = Sim(SCENARIOS / "hover.toml", seed=2**63 + 5)
    sim.step(1000)
    sim.command("angle", pitch=-0.2, throttle=0.1)
    sim.step(1500)
    log = tmp_path / "log.json"
    log.write_text(sim.run_log(), encoding="utf-8")
    assert json.loads(sim.run_log())["seed"] == 2**63 + 5
    assert "2500 ticks" in mjk("replay", str(log))
    assert json.loads(sim.run_log())["final_hash"] == sim.state_hash


def test_the_state_has_names_and_units() -> None:
    """The arrays are what the names say."""
    sim = Sim(SCENARIOS / "hover.toml")
    state, telemetry = sim.state(), sim.telemetry()
    assert state.dtype == np.float64
    assert state.shape == (len(STATE_FIELDS),) == (len(mjkphysics.STATE_UNITS),)
    assert telemetry.shape == (len(mjkphysics.TELEMETRY_FIELDS),)
    assert len(mjkphysics.TELEMETRY_UNITS) == len(telemetry)
    named = dict(zip(STATE_FIELDS, state.tolist(), strict=True))
    assert (named["time"], named["attitude_w"]) == (0.0, 1.0)
    assert named["rotor_speed_0"] > 100.0
    assert mjkphysics.STATE_UNITS[STATE_FIELDS.index("velocity_down")] == "m/s"
    assert sim.step(250) == 250
    assert (sim.time_s, sim.state()[0]) == (0.25, 0.25)
    # What was read stays as it was.
    assert state[0] == 0.0


def test_a_flight_starts_again() -> None:
    """The same seed gives the same flight, and another one another."""
    sim = Sim(SCENARIOS / "windy-hover.toml", seed=3)
    sim.step(500)
    first = sim.state_hash
    sim.reset()
    assert (sim.tick, sim.seed) == (0, 3)
    sim.step(500)
    assert sim.state_hash == first
    sim.reset(seed=4)
    sim.step(500)
    assert sim.seed == 4
    assert sim.state_hash != first


def test_flights_in_threads_are_the_same() -> None:
    """The engine lets other threads run while it steps."""

    def fly(seed: int) -> str:
        sim = Sim(SCENARIOS / "windy-hover.toml", seed=seed)
        while sim.tick < 2000:
            sim.step(100)
        return sim.state_hash

    alone = [fly(seed) for seed in range(6)]
    with ThreadPoolExecutor(3) as pool:
        assert list(pool.map(fly, range(6))) == alone


def test_errors_have_names(tmp_path: Path) -> None:
    """Each kind of failure is an exception of its own."""
    files = Files.read(SCENARIOS / "hover.toml")
    broken = Files("broken.toml", files.scenario.replace("duration_s", "duration"), files.airframe)
    with pytest.raises(mjkphysics.ConfigError, match=r"broken\.toml: .*duration"):
        Sim(broken)
    sim = Sim(files)
    with pytest.raises(mjkphysics.ConfigError, match="roll must be from -1 to 1; found 2"):
        sim.command("angle", roll=2.0)
    with pytest.raises(ValueError, match='found "sport"'):
        sim.command(cast("Mode", "sport"))
    route = Sim(SCENARIOS / "fixed-wing/x8-rectangle.toml")
    with pytest.raises(mjkphysics.SimulationError, match="route"):
        route.command("angle")
    with pytest.raises(OSError, match="nowhere"):
        Sim(tmp_path / "nowhere.toml")
    assert issubclass(mjkphysics.NumericalError, ArithmeticError)
    assert issubclass(mjkphysics.ConvergenceError, ArithmeticError)
