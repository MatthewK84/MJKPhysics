# Python package

`mjkphysics` ([#78](https://github.com/MatthewK84/MJKPhysics/issues/78)) flies [scenario and route files](scenarios.md) from Python. It runs the engine that `mjk run`
runs, so the same file with the same seed ends in the same state to the last bit. It needs Python 3.12 or newer and
[NumPy](https://numpy.org).

It is not on PyPI. From a copy of the repository, with the Rust toolchain installed:

```bash
pip install "./crates/mjk-py[gymnasium]"
```

## Flying a scenario

```python
import mjkphysics

sim = mjkphysics.Sim("scenarios/windy-hover.toml", seed=3)
down = mjkphysics.STATE_FIELDS.index("down")
while not sim.finished:
    sim.step(100)
    print(sim.time_s, sim.state()[down])
print(sim.state_hash)
```

| Member of `Sim` | What it does or is |
|---|---|
| `Sim(files, seed=None)` | Starts the flight in a file, or in `Files`, which hold the texts themselves. `seed` replaces the scenario's |
| `step(ticks=1)` | Flies on by that many milliseconds, or as many as are left, and returns how many it flew |
| `state()` | The state as a read-only array of 64-bit floats, one for each of `STATE_FIELDS`, in `STATE_UNITS`: a [snapshot](bindings.md#the-state) |
| `telemetry()` | What the [instruments](instruments.md) show, one for each of `TELEMETRY_FIELDS`, in `TELEMETRY_UNITS`. NaN if the flight does not have it |
| `command(mode, roll=0.0, pitch=0.0, yaw=0.0, throttle=0.0)` | Flies by [stick](models/flight-control.md) from here on, in the mode `"acro"`, `"angle"`, `"altitude"` or `"position"`. The engine looks at the sticks every 20 ticks |
| `reset(seed=None)` | Starts again, with that seed or the one it has |
| `run_log()` | The flight so far as a [run log](cli.md#run-logs), for `mjk replay`, `mjk export` and the viewer |
| `tick`, `ticks`, `time_s`, `finished` | How far it has flown, and how far it goes |
| `name`, `seed`, `state_hash`, `touchdown_speed_m_s` | The scenario's name, the seed, the state's fingerprint, and how fast a piloted flight came down |

- **Threads:** the engine lets Python's other threads run while it steps, so flights in a `ThreadPoolExecutor` run at the same
  time. One `Sim` belongs to one thread.
- **Many flights with varied numbers** are quicker with [`mjk batch`](cli.md#batches).

## Errors

| Exception | Also a | When |
|---|---|---|
| `ConfigError` | `ValueError` | A file is malformed, or a stick is out of range |
| `NumericalError` | `ArithmeticError` | The state stopped being finite |
| `ConvergenceError` | `ArithmeticError` | A solver did not converge |
| `SimulationError` | `RuntimeError` | The aircraft cannot be built or trimmed, or a route is given a pilot |

A file that cannot be read is an `OSError`, as elsewhere in Python.

## An environment for Gymnasium

`mjkphysics.env.FlightEnv` is a [Gymnasium](https://gymnasium.farama.org) environment in which an agent is a multirotor's
pilot:

```python
import numpy as np
from mjkphysics.env import FlightEnv

env = FlightEnv("scenarios/windy-hover.toml", mode="angle")
observation, _ = env.reset(seed=1)
observation, reward, terminated, truncated, _ = env.step(np.zeros(4))
```

- **Action:** roll, pitch, yaw and throttle, each from −1 to 1. In the mode `"acro"`, 1 is a body rate of `acro_rate_rad_s`,
  one turn a second if not given.
- **Observation:** the 13 numbers in `OBSERVED`: the position from where the flight started, m, the velocity, m/s, the
  attitude quaternion and the body rates, rad/s.
- **Reward:** minus the distance from the start, m, unless `reward` is a function of the observation and the action.
- **A step** is 20 ms of flight, or `ticks` milliseconds, a multiple of 20.
- **The end:** the episode terminates when the vehicle comes down to height 0 and is truncated at the end of the scenario.
- **Seeds:** each episode has its own seed for its wind and sensors, drawn from the one that `reset` was last given.

## Validation

`crates/mjk-py/tests` run in CI, with `ruff` and `mypy --strict` over the package:

- **Five scenarios,** with turbulence, a landing, a crash, ground from a file and a fixed-wing aircraft, end with the fingerprint
  that `mjk run` prints.
- **A piloted flight** recorded in Python passes `mjk replay`.
- **Flights in threads** end as they do one after the other.
- **Gymnasium's own checks** accept the environment in all four modes.

## Limitations

- **Sensors' readings** are not in the package yet. `mjk export` writes them for a flight's run log.
- **Assertions** are not checked: that is `mjk run`'s work.
