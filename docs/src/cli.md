# Command-line tool

`mjk` runs the engine without a window. It writes the validation tables this book includes, flies
the reference scenario or a [scenario file](scenarios.md) and writes its log, and replays a log
to check it to the bit ([#17](https://github.com/MatthewK84/MJKPhysics/issues/17),
[#28](https://github.com/MatthewK84/MJKPhysics/issues/28)). Engine crates do no I/O, so `mjk`
reads and writes every file and turns engine errors into messages and exit codes.

## Commands

| Command | What it does |
|---|---|
| `mjk validate [--out <dir>]` | Runs every validation study but `tier-mission`, which takes minutes, and writes each table into `<dir>`, by default `docs/src/validation`, the book's copy. Lists each table with `pass` or `FAIL`. |
| `mjk validate all [--out <dir>]` | Runs every study, `tier-mission` too, writes each table and `report.md`, the [validation report](validation/full-report.md) over all of them, and exits with code 1 if anything fails. Takes about ten minutes. |
| `mjk validate <study>` | Prints one study's table: `integrators`, `determinism`, `atmosphere`, `analytic`, `motor`, `battery`, `propeller`, `rotor-drag`, `dynamic-inflow`, `rotor-tiers`, `body-aero`, `flight-control`, `geometric-control`, `wing-routes`, `skywalker-x8`, `aerosonde`, `turbulence`, `inertial-sensors`, `contact` or `tier-mission`. The last flies a mission with blade element rotors and takes about ten minutes. |
| `mjk validate --suite multirotor` | Prints the [multirotor validation report](validation/multirotor-report.md): whole vehicles checked together, with plots and known gaps. Exits with code 1 if any check fails. |
| `mjk validate integrators --timing` | Prints the wall-clock time per step of each integration method. These numbers depend on the machine. |
| `mjk run (reference \| <scenario.toml>) [--seed <n>] [--log <file.json>] [--csv <file.csv>] [--loading <file.csv>] [--sample <n>]` | Flies the [reference scenario](determinism.md#the-reference-run) for 10 s, or a [scenario or route file](scenarios.md), and prints a summary, each [event](scenarios.md#events), each [crash](models/crash.md) and each assertion's verdict. `--seed` replaces the scenario's seed. Writes the run log as JSON and the state log as CSV, and [where the load is](#the-loading-log) as CSV. `--sample 17` flies run 17 of the scenario's [batch](#batches). |
| `mjk batch <scenario.toml> --runs <n> [--seed <n>] [--threads <n>] [--out <dir>]` | Flies a scenario or route many times with its numbers varied, and says how often its assertions hold. See [Batches](#batches) |
| `mjk sitl ardupilot <scenario.toml> [--port <n>] [--seed <n>] [--log <file.json>]` | Waits for [ArduPilot](ardupilot.md), a program of its own, and lets it fly the scenario. Prints the summary and writes the log that `mjk run` does. |
| `mjk sitl px4 <scenario.toml> [--mission <file.waypoints>] [--speed <n>] [--port <n>] [--ground-port <n>] [--seed <n>] [--log <file.json>]` | The same with [PX4](px4.md), which it can give a mission. `--speed 1` flies at the speed of time, and without it as fast as the computer can. |
| `mjk replay <file.json>` | Flies a recorded run again, the reference scenario with its recorded inputs or a scenario file from the text its log carries, and checks every sample and fingerprint. |
| `mjk export <file.json> (<file.mcap> \| --csv <dir>)` | Writes a recorded run, with its rotors, setpoints and sensors, [for other programs](export.md): one MCAP file, which Foxglove opens, or a CSV file for each topic. |
| `mjk trace <scenario.toml> <file>` | Flies a scenario file and writes its fingerprint and state at every tick, to [compare builds](#traces); a route file too. |
| `mjk airframe <file.toml>` | Loads an airframe file and prints its page: every parameter with its unit, SI value, uncertainty and source ([Configuration files](configuration.md#the-airframe-format)). Warnings go to standard error. |
| `mjk modes <airframe.toml> <m/s> [<m/s>]` | Trims a [fixed-wing](models/trim.md) airframe in level flight in sea-level air and prints its [natural motions](models/modes.md) as a table, or, with a second airspeed, the points of a root locus as CSV. |
| `mjk terrain import <survey.tif> <out.terrain>` | Turns a survey of real ground into a [terrain file](terrain.md). |
| `mjk random <seed> <name>... --bytes <n>` | Writes named random streams for statistical test suites ([Determinism](determinism.md#random-numbers)). |

A file named `-` is standard input or standard output. When a log goes to standard output, the
summary moves to standard error. A scenario file names its airframe relative to itself.

Record the reference run, then replay it:

```bash
cargo run -p mjk-cli --release -- run reference --log run.json --csv run.csv
```

```bash
cargo run -p mjk-cli --release -- replay run.json
```

Fly an example scenario and keep its log:

```bash
cargo run -p mjk-cli --release -- run scenarios/square.toml --log square.json
```

Regenerate the book's validation tables from the repository root:

```bash
cargo run -p mjk-cli --release -- validate
```

## Exit codes

| Code | Meaning |
|---:|---|
| 0 | Done: every check passed, or the replay matched its record. |
| 1 | Done, but a validation check or a scenario's assertion failed, or the replay diverged. The table, report or log is still written. |
| 2 | The command line is wrong. The usage follows the message. |
| 3 | An input file is malformed, unsupported or physically implausible: an `EngineError::Config`. The message names the file and the field, for example `run.json: inputs[2].tick`. A scenario whose airframe is not a quadrotor, or a route whose is not a fixed-wing aircraft, exits with this code too. |
| 4 | The simulation failed: a numerical or convergence error, or a built-in scenario that could not run. |
| 5 | A file could not be read or written, or the autopilot of `mjk sitl` was not heard. |

Every error is one line on standard error, starting `error:`.

## Run logs

A run log is one JSON document holding what it takes to fly the run again and check it:

| Field | Contents |
|---|---|
| `format_version` | `3` |
| `scenario` | `"reference"`, or the scenario file's `name` |
| `seed` | The master seed of every random stream |
| `physics_hz`, `ticks` | The physics rate and the run's length in steps: 1000 Hz, and 10 000 for the reference run. A piloted flight may be shorter than its scenario |
| `sample_hz` | Rows of the state log per second: 100 |
| `source` | A scenario file's run only: `scenario_file`, `scenario_text`, `airframe_file` and `airframe_text`, the names and text of the files it was flown from. A run of a [batch](#batches) that varied the airframe has the file as varied there, and as written in `design_text`: its controllers were designed for that one. Over a [terrain file](terrain.md) also `terrain`, with the file's name and its fingerprint: the heights are too many for a log, so a replay reads the file again and refuses another |
| `inputs` | Each command, in order: the `tick` it was applied at and the `command`, named by its mode. A scenario nobody took over has none: its events are in its text. |
| `checkpoints` | The state fingerprint once a second: `tick` and `hash` |
| `final_hash` | The fingerprint after the last step |
| `channels` | The state log, one entry per channel: `name`, `unit` and `values` |
| `contacts` | Only with a [ground](scenarios.md#ground) or a load: how their impulses were found, in the same form. One row for each step in which it was near and the vehicle not at rest: `time`, `points`, `iterations`, `residual`, the normal `impulse` of all points and the fastest `approach`. A replay does not compare it. |
| `load` | Only with a [slung load](scenarios.md#slung-loads), in the same form and at the same rate as `channels`: `time`, its position, its attitude, the angle of the rope from the vertical, `swing`, and its `tension`. A replay does not compare it. |
| `crashes` | Only with [obstacles](scenarios.md#obstacles) or `breakable = true`, and only if anything happened: each blow and each loss in order, with `time_s`, `kind` (`impact`, `strike` or `loss`), `part`, `against`, `impulse_n_s` and `energy_j` ([Crashes](models/crash.md)). A replay does not compare it. |

A command is one of these. The [pilot's](models/flight-control.md#a-pilot-at-the-sticks) come from
the [browser](bindings.md#flying-by-hand), as `mjk` has no way to fly by hand, and an autopilot's ([ArduPilot](ardupilot.md), [PX4](px4.md))
outputs from `mjk sitl`:

| Command | Holds | Given in |
|---|---|---|
| `reference` | `rate_rad_s`, `thrust_n` | the reference run |
| `acro` | `rates_rad_s`, `throttle` | a scenario a pilot flew |
| `angle`, `altitude`, `position` | `roll`, `pitch`, `yaw`, `throttle` | a scenario a pilot flew |
| `autopilot` | `motors`, the command to the ESC of each rotor from 0 to 1 | a scenario an autopilot flew: whenever they change, which can be at every tick |

```json
{"tick": 8020, "command": {"altitude": {"roll": 0.1, "pitch": -0.2, "yaw": 0.3, "throttle": 0.4}}}
```

The state log has 14 channels and a row at tick 0 and every 10 ticks to the end, 1001 rows for
the reference run:

| Channels | Unit | Quantity |
|---|---|---|
| `time` | s | Simulation time |
| `north`, `east`, `down` | m | Position, world axes (NED) |
| `velocity_north`, `velocity_east`, `velocity_down` | m/s | Velocity, world axes |
| `attitude_w`, `attitude_x`, `attitude_y`, `attitude_z` | 1 | Attitude quaternion, body to world |
| `roll_rate`, `pitch_rate`, `yaw_rate` | rad/s | Body angular velocity |

**Numbers read back exactly.**
- **How numbers are written:** each one is the shortest decimal that reads back to the same
  double.
- **How they are read:** `mjk` parses them exactly. `serde_json`'s default float parser is
  not exact, so a test checks 10⁵ random doubles; with the default parser, the first one that
  comes back wrong is `-2.1513850520192137e121`.
- **Non-finite samples:** JSON has no NaN or infinity, so these are written as the strings
  `"NaN"`, `"inf"` and `"-inf"`.
- **Fingerprints:** these are 16 hexadecimal digits, because many JSON readers lose integers
  above 2⁵³.

Version 2 added `source`, and version 3 a pilot's commands. An older log is refused with a message
to record the run again.

The CSV export has a header of `name (unit)` fields and one line per row. It uses the same
shortest decimals, with an exponent for very small and very large values, and `NaN`, `inf` and
`-inf`.

## The loading log

`mjk run <scenario.toml> --loading <file.csv>` writes [where the rotors and the main wing carry their
load](models/loading.md), at the times of the state log. It flies the run once more for it. The reference run has
neither rotors nor a wing, so it has no such log.

| Columns                                          | Unit | Quantity                                                                      |
| ------------------------------------------------ | ---- | ----------------------------------------------------------------------------- |
| `time`                                           | s    | Simulation time                                                               |
| `rotor_thrust_<i>`                               | N    | Rotor `i`'s thrust                                                            |
| `rotor_pressure_<i>_0` to `rotor_pressure_<i>_7` | Pa   | Thrust over area on each ring of its disk, from the root, averaged around it  |
| `rotor_induced_<i>_0` to `rotor_induced_<i>_7`   | m/s  | The induced velocity there                                                    |
| `wing_lift_0` to `wing_lift_23`                  | N/m  | Lift per meter on each strip of the main wing, from the left tip to the right |
| `wing_alpha_0` to `wing_alpha_23`                | rad  | Its angle of attack                                                           |

## Batches

`mjk batch` flies a scenario many times. What varies is in the scenario's [`[dispersions]`](scenarios.md#dispersions), and
how is on the page about [batches](models/batch.md).

```text
$ mjk batch scenarios/windy-hover.toml --runs 200 --out batch
scenarios/windy-hover.toml with Example quadrotor: 200 runs, seed 14, 6 numbers vary
  airframe: crash.battery.mass: 350 ± 5
  airframe: mass.components[1].mass: 350 ± 5
  airframe: propellers.10x4.7.max_thrust: 1000 ± 50
  scenario: wind.from_deg: 270 ± 15
  scenario: wind.gusts[0].pulse.velocity_m_s[1]: 5 ± 1
  scenario: wind.speed_m_s: 8 ± 1
held in 200 of 200 flights: position within 0.25 m of (0, 0, -10) m from 0 s to 30 s: worst 0.109 m in half of them, 0.189 in 95 %, 0.243 in all
held in 196 of 200 flights: tilt within 12° from 0 s to 30 s: worst 7.079 ° in half of them, 11.205 in 95 %, 14.570 in all
196 of 200 runs passed; the chance of a pass is 95.0 % to 99.2 %, with 95 % confidence
failed: 49, 114, 160, 180; fly one with `mjk run scenarios/windy-hover.toml --seed 14 --sample 49`
```

- **Threads:** one for each processor, or `--threads`. How many there are changes nothing but the time it takes.
- **`batch/runs.csv`** has a row for each run: its seed, its numbers, whether it passed, the worst value of each assertion, how often
  it struck something, where it ended and its fingerprint, or why it could not be flown.
- **`batch/envelope.csv`** has a row for every tenth of a second: the lowest, 5 %, middle, 95 % and highest value of the position,
  the ground speed, the climb rate, roll, pitch, and the battery's voltage and current.
- **One run on its own:** `mjk run scenarios/windy-hover.toml --sample 17` flies run 17 again, with any of `mjk run`'s options.
  With the batch's `--seed`, if it had one. Its log replays anywhere, also in the [viewer](viewer.md).

## How a replay decides

1. **Refuse what it cannot fly.** Each of these exits with code 3 and names the field:
   - another format version or rate;
   - for the reference run, another scenario or length;
   - for a scenario file, a name other than its embedded scenario's, a greater length, a shorter
     one without a pilot's commands, or an embedded file that does not load, named as
     `hover.toml in run.json`;
   - other channels;
   - inputs out of order, out of range, or of a kind the run does not take;
   - a fingerprint that is not 16 hexadecimal digits;
   - a record with fewer checkpoints or samples than the run produces. That is a truncated
     file, not a divergence, unless a sample or fingerprint already differs: a piloted flight that
     differs may also come down at another time.
2. **Fly it again** from the recorded seed: the reference scenario applying each recorded input
   on its tick, or a scenario file from its embedded text, applying a pilot's commands and an autopilot's
   outputs on theirs.
3. **Compare everything:** every sample bit for bit (NaN equals NaN), every checkpoint, and the
   final fingerprint.
4. **Report the earliest difference.** If a sample and a fingerprint differ at the same tick, the
   sample is reported, because it names the quantity.

Changing one pilot command's thrust by one part in 10⁹ at tick 500 is found at tick 510, the
first sample after the change:

```text
replay diverged at tick 510: north was 0.06303508229555076 and is 0.06303508229555473 on replay
```

## Across platforms

CI's *Native and WebAssembly agree* job records the reference run natively and as a
WebAssembly module (`wasm32-wasip1` under Node), and requires the two logs to be identical byte
for byte. It then replays each log with the other build. A run recorded on one platform
reproduces on the other to the bit, as [Determinism and replay](determinism.md) promises.

## Traces

A run log samples 14 fields every 10 ticks, so a replay finds a difference to within 10 ticks. A
trace holds every tick, and every field of the
[browser bindings' state](bindings.md#the-state) and [telemetry](bindings.md#the-telemetry), so comparing two finds the exact tick and
quantity.

It is raw binary with no header: one row for each tick from 0 to the end, each a 64-bit
fingerprint and then the 80 fields as doubles, all little-endian. A row is 648 bytes, so a minute
of flight takes 39 MB. A trace doesn't record which build or scenario wrote it. It is for comparing
builds on the spot; keep a run log to replay a flight later.

If the state stops being finite, `mjk trace` exits with code 4 and writes nothing.

## The log writer

The state log is a `ColumnLog` in `mjk_sim::log`.
- **Storage:** it has a fixed list of channels, each with its own column, sized for the whole run
  when it is made.
- **Logging a row allocates nothing.** A test logs 10⁵ rows under a counting allocator and
  finds no allocation.
- **A full log is an error, never a silent drop,** as with checkpoints and recorded inputs.
- **Writing happens off the step path.** The log is written after the run, so writing never
  slows a step.

## Limitations

- **Logs live in memory until the run ends.** The reference run's log is 261 KB, and a
  scenario's about 24 KB per second of flight.
- **Recorded inputs are commands.** They are the reference run's, a pilot's and an autopilot's; a
  scenario's events are part of its text.
- **A log does not record the build that wrote it.** A build with different physics replays it
  and reports a divergence, as it should, but cannot say which build recorded the log.
