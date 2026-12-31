# Logs for other programs

`mjk export` turns a [run log](cli.md#run-logs) into a file that other programs open
([#79](https://github.com/MatthewK84/MJKPhysics/issues/79)): an MCAP file for
[Foxglove](https://foxglove.dev) and [PlotJuggler](https://plotjuggler.io), or CSV files for a spreadsheet or a script.

Fly a scenario and keep its log:

```bash
cargo run -p mjk-cli --release -- run scenarios/x500-hover.toml --log run.json
```

Write it as one MCAP file, which Foxglove opens as a local file:

```bash
cargo run -p mjk-cli --release -- export run.json run.mcap
```

Or write one CSV file for each topic into a directory:

```bash
cargo run -p mjk-cli --release -- export run.json --csv run
```

A run log holds only what it takes to check a replay: the state, 100 times a second. For everything else the
export flies the run again, which gives the same flight to the bit. If the flight does not end with the recorded
fingerprint, for example because the log is from another version of the engine, the export refuses it with code 3
and writes nothing.

## Topics

| Topic | Holds | When |
|---|---|---|
| `/state` | Position, velocity, attitude and rates: the run log's channels | 100 Hz |
| `/vehicle` | Everything else that the [browser bindings](bindings.md#the-telemetry) tell of the aircraft: rotors, battery, control surfaces, angles, wind, the forces of the air | 100 Hz |
| `/setpoints` | What the controller asks for; not while an [autopilot](ardupilot.md) flies | 100 Hz |
| `/sensors/imu` | The accelerometer's and the gyro's [readings](models/inertial-sensors.md) | Every step, 1000 Hz |
| `/sensors/gnss`, `/sensors/barometer`, `/sensors/airspeed`, `/sensors/magnetometer`, `/sensors/rangefinder` | The [other sensors'](models/navigation-sensors.md) | Each reading |
| `/pilot/acro`, `/pilot/angle`, `/pilot/altitude`, `/pilot/position`, `/pilot/reference` | The commands, in a topic for each mode | Each command |
| `/autopilot`, `/autopilot/surfaces` | What an [autopilot](ardupilot.md) had each motor do, and each control surface of a fixed-wing aircraft | Whenever it changes |
| `/contacts`, `/load` | How contact forces were found, and the slung load, as in the [run log](cli.md#run-logs) | As there |
| `/events` | Which run it is, each [event](scenarios.md#events) of its scenario, and each [crash](models/crash.md) | As they happen |

A topic is there only if the run has something for it. The sensors' topics need `sensors = true` in the
[scenario](scenarios.md), and a topic lacks what the aircraft lacks: a quadrotor without a load has no
column for its rope.

## Names, units and times

- **A name ends in its unit.** `velocity_north_m_s` is in m/s, `rotor_speed_0_rad_s` in rad/s,
  `specific_force_z_m_s2` in m/s², `drag_x_n` in newtons and `aero_moment_x_n_m` in newton meters. A name without one,
  such as `attitude_w`, has no unit. The CSV header has the same names.
- **A schema describes each topic.** Each property has a description that spells out its unit, such as `velocity north,
  m/s`.
- **A missing value is left out**, since JSON has no NaN: the property is not in the message, and the CSV field is
  empty. For example, the rangefinder has no `distance_m` with nothing in its range.
- **Times count from the start of the run.** Foxglove shows them as moments in 1970, and its plots as seconds. Each
  message also has the time in `time_s`. A fix has a second time, `fix_time_s`: the moment it is for, which is
  earlier than when it came out.
- **Events are lines of Foxglove's Log panel**: the run is information, an impact or a strike a warning, a lost
  part an error.

Numbers are written as in the run log: the shortest decimal that reads back to the same double.

## An example analysis

The notebook [`tools/analysis/flight.ipynb`](https://github.com/MatthewK84/MJKPhysics/blob/main/tools/analysis/flight.ipynb)
reads an exported flight of the X500 with NumPy and draws it: its altitude beside the barometer's and the satellite
receiver's, its roll after a push beside what the controller asked for, and the spectrum of its accelerometer, which has a line at the
rate at which the rotors turn. Its first cell has the commands that make the file. `flightlog.py` beside it turns
any exported file into columns of numbers, in fewer than 80 lines.

It runs with [uv](https://docs.astral.sh/uv/), which installs the locked versions of what it needs. From the repository root,
once the file is there:

```bash
cd tools/analysis && uv run --with jupyterlab jupyter lab flight.ipynb
```

CI flies the scenario, exports it and runs the notebook on every pull request. The notebook checks what it finds: the
barometer is never more than 1 m off, and the accelerometer's line is within 1 Hz of the rotors' rate.

## The MCAP writer

The crate `mjk-mcap` writes version 0 of the [format](https://mcap.dev/spec) and depends on nothing. Messages
are JSON with a [JSON Schema](https://json-schema.org), in order of time. They go into chunks of about 1 MiB, each with its
checksum and an index of its messages, and a summary at the end says where the chunks are, so a reader can
jump to any time without reading the whole file. The chunks are not compressed: 36 s of the X500 with its
sensors make 23 MB, most of it the inertial sensors at 1000 Hz.

A test reads the files back with a parser of its own and compares every length, offset, count and checksum with the
specification. The files were also read, once, with the format's reference reader for Python, which checks the checksums,
and every message was valid under its schema.

## Limitations

- **The whole run is held in memory** while it is written.
- **The loading log is separate**: `mjk run --loading` writes it as CSV.
- **No 3D scene.** There are no Foxglove poses or map positions, only numbers. The [viewer](viewer.md) shows the flight.
