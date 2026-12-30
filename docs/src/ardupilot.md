# Flying with ArduPilot

[ArduPilot](https://ardupilot.org) is the autopilot that flies many real drones. `mjk sitl ardupilot` lets the program itself fly an
aircraft of this simulator ([#74](https://github.com/MatthewK84/MJKPhysics/issues/74)): what flies here is what runs on the
flight controller, built for a computer. That is called software in the loop, SITL.

## Fly the example mission

On Linux with an x86-64 processor, with the Rust toolchain installed:

```bash
cargo build -p mjk-cli --release
```

```bash
autopilots/ardupilot/fly.sh x500-mission
```

The script downloads ArduCopter 4.7.3, the project's own build, checks that it is the file we know by its SHA-256, and
starts both programs. ArduCopter waits for its position estimate, arms the
[Holybro X500 V2](airframes/holybro-x500-v2.md), climbs to 10 m, flies a square of 20 m and lands where it started:

```text
ardupilot-x500-mission run, seed 14: 125000 ticks at 1000 Hz, 7723 inputs, 126 checkpoints, final fingerprint 3c401920f5e98b9d
pass: position within 0.6 m of (20, 0, -10.23) m from 61 s to 63 s: worst 0.209 m at 62.759 s
…
pass: tilt within 25° from 0 s to 125 s: worst 13.226° at 70.053 s
5 of 5 assertions passed
```

`target/ardupilot/x500-mission` then has the run log, `run.json`, what both programs said, and ArduPilot's own log in `logs`.
The run log is like any other: `mjk replay` flies it again, [`mjk export`](export.md) turns it into MCAP or CSV, and the
[viewer](viewer.md) opens it. None of them needs ArduPilot for that.

**To watch it live,** start [QGroundControl](https://qgroundcontrol.com) on the same computer first, and fly at the speed of time. It
finds ArduPilot by itself:

```bash
SPEEDUP=1 autopilots/ardupilot/fly.sh x500-mission
```

## Fly your own

Start `mjk` first. It says how to start ArduPilot:

```text
$ mjk sitl ardupilot scenario.toml --log run.json
waiting for ArduPilot on UDP port 9002; start it with --model JSON:127.0.0.1 --home 47.3977420,8.5455940,488,0
```

- **The scenario** needs `sensors = true`, since ArduPilot reads the accelerometer and the gyro, and an airframe with
  `[sensors]`. Its [`[home]`](scenarios.md) says where on the earth it is. `mission = []` will do: the scenario's
  own mission is not flown, nor are the controllers in the airframe file. Its wind, faults, obstacles, load, events
  and assertions all count.
- **The time** is the scenario's `duration_s`. A landing does not end the flight.
- **ArduPilot's settings** for the X500 are in `autopilots/ardupilot/x500-mission/settings.param`. The first four outputs drive the
  motors in the order that ArduPilot numbers them, which is also the order in the X500's file.
- **Its mission** is in `mission.waypoints`, a file as Mission Planner and QGroundControl save it. A script that ArduPilot runs
  itself, `mission.lua`, loads it and starts it, so that nobody has to click.

## What goes each way

The two programs take turns over UDP on this computer, by
[ArduPilot's JSON interface](https://github.com/ArduPilot/ardupilot/tree/master/libraries/SITL/examples/JSON). ArduPilot sends its
outputs, the engine flies one step of 1 ms with them and answers with the motion, and ArduPilot computes until its next
outputs. So neither gets ahead, however slow the computer is.

| From ArduPilot | Becomes |
|---|---|
| Pulse width of outputs 1 to 4, 1000 to 2000 µs | The ESC's command, from 0 to 1; outside of that, the nearer end |

| To ArduPilot | From | Axes and unit |
|---|---|---|
| `timestamp` | The step | s |
| `imu.gyro`, `imu.accel_body` | Our [IMU](models/inertial-sensors.md), with its noise, bias and vibration | Body axes (FRD), rad/s and m/s² |
| `position`, `velocity` | The true state | NED, m and m/s |
| `quaternion` | The true attitude | Body to NED |
| `battery` | The battery | V and A |
| `attitude`, `rng_1` | Our [rangefinder](models/navigation-sensors.md), only if the aircraft has one. With nothing in range it says 1000 m | rad and m |

ArduPilot makes its own satellite receiver, barometer and compass from the true motion, with its own errors, because its
interface takes no others. So [a fault](models/faults.md) of our GNSS receiver, barometer or magnetometer does not reach
it, but one of the accelerometer, the gyro, a motor, a propeller or the battery does.

## How far to trust it

- **Two flights are not the same to the bit.** ArduPilot's threads run freely, so it sometimes answers a step sooner or later. In
  two runs the X500 disarmed 25 ms apart, and at any moment was at most 0.10 m from where it had been in the other, in a
  leg at over 4 m/s. A flight's *log* has every output, so its replay is exact.
- **The square's corners** were met within 0.4 m and the landing within 0.2 m, most of it the error of ArduPilot's own
  satellite receiver. Neither has been compared with a real X500's flight.
- **Quadrotors only.** A [route](scenarios.md#routes-for-fixed-wing-aircraft) cannot be flown by an autopilot yet.
- **One flight per run.** ArduPilot's request to start over is not heard, and `mjk` stops 10 s after its last word, with code 5
  and the log so far.

In CI, the workflow `autopilots.yml` flies the mission every week and whenever the link changes, and replays its log.
The [tests](https://github.com/MatthewK84/MJKPhysics/blob/main/crates/mjk-cli/tests/sitl.rs) of the link itself use a stand-in for ArduPilot.
