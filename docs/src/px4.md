# Flying with PX4

[PX4](https://px4.io) is the autopilot of many research and commercial drones. `mjk sitl px4` lets the program itself fly a multirotor of
this simulator ([#75](https://github.com/MatthewK84/MJKPhysics/issues/75)), as [`mjk sitl ardupilot`](ardupilot.md) does with ArduPilot. PX4 flies
by the aircraft's simulated [sensors](models/inertial-sensors.md) alone: it is never told where the aircraft really is.

## Fly the example mission

On Linux with an x86-64 processor, with the Rust toolchain installed:

```bash
cargo build -p mjk-cli --release
```

```bash
autopilots/px4/fly.sh x500-mission
```

The script downloads PX4 1.18.0, the project's own build, checks that it is the file we know by its SHA-256, and starts both
programs. It is 3 MB of the Docker image `px4io/px4-sitl`, and Docker is not needed. PX4 finds out where it is, gets its mission, arms the
[Holybro X500 V2](airframes/holybro-x500-v2.md), climbs to 10 m, flies a square of 20 m and lands where it started:

```text
PX4 flies the mission from 10.0 s on
px4-x500-mission run, seed 14: 85000 ticks at 1000 Hz, 15981 inputs, 86 checkpoints, final fingerprint 5ddfc72f4e93ad72
pass: position within 4 m of (20, 0, -10.23) m from 32.5 s to 34 s: worst 3.152 m at 33.746 s
…
pass: position within 3 m of (0, 0, -0.23) m from 80 s to 85 s: worst 2.476 m at 80.000 s
pass: tilt within 25° from 0 s to 85 s: worst 20.625° at 25.376 s
6 of 6 assertions passed
```

`target/px4/x500-mission` then has the run log, `run.json`, what both programs said, and PX4's own log in `log`. The run log
is like any other: `mjk replay` flies it again, [`mjk export`](export.md) turns it into MCAP or CSV, and the
[viewer](viewer.md) opens it. None of them needs PX4 for that.

**To watch it live,** start [QGroundControl](https://qgroundcontrol.com) on the same computer first, and fly at the speed of time. It finds
PX4 by itself:

```bash
SPEEDUP=1 autopilots/px4/fly.sh x500-mission
```

## Fly your own

Start `mjk` first, then PX4 with its setting `PX4_SIM_MODEL=none_iris`, which makes it look for a simulator on TCP port 4560:

```text
$ mjk sitl px4 scenario.toml --mission mission.waypoints --log run.json
waiting for PX4 on TCP port 4560; start it with PX4_SIM_MODEL=none_iris
```

- **The scenario** needs `sensors = true` and an airframe with `[sensors]`: a GNSS receiver, a barometer and a magnetometer, or PX4 does not
  arm. Its [`[home]`](scenarios.md) says where on the earth it is. `mission = []` will do: the scenario's own mission is not
  flown, nor are the controllers in the airframe file. Its wind, faults, obstacles, load, events and assertions all count.
- **The aircraft** is a multirotor. A [route](scenarios.md#routes-for-fixed-wing-aircraft) is refused.
- **The mission** is a file as QGroundControl and Mission Planner save it, in the format `QGC WPL 110`. Its first line is the home, which PX4 does not get. `mjk` hands the
  others over as a ground station does, and asks PX4 to start 10 s into the flight, then each second until it agrees. Give the takeoff and the
  landing their latitude and longitude. Without `--mission`, start the flight from QGroundControl.
- **PX4's settings** for the X500 are in `autopilots/px4/x500-mission/settings.param`. PX4 takes each from the environment, as `PX4_PARAM_` and its name.
  The gains are those that PX4 itself has for the X500 V2.
- **The time** is the scenario's `duration_s`. A landing does not end the flight.

## What goes each way

The two programs talk [MAVLink](https://mavlink.io) over TCP on this computer, as PX4 does with any simulator. PX4's clock is ours. It gets
the sensors' readings 250 times a second, computes, answers with its outputs and waits. The engine flies four steps of 1 ms with
them. So neither gets ahead, however slow the computer is.

| From PX4 | Becomes |
|---|---|
| `HIL_ACTUATOR_CONTROLS`, controls 1 to 4 | The ESCs' commands, from 0 to 1, in the order that PX4 numbers the motors, which is also the order in the X500's file. One that PX4 does not drive is 0 |

| To PX4 | From | How often |
|---|---|---|
| `HIL_SENSOR`, acceleration and turning | Our [IMU](models/inertial-sensors.md), the mean of four steps, body axes (FRD) | 250 Hz |
| `HIL_SENSOR`, magnetic field | Our [magnetometer](models/navigation-sensors.md), in gauss | When it has a new reading |
| `HIL_SENSOR`, pressure | Our barometer, in hPa | When it has a new reading |
| `HIL_SENSOR`, differential pressure | Our airspeed sensor, if there is one | When it has a new reading |
| `HIL_GPS` | Our GNSS receiver, with its delay. The accuracy that it claims is that in the airframe's file | When it has a new fix |
| `DISTANCE_SENSOR` | Our rangefinder, if there is one. With nothing in range it says 1 cm more than its longest distance | When it has a new reading |

So every [fault](models/faults.md) of a sensor reaches PX4. A receiver that has lost its satellites is silent. PX4 makes up its own battery, so it does not know
of a weak cell, though the motors feel it. The sensors always say that they are at 25 °C.

## How far to trust it

- **It flies where its receiver says.** PX4 put the X500 about half a meter or less from every corner *as the receiver saw it*. The receiver itself was up
  to 2.7 m off across, as a real one is without corrections, and so was the aircraft.
- **It raised its home by 3 m in flight,** and with it the height it flew at, and then lowered it by 2 m. PX4 does that in the first two minutes after a takeoff if the
  barometer and the receiver disagree by over 1 m. Here the barometer feels the propellers' wind and the receiver's error drifts. How strongly it
  feels it is [an estimate](airframes/holybro-x500-v2.md), not a measurement.
- **Two flights are not the same to the bit.** PX4's threads run freely between two readings. In three runs the X500 was at most 0.54 m from where it
  had been in another, in a leg at over 5 m/s. A flight's *log* has every output, so its replay is exact.
- **It has not been compared** with a real X500's flight.
- **One flight per run.** `mjk` stops 10 s after PX4's last word, with code 5 and the log so far.

In CI, the workflow `autopilots.yml` flies the mission every week and whenever the link changes, and replays its log. The
[tests](https://github.com/MatthewK84/MJKPhysics/blob/main/crates/mjk-cli/tests/sitl_px4.rs) of the link itself use a stand-in for PX4.
