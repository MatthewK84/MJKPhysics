# Scenario files

A scenario file says what to fly and what the run must show
([#28](https://github.com/MatthewK84/MJKPhysics/issues/28)):
- **The vehicle:** an airframe file.
- **Where it starts:** in trimmed hover at a point.
- **The mission:** steps the planner turns into one minimum-snap trajectory.
- **Events:** pushes and knocks at set times.
- **The wind:** steady, turbulent or gusty; still air if left out.
- **Assertions:** limits the run must stay within.

`mjk run <file>` flies it, reports each assertion, and exits with code 1 if any fails
([Command-line tool](cli.md)). The file follows the rules every configuration document follows
([Configuration files](configuration.md)): a header, no unknown fields, and errors that name the
field at fault. Unlike an airframe, its numbers are plain SI values with the unit in the key's
name, such as `altitude_m` and `yaw_deg`, because they are settings rather than measured
parameters.

## An example

`scenarios/hover.toml` takes off, holds a point through a push and a knock, and lands:

```toml
schema_version = 1
kind = "scenario"
name = "hover"
airframe = "../airframes/example-quadrotor.toml"
rotor_model = "coefficients"
duration_s = 30.0
start_m = [0.0, 0.0, 0.0]
cruise_m_s = 2.0

[[mission]]
takeoff = { altitude_m = 5.0 }

[[mission]]
hold = { duration_s = 15.0 }

[[mission]]
land = {}

[[events]]
push = { time_s = 9.0, velocity_m_s = [0.0, 1.0, 0.0] }

[[events]]
knock = { time_s = 15.0, axis = [1.0, 0.0, 0.0], angle_deg = 30.0 }

[[assertions]]
position = { at_m = [0.0, 0.0, -5.0], max_m = 0.03, from_s = 7.0, to_s = 9.0 }

[[assertions]]
tilt = { max_deg = 35.0 }
```

The file in the repository has three more position assertions.

## The top level

| Field | | Meaning |
|---|---|---|
| `schema_version`, `kind` | required | `1` and `"scenario"` |
| `name` | required | The scenario's name, which its run log carries |
| `airframe` | required | The airframe file, relative to the scenario file; relative to the working directory when the scenario is read from standard input |
| `rotor_model` | optional | The rotor model every rotor flies with: `coefficients`, `table`, `bemt` or `bemt-oblique` ([Rotor fidelity tiers](models/rotor-tiers.md)). Without it, each rotor flies the model its propeller names. |
| `rotor_inflow` | optional | How the air through every rotor follows its loads: `quasi-steady`, at once, or `dynamic`, with a lag ([Vehicle plant](models/vehicle.md#induced-flow)). `dynamic` needs the `bemt-oblique` model, from `rotor_model` or the propeller; any other is refused. Without it, each rotor does as its propeller says. |
| `seed` | optional | The master seed of every random stream, 14 if absent. `mjk run --seed` replaces it. |
| `duration_s` | required | How long the run lasts, s: more than 0, at most 600, and at least as long as the mission |
| `start_m` | required | Where the vehicle starts, `[north, east, down]`, m: in trimmed hover, level and facing north |
| `cruise_m_s` | required | The speed the planner sizes each leg for, m/s |
| `[[mission]]` | required | The mission's steps, in order; `mission = []` holds the start |
| `[wind]` | optional | The [wind](#wind); still air without it |
| `[ground]` | optional | The [ground](#ground) that the vehicle can touch; none without it |
| `[payload]` | optional | The [load](#slung-loads) on a rope under the vehicle |
| `[[obstacles]]` | optional | [What stands in the way](#obstacles) |
| `breakable` | optional | True if propellers strike and parts come off, as [below](#what-comes-off); true if absent with obstacles, false without |
| `dispersions` | optional | What varies from run to run in a batch, as [below](#dispersions) |
| `sensors` | optional | `true` runs the [accelerometer, gyro](models/inertial-sensors.md) and [other sensors](models/navigation-sensors.md) of the airframe's [`[sensors]` table](configuration.md#what-it-senses), which it then needs. They change the run's fingerprint but not its flight; off if absent |
| `[home]` | optional | Where on the earth the origin is, for the sensors: `latitude_deg`, from -89 to 89, `longitude_deg`, `altitude_m`, 0 if absent, and the `year` of the earth's magnetic field, from 2025 to 2030, 2027.5 if absent. Without the table, where PX4's simulation starts, at sea level |
| `[[events]]` | optional | What happens to the vehicle on the way, in time order |
| `[[assertions]]` | optional | What the run must show |

The trimmed hover is [`Flight::hover_at`](models/flight-control.md): each rotor turns at the
speed that carries its share of the weight, so the run starts without a transient.

**Choosing a rotor model.** The example quadrotor's propeller names blade element momentum
theory (tier 2). On the machine these pages were written on, an optimized build flies tier 2 at
about a fifth of real time, and tiers 0 and 1 at about ten times real time. The Holybro X500 V2's
names tier 3, in oblique flow, which takes about a minute for each second flown; with
`rotor_inflow = "dynamic"` it flies at about real time. The examples
choose `coefficients`, tier 0 generated from the same blades at hover, as the flight-control
studies do.

## The mission

Each `[[mission]]` table holds exactly one key, naming the step:

| Step | Fields | What it does |
|---|---|---|
| `takeoff` | `altitude_m` | Climbs straight up to the height above the ground, and stops |
| `waypoint` | `position_m`, optional `yaw_deg` and `stop` | Flies to `[north, east, down]`, m. It passes through unless `stop = true`, and turns to `yaw_deg`, clockwise from north, if given. |
| `hold` | `duration_s` | Stops where it is and stays |
| `orbit` | `center_m`, `radius_m`, `turns` | Circles the center at its height; positive turns go clockwise from above |
| `land` | none: `land = {}` | Descends straight down to the ground, down = 0, and stops |

The mission is planned when the file loads, as described in
[Trajectories](models/trajectory.md). Each leg's duration comes from the cruise speed and a rule,
and the whole mission is solved as one minimum-snap trajectory through the points. A step that
cannot be planned is refused naming it, for example `mission[3]`. The vehicle follows the
trajectory with `Mode::Follow`, under whichever controller the airframe's `[controller]` table
names. After the mission ends, it holds the last point.

## Wind

`[wind]` gives the air's motion ([Wind and turbulence](models/wind.md)) for the whole run:

```toml
[wind]
speed_m_s = 8.0
from_deg = 270.0
profile = { log = { roughness_m = 0.03 } }
turbulence = { spectrum = "dryden" }

[[wind.gusts]]
pulse = { time_s = 15.0, velocity_m_s = [0.0, 5.0, 0.0], length_m = 20.0 }
```

| Field | | Meaning |
|---|---|---|
| `speed_m_s` | required | The steady wind's speed at the reference height, m/s; 0 for turbulence or gusts alone |
| `from_deg` | required | The direction it comes *from*, clockwise from north: 270 is a west wind, which blows east |
| `reference_height_m` | optional | The height that speed is given at, m; 10, as in weather reports, if absent |
| `profile` | optional | How the speed grows with height: `{ log = { roughness_m = … } }` or `{ power = { exponent = … } }`. Without it the speed is the same at every height. |
| `turbulence` | optional | Turbulence with the `spectrum` `"dryden"` or `"von-karman"`. Its strength comes from the steady wind 20 ft (6.1 m) above the ground, or from `w20_m_s` if given. |
| `[[wind.gusts]]` | optional | Discrete gusts, each a `step`, which rises and stays, or a `pulse`, which rises and falls |

A gust has a `time_s` when the vehicle meets it, its peak `velocity_m_s`, `[north, east, down]`, and
`length_m`, the length of air the vehicle crosses until the peak.

- **The start.** The vehicle starts in still air's trimmed hover, and the wind is there from the first
  tick.
- **The controllers are not told.** They see the vehicle drift and lean it into the wind.
- **The seed sets the turbulence**, so a run repeats to the bit.
- **Hovering is outside the turbulence model's range**, which assumes fast forward flight
  ([Validity range](models/wind.md#validity-range)).
- **[Routes](#routes-for-fixed-wing-aircraft) take the same table,** without `standing`. A fixed-wing aircraft starts already
  carried by the steady wind, its nose turned into it. The steady wind there must be slower than the aircraft.

## Ground

`[ground]` puts ground at height 0, level or sloping, that the vehicle can touch, land on and stand on
([Contact](models/contact.md)):

```toml
[ground]
friction = 0.6
```

| Field | | Meaning |
|---|---|---|
| `friction` | required | The coefficient of friction, from 0 to 5 |
| `restitution` | optional | The share of the speed at which it is hit that it gives back, from 0 to 1; 0 if absent |
| `slope_deg` | optional | How steep it is, from 0 to 60 degrees; level if absent |
| `uphill_deg` | optional | The heading that leads straight up it, degrees clockwise from north; north if absent |
| `standing` | optional | True if the vehicle starts standing on it with its motors stopped |

- **What touches it** are the shapes in the airframe's
  [`[collision]` table](configuration.md#collision-shapes). An airframe without one is refused.
- **Two materials meet.** The friction is the geometric mean of the ground's and the vehicle's, and the
  restitution is the larger of the two.
- **A slope** runs through the world's origin. `takeoff` climbs to a height above the ground there, and `land`
  descends to it. Waypoints keep their own heights.
- **Where it starts.** In the air, `start_m` is the vehicle's center of mass, which has to be clear of the ground: the
  X500 stands at 0.231 m. With `standing = true` it is the point of the ground below it instead, and the vehicle
  starts at rest, square to the slope and heading north.
- **Landing.** `land` aims at the ground itself, which the center of mass cannot reach, so the vehicle comes down
  on its legs. Once it has touched the ground for 0.2 s on end during the last descent of a mission that ends with
  `land`, the motors stop. Without that, a vehicle with one leg on a slope would try to level itself and roll
  over. A pilot who has taken over keeps the motors.
- **Above the ground nothing changes:** a flight that never touches it is the same to the last bit as
  without it. Its fingerprint is not, since that counts what the ground remembers.
- **The log.** Each step in which the ground was near, and the vehicle not at rest, has a row in the
  run log's [`contacts`](cli.md#run-logs).
- **[Routes](#routes-for-fixed-wing-aircraft) take the same table.** The autopilot does not land; an
  aircraft flown by the sticks slides to a stop on its belly.

### Uneven ground

`[ground.terrain]` gives the ground heights on a square grid, in place of a slope:

```toml
[ground]
friction = 0.8

[ground.terrain]
southwest_m = [-20.0, -10.0]
spacing_m = 10.0
heights_m = [
  [0.0, 0.0, 0.0],
  [0.5, 1.0, 0.5],
  [1.0, 2.0, 1.0],
]
```

| Field | | Meaning |
|---|---|---|
| `southwest_m` | required | The grid's southwest corner, `[north, east]`, m |
| `spacing_m` | required | From one height to the next, to the north and to the east, m |
| `heights_m` | required | The heights, m: rows from the south, each from west to east |

Real ground has too many heights to write out. Then the table names a file that holds them:

```toml
[ground.terrain]
file = "../terrain/boulder-foothills.terrain"
origin_m = [5100.0, 8350.0]
```

| Field | | Meaning |
|---|---|---|
| `file` | required | The [terrain file](terrain.md), relative to the scenario |
| `origin_m` | required | Where the scenario's origin is: `[north, east]` of the terrain's southwest corner, m |

The origin is on the ground, so heights and altitudes count from the ground there.

Between four heights lie two triangles ([Collision detection](models/collision.md)). There is nothing beyond the grid, so a
vehicle falls past its edge. The flight has to start above the grid. `land` and `takeoff` count from the
ground below the vehicle, and are refused where there is none. The [viewer](hills.md) draws the same ground.

## Obstacles

Each `[[obstacles]]` table holds exactly one key:

```toml
[[obstacles]]
pole = { name = "lamp post", foot_m = [10.0, 0.25, 0.0], height_m = 6.0, radius_m = 0.08 }
```

| Obstacle | Fields | What it is |
|---|---|---|
| `building` | `name`, `foot_m`, `size_m`, `yaw_deg` | A box, `size_m` to the north, to the east and up before it is turned |
| `pole` | `name`, `foot_m`, `height_m`, `radius_m` | An upright round bar with round ends |
| `tree` | `name`, `foot_m`, `height_m`, `trunk_radius_m`, `crown_radius_m` | A trunk with a ball on it, as high as `height_m` together |
| `net` | `name`, `foot_m`, `width_m`, `height_m`, `yaw_deg` | An upright sheet 4 cm thick, from west to east before it is turned |

- **`foot_m`** is the middle of its base, `[north, east, down]`, m. `yaw_deg` turns it clockwise seen from above and
  can be left out.
- **At most 64.** One that the flight would start in is refused.
- **They need no `[ground]`,** but the airframe needs a [`[collision]` table](configuration.md#collision-shapes).
- **The mission does not avoid them.** A vehicle that is sent through a building flies into it.
- **[Routes](#routes-for-fixed-wing-aircraft) take the same tables.**

### What comes off

Where there are obstacles, or `breakable = true` and something to touch, a multirotor whose airframe file has a
[`[crash]` table](configuration.md#what-breaks) can lose its propellers and its battery ([Crashes](models/crash.md)).
`mjk run` prints each blow and each loss, and the run log keeps them as [`crashes`](cli.md#run-logs):

```text
crash: 5.360 s: propeller 1 front right struck lamp post: 0.428 N·s, 16.394 J
crash: 5.360 s: propeller 1 front right came off: 0.408 N·s, 16.261 J
crash: 5.391 s: motor front right hit lamp post: 6.768 N·s, 8.726 J
```

## Slung loads

`[payload]` hangs a load on a [rope](models/joints.md) under the vehicle:

```toml
[payload]
mass_kg = 0.5
rope_m = 1.5
size_m = [0.15, 0.15, 0.1]
swing_damping = 0.5
```

| Field | | Meaning |
|---|---|---|
| `mass_kg` | required | Its mass, kg |
| `rope_m` | required | The rope's length, m |
| `size_m` | optional | The sides of a solid box, forward, right and down, m, tied at the middle of its top. Without it the load is a point, which touches nothing |
| `hook_m` | optional | Where the rope is tied to the vehicle, in the airframe file's axes, m; its center of mass if absent |
| `swing_damping` | optional | The [damping ratio](models/flight-control.md#slung-loads) the controller aims at, from 0 to 1; 0 if absent |

- **The start.** The vehicle hovers with the load hanging still below it. With a [`[ground]`](#ground) the load has to be a
  box and hang clear of it, and the vehicle cannot start `standing`.
- **It can be set down.** The rope goes slack, and the vehicle flies on without the weight until it pulls again.
- **The log.** The run log's [`load`](cli.md#run-logs) says where the load is, how it swings and how hard the rope pulls.
- **Quadrotors only.** [Routes](#routes-for-fixed-wing-aircraft) have no loads.

## Events

Each `[[events]]` table holds exactly one key:

| Event | Fields | What it does |
|---|---|---|
| `push` | `time_s`, `velocity_m_s` | Adds `[north, east, down]` m/s to the velocity, as a gust or a collision would |
| `knock` | `time_s`, `axis`, `angle_deg` | Turns the vehicle by the angle, right-handed, about the axis in body axes (any length but zero), as the [recovery study](validation/geometric-control.md) does |
| `motor_failure` | `time_s`, `rotor` | Nothing drives the motor of that rotor again: it turns freely |
| `propeller_damage` | `time_s`, `rotor`, `remaining`, optional `imbalance_g_mm` | Leaves the propeller `remaining`, from 0 to 1, of the thrust and torque it still gives; 0 takes it off. The imbalance, up to 10,000 g·mm, replaces the airframe file's |
| `esc_desync` | `time_s`, `rotor`, `duration_s` | The ESC loses track of the motor, which turns freely for that long |
| `cell_failure` | `time_s`, `cells` | Shorts that many more cells of the battery |
| `sensor_fault` | `time_s`, `sensor`, `mode`, optional `bias` and `duration_s` | A [sensor](#sensor-faults) fails for that long, or for the rest of the flight |

The last five are [faults](models/faults.md). They count rotors from 0, in the order of the airframe file. A fault in a part
that the airframe does not have is an error.

- **When.** An event applies at the first tick at or after its time. It changes the state at
  that tick before the state is logged or checked, and the controller sees it on the same tick.
  An event at 0 s changes the start.
- **Order.** Events are listed in time order. Events on the same tick apply in the order
  written, so two knocks compose: each turns about the body's axes as the one before left them.
- **The log tells them.** `mjk run` prints each event, [`/events`](export.md) has them in an exported log, and a replay
  applies them again.
- **The fingerprint counts them.** Events change the state between steps, so the model's state
  fingerprint includes how many have been applied. A push of zero changes no state but still
  changes the fingerprint.

### Sensor faults

`sensor` is `accelerometer`, `gyro`, `gnss`, `barometer`, `airspeed`, `magnetometer` or `rangefinder`. The airframe must have it, and
the scenario needs `sensors = true`. `mode` is one of:

- **`dropout`:** nothing new comes out. For `gnss` this is an outage: no satellites, no fix.
- **`stuck`:** the last reading comes out again and again.
- **`bias`:** every reading is off by `bias`, a list with a number for each axis: three for the accelerometer in m/s², the gyro in
  rad/s, the receiver in m north, east and down, and the magnetometer in T; one for the barometer and the airspeed sensor in
  Pa, and the rangefinder in m.

```toml
sensors = true

# No satellites from 10 to 25 s.
[[events]]
sensor_fault = { time_s = 10.0, sensor = "gnss", mode = "dropout", duration_s = 15.0 }

# The barometer reads 120 Pa too much, about 10 m too low, from 12 s on.
[[events]]
sensor_fault = { time_s = 12.0, sensor = "barometer", mode = "bias", bias = [120.0] }
```

The built-in controllers fly by the true state, so they do not notice.

## Assertions

Each `[[assertions]]` table holds exactly one key:

| Assertion | Fields | The value it limits |
|---|---|---|
| `tracking` | `max_m` | Distance from where the planned trajectory is at the same time, m |
| `tilt` | `max_deg` | Angle between the thrust axis and the vertical, degrees, at most 180 |
| `position` | `at_m`, `max_m` | Distance from a point, m |
| `swing` | `max_deg` | Angle between the rope of a [slung load](#slung-loads) and the vertical, degrees, at most 180 |

Each also takes optional `from_s` and `to_s`, which default to the start and end of the run.
- **Checked on every tick.** Every physics tick in the window is checked, with both ends
  included; each end is the first tick at or after its time. A window may be one tick:
  `from_s = 4.0, to_s = 4.0`.
- **A verdict.** Each assertion's verdict holds the worst value in its window and when it first
  came. A state that is not finite counts as infinitely bad.
- **Checks only read.** Checking reads the state and cannot change the run or its
  fingerprints.

## Dispersions

What varies from run to run when [`mjk batch`](cli.md#batches) flies the scenario. A single `mjk run` ignores it.

```toml
[dispersions]
uncertainties = true

[dispersions.airframe]
"mass.components[0].mass" = 0.05
"mass.components[0].position" = 3.0

[dispersions.scenario]
"wind.speed_m_s" = 1.0
"wind.gusts[0].pulse.velocity_m_s" = [0.0, 1.0, 0.0]
```

| Field | Needed | Meaning |
|---|---|---|
| `uncertainties` | optional | True, or absent, if every number of the airframe file with an [`uncertainty`](configuration.md) varies by it |
| `airframe` | optional | Numbers of the airframe file and the standard deviation of each, in the unit it has there. These go before an `uncertainty` |
| `scenario` | optional | Numbers of this file and the standard deviation of each |

- **A place in a file** is its path, in quotes: the keys with dots between them, and an entry of a list by its number from 0.
- **A list or matrix** takes one standard deviation for all its entries, or a list with one for each, a matrix's row by row. A
  matrix that is symmetric stays so.
- **Without the table** the airframe's uncertainties vary, and so does the seed.
- Routes have the table too.

## Running and replaying

```bash
cargo run -p mjk-cli --release -- run scenarios/hover.toml --log hover.json
```

```text
hover run, seed 14: 30000 ticks at 1000 Hz, 0 inputs, 31 checkpoints, final fingerprint 18ecbb360cb4878e
pass: position within 0.03 m of (0, 0, -5) m from 7 s to 9 s: worst 0.006 m at 7.000 s
pass: position within 0.05 m of (0, 0, -5) m from 13 s to 15 s: worst 0.016 m at 13.000 s
pass: position within 0.05 m of (0, 0, -5) m from 19 s to 21 s: worst 0.021 m at 19.000 s
pass: tilt within 35° from 0 s to 30 s: worst 29.999° at 15.002 s
pass: position within 0.1 m of (0, 0, 0) m from 29 s to 30 s: worst 0.066 m at 29.000 s
5 of 5 assertions passed
```

- **Exit code.** A run with a failed assertion still writes its logs, then exits with code 1.
- **The log carries the files.** It holds the text of the scenario and of the airframe, so
  `mjk replay hover.json` flies the run again without either file and checks it to the bit.
- **Same rates as the reference run.** A scenario run takes a checkpoint every second and logs
  the 14 state channels every hundredth of a second, as the reference run does
  ([Run logs](cli.md#run-logs)).

## The examples

The `scenarios/` directory holds ten examples, and five
[routes](#routes-for-fixed-wing-aircraft) in `fixed-wing/`. Four fly the example quadrotor with the
coefficient rotor model and the cascaded PID controller its file names; the others fly the
[Crazyflie 2.x](validation/crazyflie.md) with its firmware's gains and the
[Holybro X500 V2](validation/x500.md) with PX4's. The worst values below are
from the runs; the tests fly all of them and require every assertion to pass.

| Scenario | Flies | Assertion | Limit | Worst |
|---|---|---|---:|---:|
| `hover.toml` (30 s) | Takes off to 5 m, holds 15 s, lands; pushed east at 1 m/s at 9 s, knocked 30° in roll at 15 s | position before the push, 7–9 s | 0.03 m | 0.006 m |
| | | position after the push, 13–15 s | 0.05 m | 0.016 m |
| | | position after the knock, 19–21 s | 0.05 m | 0.021 m |
| | | tilt, whole run | 35° | 30.0°, the knock |
| | | landing point, last second | 0.1 m | 0.066 m |
| `square.toml` (60 s) | Takes off to 5 m, flies a 10 m square stopping at each corner, lands | tracking in level flight, 6–49 s | 0.05 m | 0.012 m |
| | | tracking, whole run | 0.75 m | 0.529 m, landing |
| | | tilt, whole run | 5° | 3.7° |
| | | landing point, last second | 0.1 m | 0.061 m |
| `figure-eight.toml` (45 s) | Takes off to 5 m, flies a figure-eight through eight points without stopping, lands | tracking in level flight, 6–22 s | 0.1 m | 0.035 m |
| | | tracking, whole run | 0.75 m | 0.528 m, landing |
| | | tilt, whole run | 20° | 14.2° |
| | | landing point, last second | 0.1 m | 0.038 m |
| `windy-hover.toml` (30 s) | Holds a point 10 m up in a turbulent west wind of 8 m/s, with a gust of 5 m/s more at 15 s | position, whole run | 0.25 m | 0.108 m |
| | | tilt, whole run | 12° | 6.7° |
| `crazyflie-hover.toml` (20 s) | Takes off to 1 m, holds 10 s, lands; pushed east at 0.3 m/s at 6 s, knocked 15° in roll at 10 s | position before the push, 4–6 s | 0.02 m | 0.008 m |
| | | position after the push, 9–10 s | 0.02 m | 0.002 m |
| | | position after the knock, 13–14 s | 0.02 m | 0.005 m |
| | | tilt, whole run | 20° | 15.0°, the knock |
| | | landing point, last second | 0.05 m | 0.024 m |
| `x500-hover.toml` (36 s) | Takes off to 2.5 m, holds 20 s, lands; pushed east at 0.5 m/s at 9 s, knocked 20° in roll at 17 s | position before the push, 7–9 s | 0.05 m | 0.006 m |
| | | position after the push, 15–17 s | 0.05 m | 0.016 m |
| | | position after the knock, 23–24 s | 0.05 m | 0.024 m |
| | | tilt, whole run | 25° | 20.0°, the knock |
| | | landing point, last second | 0.1 m | 0.049 m |
| `x500-landing.toml` (16 s) | Starts 0.6 m up, climbs to 1.5 m, holds 3 s, lands on the ground and stands there | standing on its skids, 13–16 s | 0.01 m | 0.002 m |
| | | tilt, whole run | 2° | 0.000° |
| `x500-slope.toml` (30 s) | Takes off standing on a slope of 10°, flies up it, lands on it and stands there | standing on the slope, 20–30 s | 0.05 m | 0.002 m |
| | | tilt while it stands, 20–30 s | 10.1° | 10.076° |
| | | tilt, whole run | 17° | 15.8° |
| `x500-hillside.toml` (75 s) | Flies 300 m over [real ground](terrain.md) that rises 41 m, and lands on a hillside | standing on the hillside, 70–75 s | 0.05 m | 0.028 m |
| | | tilt while it stands, 70–75 s | 9.9° | 9.749° |
| | | tilt, whole run | 12° | 10.3° |
| `x500-slung-load.toml` (20 s) | Carries a 0.5 kg box 10 m on a 1.5 m rope, damping its swing | swing, whole run | 12° | 10.7° |
| | | swing, 14–20 s | 0.5° | 0.127° |
| | | position, 14–20 s | 0.05 m | 0.013 m |
| `x500-dust.toml` (56 s) | Hovers 0.5 m over bare soil and then over a pond, in a light wind, for the viewer to draw [dust and spray](dust.md) | position over the soil, 16–20 s | 0.05 m | 0.025 m |
| | | position over the pond, 30–34 s | 0.05 m | 0.039 m |
| | | tilt, whole run | 25° | 17.8° |
| `x500-crash.toml` (12 s) | Flies at 4 m/s into a lamp post that is not on its map, tumbles to the ground and loses two propellers and its battery | none: the tests check what breaks | | |
| `x500-lost-propeller.toml` (8 s) | Loses a propeller in hover at 8 m, tips over and falls: the controllers here cannot fly on three | none: the tests check the fall | | |

**Descents track worst.** For the example quadrotor, level flight tracks the plan within a few centimeters. The largest
errors, about 0.53 m, come in each final descent as it slows from its peak of 2 m/s. After
touchdown height, the vehicle settles toward the landing point over several seconds and is still
4 to 7 cm away at the end. The whole-run tracking limits are set to cover the descents; the
level-flight windows hold the tight limits.

## Routes for fixed-wing aircraft

A file of `kind = "route"` flies a [fixed-wing aircraft](airframes/skywalker-x8.md) along legs it can follow
without stopping ([Fixed-wing routes](models/fixed-wing-routes.md)). `mjk run` and `mjk replay` take either
kind.

```toml
schema_version = 1
kind = "route"
name = "out-and-home"
airframe = "../../airframes/skywalker-x8.toml"
duration_s = 90.0
start_m = [0.0, 0.0, -100.0]
airspeed_m_s = 18.0

[[route]]
waypoint = { position_m = [600.0, 0.0, -120.0] }

[[route]]
loiter = { center_m = [600.0, 200.0, -120.0], radius_m = 80.0, turns = 2.0 }

[[route]]
return_to_launch = { radius_m = 80.0 }

[[assertions]]
cross_track = { max_m = 3.0 }
```

`name`, `airframe`, `seed`, `duration_s`, `start_m`, `sensors`, `[home]`, `[wind]` and `[ground]` are as above. The aircraft starts in trimmed
flight along its first leg. `airspeed_m_s` is required: the airspeed its controller is designed for, which holds until a step
gives another.

| Step | Fields | What it does |
|---|---|---|
| `waypoint` | `position_m`, optional `airspeed_m_s` | Flies to the point and cuts its corner with an arc, climbing evenly on the way |
| `loiter` | `center_m`, `radius_m`, optional `turns` and `airspeed_m_s` | Circles the center at its height, clockwise from above for positive turns. After that many turns it leaves when it next faces the step that follows; without `turns` it stays |
| `return_to_launch` | `radius_m` | Circles the start, at the start's height, for good |

The last step must be a circle flown for good, since the aircraft cannot stop. A step that cannot be flown is
refused naming it, for example `route[3]`.

### Launching

With `[launch]` the aircraft starts at rest at `start_m` instead of in flight, and is
[pushed into the air](models/launch.md):

```toml
[launch]
push = { bungee = { force_n = 130.0, end_force_n = 10.0, stroke_m = 6.0 } }
climb_deg = 15.0
motor_delay_s = 0.3
```

| Field | | Meaning |
|---|---|---|
| `push` | required | `{ hand = { impulse_n_s = …, duration_s = … } }`, a throw of that impulse in at most 5 s, or `{ bungee = { force_n = …, end_force_n = …, stroke_m = … } }`, a cord whose pull falls evenly over its stroke, to 0 without `end_force_n` |
| `climb_deg` | required | How steeply it leaves, from 0 to 60 degrees above the horizontal |
| `heading_deg` | optional | The heading in which it leaves, degrees clockwise from north; along the first leg if absent |
| `motor_delay_s` | optional | How long after the release the motor may start, from 0 to 10 s; at once if absent |
| `wait_s` | optional | How long the aircraft lies in the launcher before the push, from 0 to 600 s; not at all if absent. An [autopilot](ardupilot.md) takes a while to be ready |

A launched aircraft cannot `return_to_launch`, which would circle at the launcher's height: end with a `loiter`.
Launch into the wind, as a throw gives less speed than the aircraft needs to fly.

### What a route checks

| Assertion | Fields | The value it limits |
|---|---|---|
| `cross_track` | `max_m` | Distance to the side of the route, m |
| `height` | `max_m` | Height above or below it, m |
| `airspeed` | `max_m_s` | Difference from the airspeed asked for, m/s |

Each takes `from_s` and `to_s` as above. The six examples are in `scenarios/fixed-wing/`. The
[viewer](viewer.md) flies them as `?scenario=fixed-wing/x8-rectangle` and `?scenario=fixed-wing/aerosonde-speeds`.

| Route | Flies | Assertion | Limit | Worst |
|---|---|---|---:|---:|
| `x8-rectangle.toml` (240 s) | The X8 around a rectangle of 600 m by 400 m, two turns of a loiter 20 m higher, and home | cross-track | 2.5 m | 1.980 m |
| | | height | 1 m | 0.692 m |
| | | airspeed | 0.3 m/s | 0.198 m/s |
| `aerosonde-speeds.toml` (100 s) | The Aerosonde straight on at 25, 28.75 and 21.5 m/s | height | 0.4 m | 0.314 m |
| | | cross-track | 1 m | 0.076 m |
| | | airspeed, 38–42 s | 0.2 m/s | 0.012 m/s |
| | | airspeed, 75–100 s | 0.2 m/s | 0.016 m/s |
| `x8-crosswind.toml` (120 s) | The X8 out and back across a turbulent west wind of 9 m/s, and home | cross-track, to 30 s | 3 m | 0.817 m |
| | | cross-track | 15 m | 11.141 m |
| | | height | 2 m | 1.038 m |
| | | airspeed | 1.5 m/s | 0.562 m/s |
| `x8-foothills.toml` (280 s) | The X8 around 5 km of [foothills](terrain.md), 85 m or more above them | cross-track | 3.5 m | 2.807 m |
| | | height | 1.2 m | 0.961 m |
| | | airspeed | 0.3 m/s | 0.268 m/s |
| `x8-bungee.toml` (60 s) | The X8 off a ramp by bungee cord, up to 40 m and around a circle | height | 2.5 m | 1.354 m |
| | | height, from 30 s | 1 m | 0.233 m |
| | | cross-track | 3 m | 1.384 m |
| | | airspeed, from 10 s | 1 m/s | 0.293 m/s |
| `x8-hand-launch.toml` (60 s) | The same, thrown by hand into a wind of 5 m/s | height | 2.5 m | 1.733 m |
| | | height, from 30 s | 1 m | 0.388 m |
| | | cross-track | 3 m | 2.008 m |
| | | airspeed, from 10 s | 1 m/s | 0.394 m/s |

## Times and ticks

Every time becomes a tick of the 1000 Hz physics clock: the first tick at or after it. A time
counts as on a tick if it is within a millionth of a tick of it, so the rounding of a time like
0.1 s cannot push it to the next tick: 0.1 s is tick 100, and 0.0011 s is tick 2. A run of
`duration_s` takes the same number of ticks as an event at `duration_s` would fall on.

## Limitations

- **Quadrotors only.** A scenario flies four-rotor vehicles; any other airframe is refused with
  its rotor count. Fixed-wing aircraft fly [routes](#routes-for-fixed-wing-aircraft).
- **No touchdown logic without `[ground]`.** Landing then descends to down = 0 and hovers there.
- **No feasibility check.** Leg durations come from a rule, not from the airframe's limits. A
  mission too aggressive for the vehicle loads and flies, and fails its assertions.
- **Runs live in memory.** A run's log is held until the run ends: about 24 KB per second of
  flight as JSON, so a 600 s run's log is about 14 MB.
