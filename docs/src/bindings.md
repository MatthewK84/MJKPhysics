# Browser bindings

The engine runs in a web page as a WebAssembly module
([ADR 0004](adr/0004-renderer-stack.md)). Two layers sit between it and the page:

- **`crates/mjk-wasm`**, in Rust, exports a scenario or a
  [route](scenarios.md#routes-for-fixed-wing-aircraft) in flight. `wasm-bindgen` generates its
  JavaScript and its TypeScript definitions.
- **`viewer/src/engine.ts`**, in TypeScript, wraps the generated code. The viewer uses only this.

Both fly the same sessions that `mjk run` flies, so a flight in the browser ends with the
fingerprint the command line prints.

## Flying a scenario

A scenario names its airframe in a second file, which the engine can't fetch. The page asks for the
name, reads both files and passes their text:

```ts
const engine = await loadEngine();
const scenario = await text('scenarios/square.toml');
const airframe = await text(resolve(engine.airframeFile(scenario)));
const flight = engine.start(scenario, airframe);

const down = engine.fieldIndex('down');
while (!flight.finished()) {
  flight.step(16);
  draw(flight.state()[down]);
}
flight.dispose();
```

Here `text`, `resolve` and `draw` stand for the page's own code.

| Call | Result |
|---|---|
| `loadEngine(source?)` | the engine, loaded from beside the module or from `source` |
| `engine.airframeFile(scenario)` | the airframe file the scenario names, relative to the scenario |
| `engine.airframeName(airframe)` | the name in an airframe file, for a menu |
| `engine.terrainFile(scenario)` | the [terrain file](terrain.md) the scenario names, relative to the scenario, if it names one |
| `engine.start(scenario, airframe, seed?, terrain?)` | a flight at tick 0, in trimmed hover, or trimmed level flight on a route; its random streams start from `seed`, or from the scenario's own if left out. `terrain` is what is in the terrain file, as bytes, which a scenario that names one needs, here and below |
| `engine.landscape(terrain, [north, east])` | the ground in a terrain file as heights to draw, with the start at a place north and east of its southwest corner |
| `engine.airframeShape(scenario, airframe, terrain?)` | the airframe's shape, to draw it |
| `engine.fields`, `engine.fieldIndex(name)` | the state's field names in order, and one field's place |
| `flight.step(ticks)` | advances 1 ms a tick, stops at the scenario's end, returns the ticks flown |
| `flight.state()` | the state now, read in place |
| `flight.telemetry()` | [what the instruments show](#the-telemetry) now, read in place |
| `flight.loading()` | [where the rotors and the wing carry their load](#where-the-load-is) now, copied out |
| `engine.telemetryFields` | the telemetry's field names in order |
| `flight.seed()` | the seed it flies with |
| `flight.length()` | the scenario's length in ticks, which are milliseconds |
| `flight.command(command)` | hands the vehicle to a pilot, or moves the sticks; or gives the motors what an [autopilot](ardupilot.md) did, from a run log |
| `flight.runLog()` | the flight so far as a [run log](cli.md#run-logs) |
| `flight.touchdownSpeed()` | how fast a piloted flight came down, in m/s, once it has |
| `flight.finished()`, `flight.stateHash()` | whether the flight is over, and the fingerprint |
| `flight.dispose()` | frees the flight's memory |

As on the command line, a scenario needs a quadrotor and a route a fixed-wing aircraft. Everything below
holds for both, except that a route can't be flown by hand yet.

## Flying by hand

`flight.command` takes the vehicle over from its mission. The sticks stay where they were put until
the next call, so a page needs to call it only when they move:

```ts
flight.command({ mode: 'position', roll: 0, pitch: -0.5, yaw: 0, throttle: 0 });
flight.step(16);
```

The modes are `acro`, `angle`, `altitude` and `position`;
[A pilot at the sticks](models/flight-control.md#a-pilot-at-the-sticks) says what each does.

- **When a command counts.** The engine reads the sticks every 20 ticks, with the outer control loops.
  A command takes effect at the next reading, and of several before it the last one counts.
- **The same flight for any size of step,** as long as each command comes before the same reading.
- **The end.** A piloted flight ends at the scenario's end, or where it comes down to height 0 after
  having been 5 cm clear of it. In a scenario with a [`[ground]`](scenarios.md#ground) it lands there
  and goes on. A scenario's events, such as a push, still happen.
- **The record.** `flight.runLog()` returns the flight so far, commands included. `mjk replay` flies it
  again and checks it to the bit. It can be asked for in mid-flight, and the flight then goes on.

## The state

The state is 37 64-bit floats in WebAssembly memory. `flight.state()` returns a view of them, not a
copy, so the next step changes the numbers in it. Copy the view to keep a moment of the flight.

| Fields | Meaning | Unit |
|---|---|---|
| `time` | time since the start | s |
| `north`, `east`, `down` | position in the [world frame](conventions.md) | m |
| `velocity_north`, `velocity_east`, `velocity_down` | velocity in the world frame | m/s |
| `attitude_w`, `attitude_x`, `attitude_y`, `attitude_z` | attitude quaternion, body to world | 1 |
| `roll_rate`, `pitch_rate`, `yaw_rate` | angular velocity in the body frame | rad/s |
| `rotor_speed_0`, `rotor_speed_1`, `rotor_speed_2`, `rotor_speed_3` | rotor speeds, in the airframe file's order | rad/s |
| `command_0`, `command_1`, `command_2`, `command_3` | ESC commands held over the last tick, 0 to 1 | 1 |
| `bus_voltage`, `battery_current` | the battery's terminal voltage and the current it delivers | V, A |
| `charge_drawn` | charge drawn since full | A·s |
| `rotor_angle_0`, `rotor_angle_1`, `rotor_angle_2`, `rotor_angle_3` | how far each rotor has turned since the start, in its own direction | rad |
| `surface_angle_0`, `surface_angle_1`, `surface_angle_2`, `surface_angle_3`, `surface_angle_4`, `surface_angle_5`, `surface_angle_6`, `surface_angle_7` | each control surface's deflection, in the airframe file's order: the angle its [servo](models/actuators.md) has reached, not the one it is told | rad |

An aircraft on a route has its propeller in the first place, and the throttle as `command_0`. A rotor or
surface that a vehicle does not have reads 0.

The order is defined once, in `crates/mjk-sim/src/snapshot.rs`. Find a field by its name, not by a
number written in the page.

When WebAssembly memory grows, for example because another flight starts, every existing view loses
its contents. `flight.state()` notices and makes a new one, so call it after each step instead of
keeping its result.

## The telemetry

`flight.telemetry()` returns a second view, of 101 floats that follow from the state and the controller,
and of what is around the vehicle.
They are computed once for each call of `flight.step`, and never change the flight.

| Fields | Meaning | Unit |
|---|---|---|
| `roll`, `pitch`, `yaw` | the attitude as [angles](conventions.md) | rad |
| `roll_setpoint`, `pitch_setpoint`, `yaw_setpoint` | the attitude the controller asks for | rad |
| `roll_rate_setpoint`, `pitch_rate_setpoint`, `yaw_rate_setpoint` | the angular velocity it asks for | rad/s |
| `rotor_thrust_0`, `rotor_thrust_1`, `rotor_thrust_2`, `rotor_thrust_3` | each rotor's thrust | N |
| `rotor_current_0`, `rotor_current_1`, `rotor_current_2`, `rotor_current_3` | the current each motor draws from the battery | A |
| `airspeed` | speed through the air at the center of mass, climb included | m/s |
| `ground_speed` | speed over the ground, without climb or descent | m/s |
| `rotor_force_x_0`, `rotor_force_y_0`, `rotor_force_z_0` | rotor 0's force on the body, body axes | N |
| `rotor_force_x_1`, `rotor_force_y_1`, `rotor_force_z_1` | rotor 1's force on the body, body axes | N |
| `rotor_force_x_2`, `rotor_force_y_2`, `rotor_force_z_2` | rotor 2's force on the body, body axes | N |
| `rotor_force_x_3`, `rotor_force_y_3`, `rotor_force_z_3` | rotor 3's force on the body, body axes | N |
| `drag_x`, `drag_y`, `drag_z` | the airframe's drag, body axes | N |
| `aero_force_north`, `aero_force_east`, `aero_force_down` | the force of the air in all, the rotors' and the drag, world axes | N |
| `aero_moment_x`, `aero_moment_y`, `aero_moment_z` | its moment about the center of mass, body axes | N·m |
| `position_setpoint_north`, `position_setpoint_east`, `position_setpoint_down` | where the controller is told to be | m |
| `mass_center_x`, `mass_center_y`, `mass_center_z` | how far the center of mass has moved in the vehicle since parts [came off](models/crash.md), body axes; 0 for a whole one | m |
| `rope_top_north`, `rope_top_east`, `rope_top_down` | the end of a [load's](scenarios.md#slung-loads) rope at the vehicle | m |
| `rope_end_north`, `rope_end_east`, `rope_end_down` | its end at the load | m |
| `load_north`, `load_east`, `load_down` | the load's center of mass | m |
| `load_attitude_w`, `load_attitude_x`, `load_attitude_y`, `load_attitude_z` | its attitude | 1 |
| `part_north_0`, `part_east_0`, `part_down_0` | the center of mass of rotor 0's propeller, once it has come off | m |
| `part_attitude_w_0`, `part_attitude_x_0`, `part_attitude_y_0`, `part_attitude_z_0` | its attitude | 1 |
| `part_north_1`, `part_east_1`, `part_down_1` | the same of rotor 1's propeller | m |
| `part_attitude_w_1`, `part_attitude_x_1`, `part_attitude_y_1`, `part_attitude_z_1` | its attitude | 1 |
| `part_north_2`, `part_east_2`, `part_down_2` | the same of rotor 2's propeller | m |
| `part_attitude_w_2`, `part_attitude_x_2`, `part_attitude_y_2`, `part_attitude_z_2` | its attitude | 1 |
| `part_north_3`, `part_east_3`, `part_down_3` | the same of rotor 3's propeller | m |
| `part_attitude_w_3`, `part_attitude_x_3`, `part_attitude_y_3`, `part_attitude_z_3` | its attitude | 1 |
| `part_north_4`, `part_east_4`, `part_down_4` | the same of the battery | m |
| `part_attitude_w_4`, `part_attitude_x_4`, `part_attitude_y_4`, `part_attitude_z_4` | its attitude | 1 |
| `wind_north`, `wind_east`, `wind_down` | the wind at the center of mass, 0 without one | m/s |
| `gust_crossed_0`, `gust_crossed_1`, `gust_crossed_2`, `gust_crossed_3` | how much air of each of the first four gusts the aircraft has crossed: 0 before it, NaN if there is no such gust | m |

The loads are the ones the flight is computed with, Eqs. (BODY-7) and (BODY-8) of
[body aerodynamics](models/body-aero.md). A rotor's thrust is the part of its force along its axis.
The moment has the air's torque on the turning rotors, but not the reaction to speeding them up nor
their gyroscopic moment, Eq. (VEH-3) of [the vehicle](models/vehicle.md), which are not the air's.

A number that a flight does not have is NaN, never 0: an attitude asked for in acro, an angular velocity
asked for by the [geometric controller](models/flight-control.md), the current of a motor in the `lag`
tier, the drag of an airframe whose file has none, a position asked for while a pilot flies by
angles, or the place of a load that is not there or of a part that has not come off. A fixed-wing aircraft has no yaw angle asked for, and its drag is part of `aero_force`, the force of
the air on the whole aircraft with its propeller. Its `position_setpoint` is the nearest point of the
route's leg. The order is defined in `crates/mjk-sim/src/telemetry.rs`.

## Where the load is

`flight.loading()` says how each rotor's thrust is spread over its disk and the main wing's lift along its span
([Where the lift is carried](models/loading.md)), as plain objects (`viewer/src/loading/loads.ts`):

- **`rotors`**, in the airframe file's order: the radii `rootM` and `tipM` between which the blades work, the
  directions of the `trailing` and the `advancing` side in body axes, the hub's speed through the air along the
  thrust, `axialMS`, and across it, `edgewiseMS`, and `pressurePa` and `inducedMS`, 8 rings of 24 sectors each. A rotor that the aircraft doesn't have is `undefined`.
- **`wing`**, `undefined` for a multirotor: how wide a strip is, `widthM`, and 24 `strips` from the left tip to the right,
  each with its `place` in body axes, its lift per meter, `liftNM`, and its angle of attack, `alphaRad`.

The engine takes its models once more for each call, about 1 ms with blades, so ask only while it is shown, and not
for every picture. It never changes the flight.

## An airframe's shape

`engine.airframeShape` returns plain objects, copied out of WebAssembly memory: the body, arms,
motors, battery and landing gear, each propeller with its blade stations, its airfoil's outline and
the rotors that carry it, and an aircraft's wings, control surfaces and fuselages
(`viewer/src/airframe/shape.ts`). Lengths are in meters. Positions are in body
axes from the center of mass, the point the state's position gives. A rotor's `index` is the number in
its `rotor_speed_` field, and a surface's the number in its `surface_angle_` field. `reference` is the airframe's reference point, where a model's origin goes,
`massKg` is its mass, and `centerOfPressure` is where the drag acts, if the file gives any.
[Airframe shapes](airframe-shapes.md) describes how the viewer draws it.

## What is around a flight

`engine.scenery` returns the obstacles as solids, each with its kind, center, size and attitude in world axes, the
sides of the load and of the battery that can come off, the rope's length and the slope of the ground
(`viewer/src/scenery/shape.ts`), or its heights if it is uneven. They stand still, so they are read once; what moves is in the telemetry. It also has
the steady wind 2 m above the ground and the scenario's gusts, which move [the plants](plants.md).

## Errors

A failure is thrown as an `EngineError`: a JavaScript `Error` with the engine's message, whose
`kind` (and `name`) says what went wrong.

| Kind | Cause |
|---|---|
| `ConfigError` | a scenario or airframe is malformed, or the airframe is not a quadrotor, or for a route not a fixed-wing aircraft; the message names the file and field. Or a pilot's command has a stick out of range, which it names |
| `NumericalError` | the state stopped being finite; the message names the quantity and time, and the flight stays at that tick |
| `ConvergenceError` | a solver did not converge |
| `SimulationError` | the vehicle could not be built or trimmed in hover, its controller has no pilot's modes, or a route is given a pilot |

A tick count that is not a whole number from 0 to 4,294,967,295 is a `RangeError`. JavaScript would
otherwise turn −1 into the largest count and fly to the end.

## What CI checks

| Property | Check |
|---|---|
| A step allocates nothing | `crates/mjk-wasm/tests/step_allocations.rs` flies 30 s under a counting allocator, natively, 6 s with a pilot, and 60 s of a route |
| Every flight is the native one | `viewer/tests/scenarios.test.ts` flies every file in `scenarios/` and the folders below it in both builds; at every tick the fingerprint and every field of the state and the telemetry must be equal to the bit |
| A flight flown by hand is the native one | `viewer/tests/pilot.test.ts` flies three airframes through every mode and has `mjk replay` fly the logs again |
| The size of a step changes nothing | `viewer/tests/engine.test.ts` flies the 60 s square in one step, and in the 16 and 17 ticks of a 60 Hz display |
| Pausing, slowing or turning back changes nothing | `viewer/tests/time.test.ts` ([Time controls](viewer.md#time-controls)) |
| The state survives memory growing | `viewer/tests/engine.test.ts` makes memory grow in mid-flight |
| The type definitions are current | they are generated again and compared with the committed file, which the viewer's type check covers |
| The download is small | the module and its JavaScript must stay under 650 KB gzipped |

A new file in `scenarios/` is covered without a change to CI. The native side of each comparison is
a [trace](cli.md#traces). If the two differ, the job names the scenario, the first tick and the
quantity:

```text
hover.toml: tick 12345: rotor_speed_1 is 433.0002659428986 natively and 433.0002659428985 in WebAssembly
```

That is its report on a native build changed on purpose, to raise one rotor's speed at tick 12 345 to
the next double. It named the same tick and rotor for all five scenarios.

Some state is only in the fingerprint, such as the controllers' integrators. If that differs first,
the job gives that tick and the first field to follow.

Half of the module reads the files, once for each flight. So the browser's build optimizes `mjk-sim`, which
does that, for size, and the models it calls for speed. That took 64 KB off the download and a quarter off
the speed: the 60 s square flies in 1.3 s instead of 1.0 s on the machine that measured both. The results
are the same to the bit.

These checks run under Node; the [viewer's](viewer.md#what-ci-checks) run in a browser. All the example scenarios and routes
use rotor models cheap enough to fly in a second or two. Blade element rotors are compared by the
*Native and WebAssembly agree* job, in a WebAssembly build of `mjk` rather than of the bindings.
