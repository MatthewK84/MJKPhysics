# Browser bindings

The engine runs in a web page as a WebAssembly module
([ADR 0004](adr/0004-renderer-stack.md)). Two layers sit between it and the page:

- **`crates/mjk-wasm`**, in Rust, exports a scenario in flight. `wasm-bindgen` generates its
  JavaScript and its TypeScript definitions.
- **`viewer/src/engine.ts`**, in TypeScript, wraps the generated code. The viewer uses only this.

Both fly the same `Session` that `mjk run` flies, so a flight in the browser ends with the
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
| `engine.start(scenario, airframe)` | a flight at tick 0, in trimmed hover |
| `engine.fields`, `engine.fieldIndex(name)` | the state's field names in order, and one field's place |
| `flight.step(ticks)` | advances 1 ms a tick, stops at the scenario's end, returns the ticks flown |
| `flight.state()` | the state now, read in place |
| `flight.finished()`, `flight.stateHash()` | whether the scenario is over, and the fingerprint |
| `flight.dispose()` | frees the flight's memory |

As on the command line, a scenario needs a quadrotor. Steps take no pilot inputs yet: they arrive
with [#39](https://github.com/MatthewK84/MJKPhysics/issues/39), which also records them for replay.

## The state

The state is 25 64-bit floats in WebAssembly memory. `flight.state()` returns a view of them, not a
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

The order is defined once, in `crates/mjk-sim/src/snapshot.rs`. Find a field by its name, not by a
number written in the page.

When WebAssembly memory grows, for example because another flight starts, every existing view loses
its contents. `flight.state()` notices and makes a new one, so call it after each step instead of
keeping its result.

## Errors

A failure is thrown as an `EngineError`: a JavaScript `Error` with the engine's message, whose
`kind` (and `name`) says what went wrong.

| Kind | Cause |
|---|---|
| `ConfigError` | a scenario or airframe is malformed, or the airframe is not a quadrotor; the message names the file and field |
| `NumericalError` | the state stopped being finite; the message names the quantity and time, and the flight stays at that tick |
| `ConvergenceError` | a solver did not converge |
| `SimulationError` | the vehicle could not be built or trimmed in hover |

A tick count that is not a whole number from 0 to 4,294,967,295 is a `RangeError`. JavaScript would
otherwise turn −1 into the largest count and fly to the end.

## What CI checks

| Property | Check |
|---|---|
| A step allocates nothing | `crates/mjk-wasm/tests/step_allocations.rs` flies 30 s under a counting allocator, natively |
| The flight is the native one | `viewer/tests/engine.test.ts` flies the 60 s square in steps of 16 and 17 ticks; at every second the fingerprint and the 14 logged fields equal the command line's |
| The state survives memory growing | the same test makes memory grow in mid-flight |
| The type definitions are current | they are generated again and compared with the committed file, which the viewer's type check covers |
| The download is small | the module and its JavaScript must stay under 500 KB gzipped |

These run under Node. Flying every example scenario in both builds is
[#33](https://github.com/MatthewK84/MJKPhysics/issues/33); tests in a browser arrive with the
viewer.
