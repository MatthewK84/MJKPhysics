# Adding an airframe

A new aircraft is a file, not code. This guide takes a quadrotor from a kitchen scale to a flight in the browser, then
says what a fixed-wing aircraft needs on top, and what it takes to add one to this repository.

You need the [command-line tool](cli.md). In the commands below, `mjk` is that program; from a checkout of the repository
`cargo run -p mjk-cli --release --` does the same.

## 1. Collect the numbers

| What | Where to get it | How much it matters |
|---|---|---|
| Mass of each part | A scale | The hover throttle follows from it |
| Where each part is | A ruler. Forward, right and down of one point that you choose | Center of mass and inertia follow from the parts |
| Each rotor's hub, and which way it turns | The same | A rotor on the wrong side or with the wrong spin makes the vehicle flip or turn |
| Thrust and torque over the square of the speed | The propeller's or motor's bench table: divide by the speed in rad/s, squared | Sets the hover speed and the power |
| Largest thrust of one rotor | The same table, at full throttle | More than half as much again as the weight is needed to fly well |
| Speed at full throttle | The same table | With the time constant, all that the simplest motor needs |
| Motor's time constant | A step test, or an estimate: a few hundredths of a second for a 10-inch propeller | Too small a value hides a real loop's wobble |
| Battery's cells and capacity | Its label | Only matters once the motors draw current |

Write down where each number came from. Every number in the file names its unit and its source, and the file says which are
estimates.

## 2. Write the file

This is a whole airframe that flies, with nothing left out
([first-quadrotor.toml](examples/first-quadrotor.toml)):

```toml
{{#include examples/first-quadrotor.toml}}
```

[Configuration files](configuration.md#the-airframe-format) has every field, unit and rule.

## 3. Read it back

```bash
mjk airframe first-quadrotor.toml
```

This prints the aircraft's page: every number in SI units, and those that follow from them. A mistake that makes no aircraft
stops here, and the message names the field. Check by eye what no program can:

- **Center of mass.** It should be where the aircraft balances on two fingers.
- **Thrust-to-weight.** Below 1.5, expect it to lose height in a turn or a gust.
- **The rotors' table.** Neighbors turn opposite ways, and `z` is negative above the reference point.
- **Warnings.** A number without a source and a part that nothing uses are listed.

## 4. Fly it

A [scenario](scenarios.md) says what to fly and what must hold
([first-flight.toml](examples/first-flight.toml)):

```toml
{{#include examples/first-flight.toml}}
```

```bash
mjk run first-flight.toml --log first-flight.json
```

It prints whether each assertion held, and how closely. If the vehicle wobbles or drifts, change the
[gains](models/flight-control.md#parameters). They are in units of acceleration, so those of an aircraft of a similar size
are a good start. Begin with the rate loops, the innermost.

To see the flight, open the [live demo](demo/), choose **Film**, then **Open flight…**, and pick `first-flight.json`. The log has both files
in it, so the aircraft appears with its own size.

## 5. Add detail where it counts

Each line is worth more than the one below it, and each is optional:

1. **`[drag]`**, for any flight faster than a walk.
2. **The motor's electrical constants** and the battery's resistance, for power, endurance and sag. See
   [Motors, ESCs and the battery](configuration.md#motors-escs-and-the-battery).
3. **The blade's shape**, so that the rotor can fly at [every tier](models/rotor-tiers.md), climb and descend. See
   [Rotors and propellers](configuration.md#rotors-and-propellers).
4. **`[collision]`**, to stand on the ground, land and hit things; **`[crash]`**, to break.
5. **`[sensors]`**, for a flight with [ArduPilot](ardupilot.md) or [PX4](px4.md).
6. **`[visual]`**, for [how it looks](airframe-shapes.md). It changes nothing in a flight.
7. **`uncertainty`** next to a value, for [batches](models/batch.md) in which it varies.

## A fixed-wing aircraft

It has a `[fixed_wing]` table with the reference area, chord and span, the aerodynamic coefficients and the control surfaces
([Fixed-wing aircraft](configuration.md#fixed-wing-aircraft)). The coefficients are the hard part. They come from flight
tests, a wind tunnel or a vortex-lattice program, and a sign that is wrong makes an aircraft that cannot fly. Take the
[Aerosonde's file](https://github.com/MatthewK84/MJKPhysics/blob/main/airframes/aerosonde.toml) as a start, and check the
[signs of the control surfaces](conventions.md#42-control-surface-deflections). Then, before any flight:

```bash
mjk modes my-aircraft.toml 20
```

This finds the [steady flight](models/trim.md) at 20 m/s and the aircraft's [natural motions](models/modes.md). An aircraft
that anyone can fly has a short period that dies away within a second, and a spiral, if it grows at all, that takes many
seconds.

## Adding it to this repository

An airframe here has to be checkable. In one pull request:

1. **The file** in `airframes/`, with a source for every number and no warnings.
2. **Its page,** `mjk airframe airframes/<name>.toml > docs/src/airframes/<name>.md`, listed in `SUMMARY.md` and in
   [Airframes](airframes/README.md).
3. **A validation page** in `docs/src/validation/` that compares it with something it was not made from, such as a bench test
   or a hover time, and says where sources disagree.
4. **Tests** in `crates/mjk-sim/tests/`: that the page matches the file, and each comparison of the validation page.
   `crazyflie.rs` and `x500.rs` are examples.
5. **CI's list** of airframes in `.github/workflows/ci.yml`, which holds the WebAssembly build to the same page.

The [contributing guide](https://github.com/MatthewK84/MJKPhysics/blob/main/CONTRIBUTING.md) has the rest.
