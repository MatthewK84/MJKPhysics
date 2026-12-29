# Configuration files

Airframes and scenarios are written as TOML documents. This page covers the rules every
document follows, the airframe format, units and sources, and what error messages look like. The
scenario format has its own page, [Scenario files](scenarios.md).
[ADR 0006](adr/0006-errors-and-configuration.md) records why it works this way.

## Who reads the file

Engine crates do no I/O. A front end, such as the command-line tool or the browser viewer, reads
the file and passes its text to a loader together with a name for error messages, usually the file
path:

```rust,ignore
let loaded = mjk_sim::config::load_airframe("airframes/example-quadrotor.toml", &text)?;
```

Loading checks, in order:
1. TOML syntax.
2. The header: `schema_version`, then `kind`.
3. The shape of the document: required fields present, no unknown fields, values of the right
   type and length, and a unit on every number.
4. Each parameter: its unit is known and of the right quantity, its value and uncertainty are
   finite, and its source is in the file's bibliography. Then each value is converted to SI.
5. Physical plausibility of each value: a positive mass, a realizable inertia, a nonzero rotor
   axis, and so on.
6. The whole airframe: it can lift itself on its rotors unless it has wings, and its rotor disks
   do not overlap.

The first error found is returned. If none is found, the result holds:
- the airframe, in SI units;
- every parameter as written, for the airframe's generated page;
- the warnings, such as a number without a source.

## Rules

- **Every document starts with a header:**

  ```toml
  schema_version = 2
  kind = "airframe"
  ```

- **Unknown fields are errors.** A misspelled key such as `mas` is reported, never silently
  ignored.
- **Every number is a parameter**, a table `{ value, unit, source, uncertainty }`
  ([#18](https://github.com/MatthewK84/MJKPhysics/issues/18)):

  ```toml
  mass = { value = 350, unit = "g", source = "datasheet", uncertainty = 5 }
  ```

  - `unit` is required. A bare number, or a table without `unit`, is an error naming the field.
  - `source` is the key of an entry in the file's `[sources]`. A number without a source loads,
    with a warning.
  - `uncertainty` is optional, in the same unit as the value, and never negative.
- **Vectors and tensors are arrays** in body axes (FRD). Matrices are arrays of rows:
  `inertia.value[row][col]`.
- **Machine output is JSON**, written by front ends: run logs, for example
  ([Command-line tool](cli.md#run-logs)). Configuration types implement serde's `Serialize` for
  that purpose.

Units in Rust identifiers still follow the [conventions](conventions.md#7-units-numbers-and-time):
`mass_kg`, `kv_rad_s_v`. In a file, the unit is written next to the number instead, so a value
can be copied from a datasheet exactly as printed.

## Units

A unit is a product of symbols, each with an optional integer power, divided by others:

- `kg m^2` and `kg·m²` are the same unit;
- `rpm/V`, `N m s/rad` and `1/s` show the division;
- `1` is a pure number.

Symbols are separated by spaces, `·` or `*`. Powers are written `^2`, `^-1`, `²` or `³`. Each
field states the quantity it needs. A unit of another dimension is an error that names the
quantity and suggests units.

Only these symbols are known. There is no general prefix rule, so `min` is always a minute:

| Quantity | Symbols |
|---|---|
| Length | `m`, `cm`, `mm`, `km`, `in`, `ft` |
| Mass | `kg`, `g`, `lb`, `oz` |
| Time | `s`, `ms`, `us` or `µs`, `min`, `h` |
| Current | `A`, `mA` |
| Angle | `rad`, `deg`, `rev` |
| Angular rate, frequency | `rpm`; `Hz` |
| Force | `N`, `gf`, `kgf`, `lbf` |
| Pressure | `Pa`, `mbar` |
| Magnetic field | `T`, `uT` or `µT`, `nT` |
| Energy, power | `J`; `W` |
| Voltage | `V`, `mV` |
| Resistance | `ohm` or `Ω`, `mohm` |
| Charge | `Ah`, `mAh` |
| Voltage | `V`, `mV` |
| Capacitance | `F` |

**Each symbol's factor is its definition.**
- **Exact factors:** the inch (0.0254 m), the pound (0.453 592 37 kg) and standard gravity behind
  the gram-force (9.806 65 m/s²) are exact.
- **Rounded factors:** those involving π round once to double precision.

**Angle is its own dimension**, although SI counts it as dimensionless. That keeps an `rpm` from
being mistaken for a `Hz`, and it means a speed constant must be given per volt as an angular
rate (`rpm/V` or `rad/s/V`).

## Sources

`[sources.<key>]` tables form the file's bibliography, and parameters cite them by key:

```toml
[sources.datasheet]
title = "2212 920 KV motor datasheet"
author = "Example Motors"
year = 2024
url = "https://example.com/2212-datasheet.pdf"
note = "Table 2, at 11.1 V."
```

| Field | Rule |
|---|---|
| `title` | Required, not empty. |
| `author`, `url`, `doi`, `note` | Optional text. |
| `year` | Optional whole number. |

A parameter that cites a key with no entry is an error. An entry that no parameter cites gets a
warning.

## The airframe format

[`airframes/example-quadrotor.toml`](https://github.com/MatthewK84/MJKPhysics/blob/main/airframes/example-quadrotor.toml)
uses every multirotor table below except a propeller's `coefficients`, `table`, `polynomials` and
`flap`, a motor's `speed_map` and `[supply]`, and [its page](airframes/example-quadrotor.md) is what
`mjk airframe` generates from it. Required fields are in bold.

**Top level:**
- **`schema_version`**, **`kind`**: the header.
- **`name`**: not empty.
- **`mass`**: the mass properties.
- **`rotors`**: at least one.
- **The optional tables:** `sources`, `propellers`, `motors`, `escs`, `battery`, `supply`,
  `fixed_wing`, `drag`, `controller` and `visual`.

### Mass properties

Give either **`mass`**, **`cg`** and **`inertia`** directly, or a list of `[[mass.components]]`
built up by the parallel-axis theorem. Giving both is an error.

| Field | Quantity | Rule |
|---|---|---|
| `mass` | mass | Positive and finite. |
| `cg` | length, vector | Center of mass from the airframe's reference point. Finite. |
| `inertia` | moment of inertia, 3×3 | About the center of mass. Finite; symmetric to a relative tolerance of $`10^{-9}`$; positive definite; physically realizable. |

Each component:

| Field | Quantity | Rule |
|---|---|---|
| **`name`** | text | Not empty. |
| **`mass`** | mass | Positive. |
| **`position`** | length, vector | Its center from the reference point. |
| **`shape`** | `point`, `box` or `cylinder` | A box needs `size`; a cylinder needs `radius` and `length`, along its own z axis. A shape with fields of another shape is an error. |
| `size`, `radius`, `length` | length | Not negative. |
| `orientation` | angle, vector | Roll, pitch and yaw of the part's axes from body axes. |

"Physically realizable" means some mass distribution actually has this inertia. For a symmetric
tensor that holds exactly when the second-moment matrix $`\tfrac12\mathrm{tr}(\mathbf{J})\,\mathbf{I} - \mathbf{J}`$
is positive semidefinite. This is the matrix form of the triangle inequality on the principal
moments, $`J_1 + J_2 \ge J_3`$ (Wensing, Kim & Slotine, 2018). Both conditions are tested with
principal minors, so no eigen-decomposition is needed. A thin plate, with
$`J_3 = J_1 + J_2`$ exactly, is accepted. A rod with a zero principal moment is rejected, because it
makes the rotational dynamics singular.

### Rotors and propellers

Each `[[rotors]]` entry:

| Field | Quantity | Rule |
|---|---|---|
| **`name`** | text | Not empty. |
| **`position`** | length, vector | The hub, from the reference point. |
| **`axis`** | pure number, vector | The direction of thrust: up is `[0, 0, -1]`. Not zero; normalized when read. |
| **`spin`** | `cw` or `ccw` | Seen from the side the thrust points to. A `ccw` rotor's angular velocity points along `axis`. |
| **`propeller`** | key | An entry in `[propellers]`. |
| `motor`, `esc` | key | Entries in `[motors]` and `[escs]`. |

Each `[propellers.<key>]` entry:

| Field | Quantity | Rule |
|---|---|---|
| **`diameter`** | length | Positive. |
| `pitch` | length | Positive. |
| **`blades`** | count | Unit `1`; at least 1. |
| `max_thrust` | force | Largest static thrust with its motor. Positive. Required without wings. |
| `mass` | mass | Positive. |
| `inertia` | moment of inertia | About the spin axis. Positive. |
| `imbalance` | mass times length, `g mm` | Its mass times how far its center is from the axis, which [shakes the sensors](models/inertial-sensors.md#vibration). Positive; balanced if absent. Needs `schema_version = 2`. |
| `data` | text | Where its measured performance is, such as a UIUC propeller database entry. |
| `model` | text | The rotor model's tier: `coefficients`, `table`, `bemt` or `bemt-oblique`. See below. |
| `inflow` | text | How the air through the rotor follows its loads: `quasi-steady`, the default, or `dynamic`. See below. |
| `coefficients`, `table`, `polynomials`, `blade`, `flap` | tables | The data the rotor models use. See below. |

Two checks cover the whole airframe:
- **Thrust-to-weight.** Without wings, the rotors' summed `max_thrust`, divided by the weight at
  standard gravity, must exceed 1.
- **Rotor disks.** Two rotors whose hubs are at least the sum of their radii apart are clear.
  Closer than that:
  - **Parallel rotors** whose disk planes are more than 1 mm apart are stacked, as in a coaxial
    pair, and pass. In the same plane, their disks overlap, which is an error.
  - **Tilted rotors** are an error, because this version cannot verify their clearance.

### Rotor models

A propeller's `model` chooses its [fidelity tier](models/rotor-tiers.md); left out, the rotor has
no model until a run chooses one. Each tier needs data:
- **`bemt` and `bemt-oblique`** need the `blade`.
- **`coefficients`** uses the written `coefficients`; without them, it needs the `blade`, and
  tier 0 is generated from it at the hover calibration point.
- **`table`** uses the written `table` the same way, or the `blade`.
- **A `flap` hinge** needs the `blade`; only `bemt-oblique` flaps.
- **`inflow = "dynamic"`** needs the `blade`, and `bemt-oblique` if a `model` is named. The induced
  flow then lags the loads, as [states of the vehicle](models/vehicle.md#induced-flow).

A model without its data is an error naming the missing field. A run may choose another tier;
the [example quadrotor](airframes/example-quadrotor.md) names `bemt` and gives only the blade.

| Table | Field | Quantity | Rule |
|---|---|---|---|
| `[propellers.<key>.coefficients]` | **`thrust`** | thrust coefficient, such as `N s^2/rad^2` or `N/rpm^2` | $`k_T`$ of $`T = k_T\Omega^2`$. Positive. |
| | **`torque`** | torque coefficient, such as `N m s^2/rad^2` | $`k_Q`$ of $`Q = k_Q\Omega^2`$. Positive. |
| `[[propellers.<key>.table]]` | **`advance_ratio`** | pure number, `1` | $`J = V/(nD)`$, rising strictly from point to point. 2 to 64 points. |
| | **`thrust_coefficient`** | pure number, `1` | $`C_T = T/(\rho n^2 D^4)`$. |
| | **`power_coefficient`** | pure number, `1` | $`C_P = P/(\rho n^3 D^5)`$. |
| `[propellers.<key>.polynomials]` | **`thrust`** | pure numbers, four | $`C_T(J)`$: the constant term, then those of $`J`$, $`J^2`$ and $`J^3`$. The constant is positive. |
| | **`torque`** | pure numbers, four | $`C_Q(J)`$ of $`Q = C_Q\rho n^2 D^5`$, likewise. |
| `[propellers.<key>.blade]` | **`airfoil`** | text | A built-in airfoil, used at every station: `e63`. |
| `[[propellers.<key>.blade.stations]]` | **`radius_ratio`** | pure number, `1` | $`r/R`$, rising strictly within $`(0, 1]`$. 2 to 64 stations, root to tip. |
| | **`chord_ratio`** | pure number, `1` | $`c/R`$. Positive. |
| | **`twist`** | angle | The chord line's angle to the plane of rotation. |
| `[propellers.<key>.flap]` | **`lock_number`** | pure number, `1` | Of the equivalent hinge. Positive. |
| | **`frequency_ratio`** | pure number, `1` | Rotating flap frequency over rotor speed. At least 1. |

The blade is divided into 40 equal annuli with Prandtl's tip and root losses, as in the
[propeller model](models/propeller.md); the airfoil's polars come with MJKPhysics, with their
provenance.

### Motors, ESCs and the battery

A motor is described by its electrical constants, or by a time constant and either a top speed
or a map of speed against duty cycle, for airframes where only those are published. The [Motor and ESC](models/motor.md) page gives the
models that use them, and the [Battery](models/battery.md) page the battery's. Every
electrical parameter of the battery is per cell.

- **An electrical motor needs the inertia it turns:** the motor's `inertia`, its propeller's,
  or both. A rotor whose electrical motor has neither is refused, unless its propeller is given as
  `polynomials`: its steady speed needs no inertia.
- **Given both descriptions,** the electrical one is used.
- **A rotor without an ESC gets an ideal one:** no latency, no slew limit, active braking, and
  the motor's own `max_current`.
- **The current limit** is the smaller of the motor's and the ESC's `max_current`. It also bounds
  the thrust the [allocator](models/allocation.md) asks of the rotor.
- **An ESC's latency is rounded** to the nearest whole physics step at the run's rate, halves
  up.

| Table | Field | Quantity | Rule |
|---|---|---|---|
| `[motors.<key>]` | `kv` | speed constant, such as `rpm/V` | `kv`, `resistance` and `no_load_current` together, or `time_constant` with `max_speed` or `speed_map`, or both. All positive, but `no_load_current` may be zero. |
| | `back_emf` | back-EMF constant, such as `V s/rad` | In place of `kv`: one over it. Positive. |
| | `resistance` | resistance | |
| | `no_load_current` | current | |
| | `time_constant` | time | |
| | `max_speed` | angular rate, such as `rpm` | Speed at full duty: the time-constant tier's speed follows the duty cycle times this. Not with `speed_map`. |
| | `max_current` | current | Positive. |
| | `inertia` | moment of inertia | Rotor, about the spin axis. Positive. |
| | `mass` | mass | Positive. |
| `[[motors.<key>.speed_map]]` | **`duty`** | pure number, `1` | Duty cycle, rising strictly from exactly 0 at the first point to exactly 1 at the last. |
| | **`speed`** | angular rate, such as `rpm` | Steady speed at that duty cycle. Not negative, rising strictly. 2 to 12 points; the speed is linear between them. |
| `[escs.<key>]` | **`braking`** | `active` or `none` | What the motor does when the command drops. |
| | `latency` | time | Positive. |
| | `slew_rate` | rate, `1/s` | Fastest change, in full scale per second. Positive. |
| | `max_current` | current | Positive. |
| `[battery]` | **`cells`** | count | Cells in series. |
| | **`capacity`** | charge, such as `mAh` | Of one cell, so of the pack. Positive. |
| | `cell_resistance` | resistance | Series resistance $`R_0`$ of one cell. Positive. Left out, the cell has none. |
| | `rc_resistance` | resistance | Of one cell's RC pair. Positive; given with `rc_capacitance`. |
| | `rc_capacitance` | capacitance, `F` | Of one cell's RC pair. Positive; given with `rc_resistance`. |
| | `cutoff_voltage` | voltage | Per cell; below it the pack disconnects. Positive. Left out, no cutoff. |
| `[supply]` | **`voltage`** | voltage | A fixed voltage, whatever is drawn, in place of a battery. Positive. |
| `[[battery.ocv]]` | **`soc`** | pure number, `1` | State of charge, 0 empty to 1 full, rising strictly from point to point. |
| | **`voltage`** | voltage | Open-circuit voltage of one cell. Positive. 2 to 32 points. |

### Fixed-wing aircraft

An airframe with a `[fixed_wing]` table flies on its wings
([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)). It needs `schema_version = 2`. Its
rotors need not lift its weight. The [Aerosonde](airframes/aerosonde.md) and the
[Skywalker X8](airframes/skywalker-x8.md) are examples.

`[fixed_wing.reference]` makes the coefficients nondimensional: **`area`**, **`chord`** (the mean
aerodynamic chord) and **`span`**, all positive. An area less than half or more than twice the chord
times the span is refused, which catches a wrong unit.

**`[fixed_wing.aerodynamics]`** has a **`force_axes`** and one table per coefficient. Signs, axes and
nondimensional rates are those of the [conventions](conventions.md). Derivatives are per angle, such
as `1/rad` or `1/deg`, and so are the terms in a nondimensional rate. A term left out is zero.

- **`force_axes`** says in which axes the source gives lift, drag and side force. In `stability` axes
  they are turned from body axes by the angle of attack alone; in `wind` axes, by the angle of attack
  and the sideslip.

| Table | Fields | Rule |
|---|---|---|
| **`lift`**, **`pitch`** | **`zero`**, **`alpha`**, `pitch_rate`, **`elevator`** | Lift's `alpha` is positive. Pitch's `elevator` is negative. |
| **`side_force`**, **`roll`**, **`yaw`** | `zero`, **`beta`**, `roll_rate`, `yaw_rate`, `aileron`, `rudder` | Roll's `aileron` is given and positive. Yaw's `rudder` is not positive. |
| **`drag`** | **`zero`**, `alpha`, `beta`, `pitch_rate`, `elevator` | `zero` is positive. |
| | `alpha_squared`, `beta_squared`, `elevator_squared` | Per angle squared, such as `1/rad^2`. |
| | `lift`, `lift_squared`, `thrust` | Pure numbers: per lift coefficient, per its square, and per the propeller's $`C_T`$. |
| | `oswald_efficiency` | Pure number, positive. Adds the induced drag $`C_L^2/(\pi e A)`$ of the lift at that angle of attack, without its rate and elevator terms. |
| `stall` | **`angle`**, **`sharpness`** | The angle of attack at the middle of the change from linear lift to a flat plate's, below 90°, and how sharp it is, per angle. Both positive. Left out, lift stays linear. |

**Wings, tails and fins** are `[fixed_wing.wings.<key>]` tables, at least one. The coefficients carry
the aerodynamics; the wings say where the control surfaces are and how the airframe looks, so
nothing in them changes a flight.

| Table | Field | Quantity | Rule |
|---|---|---|---|
| `[fixed_wing.wings.<key>]` | **`position`** | length, vector | Leading edge of the root, from the reference point; of the right half, if mirrored. |
| | **`mirrored`** | `true` or `false` | Whether the left side has the same panels. |
| | **`airfoil`** | text | `naca` and four digits, such as `naca2412`, or a built-in airfoil: `e63`. |
| | **`root_chord`** | length | Positive. |
| | `incidence` | angle | Of the root, positive leading edge up. Within ±45°. |
| `[[fixed_wing.wings.<key>.panels]]` | **`length`** | length | Along the panel. Positive. 1 to 8 panels, root to tip, each starting where the last ends. |
| | **`tip_chord`** | length | At its outer end. Positive. |
| | `sweep` | angle | Of the leading edge, positive aft. Within ±80°. |
| | `dihedral` | angle | Positive with the outer end up; 90° for a fin. Within ±90°. |
| | `twist` | angle | Of the outer end over the inner end, positive leading edge up. Within ±45°. |

**Control surfaces** are `[[fixed_wing.control_surfaces]]` entries. The coefficients know an elevator,
an aileron and a rudder; a surface's `mix` says how far it moves for one of each. That covers elevons
(`[1, 1, 0]` on the left, `[1, -1, 0]` on the right) and V-tails. Some surface must move for the
elevator and for the aileron, and for the rudder if yaw's `rudder` is not zero.

| Table | Field | Quantity | Rule |
|---|---|---|---|
| `[[fixed_wing.control_surfaces]]` | **`name`** | text | Not empty. |
| | **`wing`** | key | An entry in `[fixed_wing.wings]`. |
| | `side` | `left` or `right` | Required on a mirrored wing, refused on another. |
| | **`inner`**, **`outer`** | pure number, `1` | Its ends, as fractions of the way from root to tip: 0 to 1, in order. |
| | **`chord_fraction`** | pure number, `1` | Its chord over the wing's. Above 0, at most 1. |
| | **`min_deflection`**, **`max_deflection`** | angle | Trailing edge down is positive, or left for an upright surface. Zero lies between them, and they differ. |
| | `max_rate` | angular rate | Positive. Left out, no limit. |
| | **`mix`** | pure number, vector | Its deflection for one of elevator, aileron and rudder. Not all zero. |
| | `servo` | key | An entry in `[fixed_wing.servos]`. Left out, the surface follows its command at once. |
| `[fixed_wing.servos.<key>]` | **`natural_frequency`** | angular rate | Undamped. Positive. |
| | **`damping`** | pure number, `1` | Damping ratio. Positive. |
| | `deadband` | angle | The largest error it leaves uncorrected. Positive. |
| | `backlash` | angle | Play between the servo and the surface, from stop to stop. Positive. |

The [aerodynamics](models/fixed-wing-aero.md) use the coefficients, and the
[actuators](models/actuators.md) the servos, limits and mixes, and the
[plant](models/fixed-wing-plant.md) the propeller's polynomials and the supply. A fixed-wing airframe
is flown from a [route file](scenarios.md#routes-for-fixed-wing-aircraft).

### Drag, controller and visual hints

These tables are stored and their units checked. The [body aerodynamics](models/body-aero.md)
([#24](https://github.com/MatthewK84/MJKPhysics/issues/24)) read the drag and the
[flight controllers](models/flight-control.md)
([#26](https://github.com/MatthewK84/MJKPhysics/issues/26),
[#27](https://github.com/MatthewK84/MJKPhysics/issues/27)) the controller. The viewer draws the
vehicle with `[visual]` ([Airframe shapes](airframe-shapes.md)); nothing in it changes a flight.

| Table | Field | Quantity | Rule |
|---|---|---|---|
| `[drag]` | **`area`** | area, vector | Drag coefficient times reference area along each body axis. Not negative. |
| | `center_of_pressure` | length, vector | Where the drag acts, from the reference point, body axes. Left out, the center of mass. |
| `[controller]` | **`kind`** | text | Which controller: `cascaded-pid` or `geometric-se3`. Not empty; a vehicle cannot be flown with another kind. |
| | `gains.<name>` | per gain | For kind `cascaded-pid`, one of the gains its [parameter table](models/flight-control.md#parameters) names, in acceleration units: `1/s` for a P gain or feedforward, `1/s^2` for an I gain, `1` for a D gain, a frequency, angle, angular rate or speed for the rest. For kind `geometric-se3`, one of the gains its [parameter table](models/flight-control.md#parameters-1) names: `1/s^2` for `position_k` and `attitude_k`, `1/s` for `velocity_k` and `rate_k`, an angle for `max_tilt`. Not negative; another name is refused. For another kind, any unit. |
| `[visual]` | `body_size` | length, vector | Positive. |
| | `body_position` | length, vector | The body's center from the reference point. Left out, there. |
| | `arm_width` | length | Positive. |
| | `frame_material` | text | `carbon-fiber`, `aluminum`, `circuit-board`, `foam`, `plastic` or `composite`. |
| | `color` | text | Of the body and arms: `#` and six hexadecimal digits. |
| | `motor_diameter`, `motor_height` | length | Positive. |
| | `battery_size` | length, vector | Positive. Needs `battery_position`. |
| | `battery_position` | length, vector | The battery's center from the reference point. Needs `battery_size`. |
| | `landing_gear` | text | `feet`, one under each motor, or `skids`. Needs `landing_gear_height`. |
| | `landing_gear_height` | length | From the underside of the body to the ground. Positive. Needs `landing_gear`. |
| `[visual.fuselages.<key>]` | `mirrored` | true or false | True if there is the same one on the left, such as a pair of booms. Left out, false. |
| `[[visual.fuselages.<key>.sections]]` | **`position`** | length, vector | The center of an elliptical cross-section, from the reference point; of the right one, if mirrored. 2 to 24 sections, each behind the one before. |
| | **`width`**, **`height`** | length | Of the cross-section. Positive. |
| `[visual]` | `model` | text | The name of a `.glb` file in `airframes/models/`, [drawn instead](airframe-shapes.md#a-model-instead) of all of the above. |

### Collision shapes

`[collision]` says what of the vehicle touches the [ground](scenarios.md#ground)
([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)). It needs `schema_version = 2`. The shapes are
simple ones around the parts, and need not match what is drawn; nothing in them adds mass or drag. An
airframe without the table flies as before and cannot be used over a ground.

| Table | Field | Quantity | Rule |
|---|---|---|---|
| `[collision]` | **`friction`** | pure number, `1` | The coefficient of friction. From 0 to 5. |
| | **`restitution`** | pure number, `1` | The share of the speed at which it is hit that it gives back. From 0 to 1. |
| `[[collision.parts]]` | **`name`** | text | Not empty. |
| | **`shape`** | text | `sphere`, `capsule`, a round bar with half a ball on each end, or `box`. |
| | **`position`** | length, vector | Its center from the reference point, body axes. |
| | `orientation` | angle, vector | Roll, pitch and yaw of its axes from the body's. Left out, aligned. |
| | `radius` | length | Of a sphere or capsule, which need it. Positive. |
| | `length` | length | Of a capsule along its z axis, between the centers of its ends. Positive. |
| | `size` | length, vector | Edge lengths of a box. Positive. |
| | `stiffness` | stiffness, `N/m` or `N/mm` | Of a part that gives way, such as a landing leg, at each point where it is touched. Positive. |
| | `damping` | damping constant, `N s/m` | The damper beside that spring. Positive. Each needs the other. |

### What breaks

`[crash]` says what comes off the vehicle in a [crash](models/crash.md)
([#60](https://github.com/MatthewK84/MJKPhysics/issues/60)). It needs `schema_version = 2` and a `[collision]`
table. Both tables in it are optional: without the first, the propellers touch nothing.

| Table | Field | Quantity | Rule |
|---|---|---|---|
| `[crash.propellers]` | **`mass`** | mass | Of one propeller. Positive. |
| | **`thickness`** | length | Of the disk that the turning blades are for what they touch. Positive. |
| | **`stiffness`** | stiffness, `N/m` or `N/mm` | Of the blades where something touches them. Positive. |
| | **`damping`** | damping constant, `N s/m` | The damper beside that spring. Positive. |
| | **`breaks_at`** | energy, `J` | The energy of the strikes that break one off. Positive. |
| `[crash.battery]` | **`mass`** | mass | Positive. |
| | **`position`** | length, vector | Its center from the reference point, body axes. |
| | **`size`** | length, vector | Its edge lengths along the body axes. Positive. |
| | **`holds`** | impulse, `N s` | The largest impulse that its strap gives it. Positive. |

- **The parts are in `[mass]` already.** The masses here say how much of it leaves. A file whose vehicle would not be
  a body without them is refused.
- **Every rotor needs an inertia,** from its motor or its propeller, which is what its strikes get their energy from.

### What it senses

`[sensors]` is what the vehicle carries: an accelerometer and a gyro
([#72](https://github.com/MatthewK84/MJKPhysics/issues/72)), and if it has them a satellite navigation
receiver, a barometer, an airspeed sensor, a magnetometer and a rangefinder
([#73](https://github.com/MatthewK84/MJKPhysics/issues/73)). It needs `schema_version = 2`. The sensors run only in a
[scenario](scenarios.md) with `sensors = true`, and never change a flight.

| Table | Field | Quantity | Rule |
|---|---|---|---|
| `[sensors]` | **`position`** | length, vector | Where the accelerometer is from the reference point, body axes. |
| `[sensors.accelerometer]` and `[sensors.gyro]` | **`random_walk`** | U | The white noise: its Allan deviation at 1 s, a data sheet's noise density divided by √2. Not negative. |
| | **`bias_instability`** | U | 1.5 times the level part of the Allan deviation. Not negative. |
| | **`rate_random_walk`** | U | The slow drift: its Allan deviation at 3 s. Not negative. |
| | **`turn_on_bias`** | U | Standard deviation of the bias drawn at each start. Not negative. |
| | **`scale_error`** | pure number, `1` | Standard deviation of each axis's scale error. From 0 to 0.1. |
| | **`misalignment`** | angle | Standard deviation of the angles by which each axis leans to the others. From 0 to 0.1 rad. |
| | **`range`** | U | The largest reading. Positive. |
| | **`resolution`** | U | The step between two readings; 0 for none. |
| | **`bandwidth`** | frequency | Where the filter ahead of the sampling passes half the power. Positive, below 500 Hz. |
| `[sensors.gnss]` | **`rate`** | frequency | Fixes a second: a whole number that divides 1000, at most 50. |
| | **`latency`** | time | How long after the moment it is for a fix comes out. From 0 to 2 s. |
| | **`horizontal_error`**, **`vertical_error`** | length | Standard deviation of the position error north, and that east; and of that down. Not negative. |
| | **`correlation_time`** | time | How long the position error remembers. Positive. |
| | **`velocity_error`** | speed | Standard deviation of the velocity error along each axis. Not negative. |
| | `dropout_share`, `dropout_length` | pure number, time | The share of the time without a fix, from 0 to 0.5, 0 if absent; and how long that lasts on average, at least one fix. |
| `[sensors.barometer]`, `[sensors.airspeed]` and `[sensors.rangefinder]` | **`rate`** | frequency | Readings a second: a whole number that divides 1000. |
| | **`noise`** | pressure, length | Standard deviation of a reading's own error. Not negative. |
| | **`drift`** | pressure, length | Standard deviation of how far the bias walks in 1 s. Not negative. |
| | **`turn_on_bias`** | pressure, length | Standard deviation of the bias drawn at each start. Not negative. |
| | **`resolution`** | pressure, length | The step between two readings; 0 for none. |
| `[sensors.barometer]` | `airflow_error`, `downwash_error` | pure number, `1` | The share of the dynamic pressure of the wind of flight, and of the rotors' downwash, that its opening feels. From -2 to 2; 0 if absent. |
| `[sensors.airspeed]` and `[sensors.rangefinder]` | **`scale_error`** | pure number, `1` | Standard deviation of the scale error drawn at each start. From 0 to 0.1. |
| `[sensors.airspeed]` | **`range`** | pressure | The largest reading. Positive. |
| | `position_error` | pure number, `1` | By which share of the dynamic pressure its opening for the pressure at rest is off. From -2 to 2; 0 if absent. |
| `[sensors.rangefinder]` | **`shortest_range`**, **`longest_range`** | length | The distances between which it reads. Not negative, the longest beyond the shortest. |
| | `position_x`, `position_y`, `position_z` | length | Where it is from the reference point, body axes; each 0 if absent. It looks along the body's down axis. |
| `[sensors.magnetometer]` | **`rate`** | frequency | Readings a second: a whole number that divides 1000. |
| | **`noise`**, **`drift`** | magnetic field | Standard deviation along each axis of a reading's own error, and of how far the bias walks in 1 s. Not negative. |
| | **`hard_iron`** | magnetic field | Standard deviation along each axis of the field that the vehicle's magnetized parts add, drawn at each start. Not negative. |
| | **`soft_iron`** | pure number, `1` | Standard deviation of each of the six numbers by which its iron bends the earth's field, drawn at each start. From 0 to 0.1. |
| | **`range`** | magnetic field | The largest reading along an axis. Positive. |
| | **`resolution`** | magnetic field | The step between two readings; 0 for none. |
| | `current_effect_x`, `current_effect_y`, `current_effect_z` | magnetic field by a current, `uT/A` | What each ampere from the battery adds along each axis of the body; each 0 if absent. |

U is an acceleration, such as `m/s^2`, for the accelerometer, and an angular rate, such as `deg/s`, for the gyro.
[Inertial sensors](models/inertial-sensors.md) and
[Navigation sensors](models/navigation-sensors.md) have the equations.

## Warnings

A file with warnings still loads. `mjk airframe` prints each warning to standard error, and the
generated page lists them. A warning is given for:
- a number without a source;
- a source that no parameter cites;
- a propeller, motor or ESC that no rotor uses;
- a servo that no control surface uses.

## Error messages

Every error reads `document: field: reason` and names the exact field, using the same path
syntax as the file. A key that is not a bare TOML key is quoted, as in
`propellers."10x4.7".diameter`. These are real messages from the test fixtures in
`crates/mjk-sim/tests/fixtures/airframe/`:

```text
example.toml: (document): invalid TOML: invalid basic string, expected `"` (line 4, column 26)
example.toml: schema_version: missing; documents start with `schema_version = 2`
example.toml: schema_version: this file uses schema version 3, but this build reads versions 1 to 2; update MJKPhysics
example.toml: kind: expected "airframe" for this loader; found "scenario"
example.toml: mass.mas: unknown field `mas`, expected one of `mass`, `cg`, `inertia`, `components` (line 10, column 1)
example.toml: mass: missing `inertia`: give mass, cg and inertia, or [[mass.components]]
example.toml: mass.mass: missing `unit`: every number in an airframe file carries one, as in { value = 1.2, unit = "kg", source = "maker" } (line 10, column 8)
example.toml: mass.mass.unit: `m` is not a mass; use a unit such as kg or g
example.toml: mass.mass.unit: unknown unit `stone`
example.toml: mass.mass.source: no entry `manual` in [sources]
example.toml: mass.mass.value: invalid type: string "heavy", expected f64 (line 10, column 18)
example.toml: mass.inertia.value[2]: invalid length 2, expected an array of length 3 (line 17, column 3)
example.toml: mass.mass.value: must be a positive, finite mass in kilograms; found -1.5
example.toml: mass.cg.value[1]: must be finite; found NaN
example.toml: mass.inertia.value[0][1]: not symmetric: [0][1] = 0.001 but [1][0] = 0
example.toml: mass.inertia.value: principal moments violate the triangle inequality, so no rigid body has this inertia (½·tr(J)·I − J has a principal minor of -5.500e-3)
example.toml: rotors: thrust-to-weight is 0.666667: the rotors' 9.80665 N of maximum thrust cannot lift 14.71 N
example.toml: rotors[1]: its disk overlaps rotors[0]'s: their hubs are 0.21 m apart, less than the 0.254 m their radii add up to
```

And the warning for a number without a source:

```text
warning: example.toml: mass.mass: no source
```

## Versions and migration

`schema_version` is the format version of the document. A file newer than the build is refused
with a request to update MJKPhysics. A file older than the oldest supported version is refused
with a pointer to this section.

Airframes are at version 2, scenarios and routes at version 1. Until v0.1.0
([#85](https://github.com/MatthewK84/MJKPhysics/issues/85)), the formats may change as they grow,
and files that no longer fit fail with a clear error.
- **Airframe version 2** ([#43](https://github.com/MatthewK84/MJKPhysics/issues/43)) added
  `[fixed_wing]`, `[supply]`, a propeller's `polynomials` and a motor's `back_emf`;
  [#57](https://github.com/MatthewK84/MJKPhysics/issues/57) added `[collision]`,
  [#60](https://github.com/MatthewK84/MJKPhysics/issues/60) `[crash]`, and
  [#72](https://github.com/MatthewK84/MJKPhysics/issues/72) `[sensors]` and a propeller's `imbalance`. Version 1 files
  load as before and mean the same; one that uses any of these is asked for `schema_version = 2`.
  To move a file to version 2, change the number.
- **#18 used that latitude:** it replaced the first slice's bare SI fields, such as `mass_kg`,
  with parameter tables carrying units and sources.
- **From v0.1.0 on,** any change that breaks existing files bumps the version and adds a migration
  note here.

## References

- P. M. Wensing, S. Kim, J.-J. E. Slotine, "Linear matrix inequalities for physically consistent
  inertial parameter identification: a statistical perspective on the mass distribution,"
  *IEEE Robotics and Automation Letters*, 2018.
