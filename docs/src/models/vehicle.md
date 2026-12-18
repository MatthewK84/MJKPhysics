# Vehicle plant

- **Issue:** [#114](https://github.com/MatthewK84/MJKPhysics/issues/114)
- **Code:** `mjk_sim::flight::plant::{VehiclePlant, PlantState, PlantTangent, OpenLoop}`
- **Equation prefix:** `VEH`

## Summary

The plant joins a multirotor's parts into one system that the [world loop](../architecture.md)
advances: the rigid body, the battery, and the speed of every rotor. Each part already has its own
page. This page covers how they are coupled.

- **One state, one step.** The body, the battery and the rotor speeds are one set of coordinates.
  Every integrator advances all of them together, including the
  [Lie-group method](integrators.md).
- **Each motor is loaded by its own rotor.** Every integrator stage finds the rotor's torque at
  that stage's speed and inflow, so a climb, a dive or a turn speeds up or slows down the rotors.
- **The body feels the motors.** Besides each rotor's thrust and torque
  ([Eq. (BODY-7)](body-aero.md#rotor-loads-on-the-body)), it feels the reaction to spinning a
  rotor up or down and each rotor's gyroscopic moment.
- **The battery carries all of it** through its bus ([Eqs. (BAT-6) and (BAT-7)](battery.md)).
  Its voltage sags with the current the motors draw.

The ESC duty cycles are the inputs. A model sets them between steps after passing its commands
through each ESC's delay line and slew limit ([Eq. (MOT-9)](motor.md)). `OpenLoop` is the
simplest such model: it holds fixed commands. The flight controller
([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)) is the other.

## Assumptions

1. **Rotors turn about fixed axes in the body.** A rotor's inertia about its own spin axis is
   carried separately. Its inertia across that axis is part of the airframe's mass properties.
2. **Still air of fixed properties.** The plant is built with one `Air`, sea level by default.
   It does not change with altitude, and there is no wind.
3. **Standard gravity** acts at the center of mass.
4. **The ESCs are lossless** ([Eq. (MOT-10)](motor.md)). A lag-tier motor has no electrical
   model, so it draws no current, and no inertia, so it gives no spin-up reaction.
5. **No ground.** Contact arrives with
   [#55](https://github.com/MatthewK84/MJKPhysics/issues/55). Until then a vehicle that reaches
   the ground keeps falling.

## Equations

### State

For a vehicle with $`n`$ rotors:

```math
\mathbf y = \left(\mathbf p,\ \mathbf v,\ q,\ \boldsymbol\omega,\ Q_{\text{drawn}},\ v_{RC},\
\Omega_1, \ldots, \Omega_n\right)
\qquad\text{(VEH-1)}
```

The state holds:
- the rigid body's position, velocity, attitude and body rates ([Eq. (RB-1)](rigid-body.md));
- the charge drawn from the battery and the voltage across its RC pair ([Eq. (BAT-3)](battery.md));
- each rotor's speed.

The chart of the Lie-group method acts on the attitude, as in
[Eq. (INT-6)](integrators.md). The battery and the rotor speeds are added as vectors.

### Rotor speed

Rotor $`i`$ has duty cycle $`d_i`$ on a bus at $`V_{\text{bus}}`$. Its motor's torque
$`\tau_{m,i}`$ ([Eqs. (MOT-1) to (MOT-4)](motor.md)) works against its own aerodynamic torque
$`Q_i`$. That torque is found at the rotor's speed and at the wind its hub meets
([Eq. (BODY-6)](body-aero.md#rotor-loads-on-the-body)):

```math
J_{r,i}\,\dot\Omega_i = \tau_{m,i}\!\left(\Omega_i,\ d_i V_{\text{bus}}\right)
  - Q_i\!\left(\Omega_i,\ \mathbf v_{\text{hub},i}\right)
\qquad\text{(VEH-2)}
```

$`J_{r,i}`$ is the inertia of the motor's rotor and the propeller together. The bus voltage is
solved for the same state, from every motor's current.

### Moment on the body

Rotor $`i`$ has unit thrust axis $`\mathbf a_i`$ in body axes. It spins with sense
$`s_i = +1`$ counterclockwise about $`\mathbf a_i`$ (seen from the thrust side) and $`-1`$
clockwise, so its angular momentum about its axis is $`\mathbf h_i = s_i J_{r,i}\Omega_i\,\mathbf a_i`$.
The body turns each rotor's angular momentum with it, and spins it up through the motor's
torque, so it feels the opposite of both:

```math
\mathbf M = \sum_i \mathbf M_{\text{rotor},i} + \mathbf M_{\text{drag}}
  - \sum_i \left( s_i J_{r,i}\,\dot\Omega_i\,\mathbf a_i
  + \boldsymbol\omega \times \mathbf h_i \right)
\qquad\text{(VEH-3)}
```

$`\mathbf M_{\text{rotor},i}`$ already holds the steady reaction $`-s_i Q_i\,\mathbf a_i`$
([Eq. (BODY-7)](body-aero.md#rotor-loads-on-the-body)), so the motor's whole torque
$`Q_i + J_{r,i}\dot\Omega_i`$ comes back on the body.

### Force on the body

```math
\mathbf F_W = R_{WB}\left(\sum_i \mathbf F_{\text{rotor},i} + \mathbf F_{\text{drag}}\right)
  + m\,\mathbf g
\qquad\text{(VEH-4)}
```

### Angular momentum

With no moment from outside, the angular momentum of the body and its rotors together about the
center of mass is constant in world axes:

```math
\mathbf H_W = R_{WB}\left(J\,\boldsymbol\omega + \sum_i \mathbf h_i\right)
\qquad\text{(VEH-5)}
```

VEH-3 is what keeps it constant: the body's own Euler equation plus the rotors' terms is
$`\dot{\mathbf H} = \mathbf 0`$. The tests use it as a check.

## Validity range

The plant inherits the validity range of each part:
- the [rotor tier](rotor-tiers.md) in use;
- the [motor](motor.md) and [battery](battery.md) models;
- the [body drag and ground effect](body-aero.md).

It has no limits of its own beyond the assumptions above.

## Parameters

Everything comes from the airframe file:
- mass properties;
- rotor geometry, spins, propellers and their tier;
- motors, ESCs and the battery;
- body drag.

The rotor count is a compile-time constant of the plant, so its arrays need no heap. An airframe
with a different count is refused, as is one without a battery or with a rotor that has no motor.

## Implementation notes

- **One stage, one solve.** Each stage evaluates the rotor loads first, then the bus, then each
  motor's acceleration, which also gives VEH-3's spin-up term in the same pass.
- **No allocation in a step.** Fixed-size arrays hold the rotors and speeds. The ESC delay lines
  are allocated once, when the model starts.
- **A load that cannot be found makes the stage NaN**, as in the rigid-body system. An example is
  a negative rotor speed. The NaN carries into the state, where it is seen, and is not replaced
  by a guess.
- **The power system's own load torque is unused.** Its bus solve is reused. Each motor's load is
  its rotor's torque at the stage's inflow.

## Validation

`crates/mjk-sim/tests/plant.rs` covers the example quadrotor at tier 0 with its DC motors and
battery:

- **Hover holds.** At the [allocator's](allocation.md) hover duty cycles, with the battery's RC
  pair at its hover voltage, every rate starts within $`10^{-5}`$ of zero. Over 2 s:
  - the vehicle sinks by under a centimeter, as the pack gives up about 14 A·s and its voltage
    falls;
  - it does not move sideways, turn or tilt, to $`10^{-12}`$.
- **Motors off.** It falls at the speed and distance of the quadratic-drag closed form,
  [Eqs. (BODY-9) and (BODY-10)](body-aero.md), to $`10^{-9}`$ after 1 s. Its rotors and battery
  stay at rest.
- **Yaw.** Raising the duty of the two counterclockwise rotors by 5% yaws the body clockwise seen
  from above, a positive yaw rate, with no roll or pitch.
- **Angular momentum.** In air $`10^{-300}`$ as dense as a kilogram per cubic meter, at tier 1
  (which scales with density), the motors spin up and down unevenly while the body tumbles.
  VEH-5 stays constant to $`10^{-12}`$ of its size over 0.5 s. This checks the spin-up and
  gyroscopic terms of VEH-3 together.
- **Charge.** Over 1 s of hover, the charge drawn equals the trapezoidal integral of the bus
  current to $`10^{-9}`$.
- **Determinism.** Two runs with the same commands give the same state hash and the same state
  to the bit. The same vehicle a meter higher hashes differently, and so does one whose pack has
  cut off.
- **Integrators agree.** Classical RK4, which steps the quaternion directly, and RKMK4 fly the same
  uneven commands for 0.3 s to $`10^{-9}`$ in attitude and position.
- **Cutoff.** With the cutoff set above the pack's voltage, the pack disconnects after the first
  step and the bus carries nothing.
- **Refusals.** A wrong rotor count, a missing battery and a rotor without a motor are each
  refused by name.

## Limitations

- **Rotor inertia across its axis** is lumped into the body's mass properties; only the inertia
  about the spin axis is carried apart.
- **The air does not change with altitude**, and there is no wind before
  [#53](https://github.com/MatthewK84/MJKPhysics/issues/53).
- **No ground contact** before [#55](https://github.com/MatthewK84/MJKPhysics/issues/55).
- **Lag-tier motors** give no spin-up reaction.

## References

- S. Bouabdallah, P. Murrieri and R. Siegwart, "Design and control of an indoor micro
  quadrotor," *Proc. IEEE International Conference on Robotics and Automation*, 2004: the rotor
  inertia's reaction and gyroscopic moments on the body.
- R. Mahony, V. Kumar and P. Corke, "Multirotor aerial vehicles: modeling, estimation, and
  control of quadrotor," *IEEE Robotics & Automation Magazine* 19(3), 20–32, 2012: rotor
  reaction and gyroscopic moments.
