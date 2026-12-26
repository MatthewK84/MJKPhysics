# Vehicle plant

- **Issues:** [#114](https://github.com/MatthewK84/MJKPhysics/issues/114),
  [#109](https://github.com/MatthewK84/MJKPhysics/issues/109),
  [#54](https://github.com/MatthewK84/MJKPhysics/issues/54)
- **Code:** `mjk_sim::flight::plant::{VehiclePlant, PlantState, PlantTangent, OpenLoop}`,
  `mjk_sim::rotor_inflow::{RotorInflow, VehicleInflow}`,
  `mjk_sim::config::{InflowKind, RotorChoice, Wind}`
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
- **The air through the rotors may lag.** With
  [dynamic inflow](rotor-oblique.md#dynamic-inflow-against-the-quasi-steady-solve-and-the-theory)
  chosen, the induced flow of every rotor joins the state. Without it, the rotors' flow follows
  their loads at once and the state is the same as before.

The ESC duty cycles are the inputs. A model sets them between steps after passing its commands
through each ESC's delay line and slew limit ([Eq. (MOT-9)](motor.md)). `OpenLoop` is the
simplest such model: it holds fixed commands. The flight controller
([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)) is the other.

## Assumptions

1. **Rotors turn about fixed axes in the body.** A rotor's inertia about its own spin axis is
   carried separately. Its inertia across that axis is part of the airframe's mass properties.
2. **Air of fixed properties.** The plant is built with one `Air`, sea level by default, that does
   not change with altitude. It is still unless the plant is given [wind](wind.md), which is held
   over each step of 1 ms.
3. **Standard gravity** acts at the center of mass.
4. **The ESCs are lossless** ([Eq. (MOT-10)](motor.md)). A lag-tier motor has no electrical
   model, so it draws no current, and no inertia, so it gives no spin-up reaction.
5. **No ground.** Contact arrives with
   [#55](https://github.com/MatthewK84/MJKPhysics/issues/55). Until then a vehicle that reaches
   the ground keeps falling.
6. **The rotors' wakes do not meet.** Each rotor with dynamic inflow has its own three states.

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

### Induced flow

Rotor $`i`$ with dynamic inflow adds three numbers to VEH-1: a uniform flow $`v_{0,i}`$ down
through its disk, and the flow's gradient across the disk, a vector $`\mathbf g_i`$ in body axes.
At the fraction $`r/R`$ of the radius in the direction $`\hat{\boldsymbol\rho}`$ from the hub, the
gradient adds

```math
\Delta v_i = \frac{r}{R}\,\mathbf g_i \cdot \hat{\boldsymbol\rho}
\qquad\text{(VEH-6)}
```

to the uniform part of [Eq. (ROTF-16)](rotor-oblique.md). The rotor model works with a sine and a
cosine part instead, about axes that turn with the hub's motion: $`\hat{\mathbf x}`$ along the
motion in the disk plane and $`\hat{\mathbf y} = \mathbf a_i \times \hat{\mathbf x}`$. With the
azimuth measured from the back of the disk in the direction of rotation, they are

```math
v_{s,i} = -s_i\,\mathbf g_i \cdot \hat{\mathbf y}, \qquad
v_{c,i} = -\mathbf g_i \cdot \hat{\mathbf x}
\qquad\text{(VEH-7)}
```

A hub with no motion in the disk plane has no such direction, and any axes in the plane give the
same loads. The rates $`\dot v_{0,i}`$, $`\dot v_{s,i}`$ and $`\dot v_{c,i}`$ come from
[Eq. (ROTF-15)](rotor-oblique.md) at the loads this flow gives, and go back the same way:

```math
\dot{\mathbf g}_i = -\dot v_{c,i}\,\hat{\mathbf x} - s_i\,\dot v_{s,i}\,\hat{\mathbf y}
\qquad\text{(VEH-8)}
```

A stopped rotor carries no loads, and its flow dies away.

### Wind

The loads depend on the motion through the air, not over the ground. A point $`\mathbf r`$ from the
center of mass, body axes, that moves at $`\mathbf v^B`$ over the ground meets the
[wind at its own place](wind.md), $`\mathbf w^W(\mathbf r)`$, Eq. (WIND-22):

```math
\mathbf v_a^B = \mathbf v^B - \mathbf{R}_{WB}^T\,\mathbf w^W(\mathbf{R}_{WB}\,\mathbf r)
\qquad\text{(VEH-9)}
```

Every hub takes this in place of its velocity in [Eq. (BODY-6)](body-aero.md#rotor-loads-on-the-body), and
the body's drag takes it at its center of pressure.

A vehicle that holds its place in a steady wind of speed $`W`$ tilts until its thrust balances its
weight and its drag. If its rotors push along their axes only, the forces across the thrust are the
drag along that body axis, $`\tfrac12\rho (C_D A) W^2 \cos\theta`$, and the weight's part,
$`m g \sin\theta`$:

```math
\tan\theta = \frac{\rho\,(C_D A)\,W^2}{2\,m\,g}
\qquad\text{(VEH-10)}
```

## Validity range

The plant inherits the validity range of each part:
- the [rotor tier](rotor-tiers.md) in use;
- the [motor](motor.md) and [battery](battery.md) models;
- the [body drag and ground effect](body-aero.md).

Beyond the assumptions above, its one limit is that dynamic inflow needs a physics rate of at least
1000 Hz.

## Parameters

Everything comes from the airframe file:
- mass properties;
- rotor geometry, spins, propellers, their tier and their
  [inflow](../configuration.md#rotor-models);
- motors, ESCs and the battery;
- body drag.

A [scenario](../scenarios.md) may choose the tier and the inflow instead, and gives the wind.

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
- **The induced flow is stored in m/s and in body axes.** The rotor model's own states are relative
  to the tip speed and to the direction of flight. Both change from step to step, and neither exists
  when a rotor stops or the vehicle hovers.
- **Only tier 3 takes dynamic inflow,** as it needs blades and the wind across the disk. Any other
  tier is refused, not replaced.
- **The physics rate must be at least 1000 Hz.** The flow answers in as little as a millisecond, and
  faster in faster flight. At 1000 Hz a test settles it at 25 m/s; a lower rate is refused.
- **A flight starts with a hover's flow** through every rotor, not still air, so it starts without a
  transient.
- **The fingerprint** of a run includes the induced flow only when it is a state, so runs without it
  keep theirs.
- **The wind is found once a tick**, at the vehicle's height and speed, and every rotor asks the same
  sample for the wind at its hub. The controllers are not told of it: they see its effect, as a real
  flight controller does.
- **Turbulence is averaged over the vehicle**, taken as twice as wide as its farthest blade tip is from
  its center of mass.
- **A flight in wind starts in still air's hover**: level, at rest and with the wind there from the first
  tick, so it drifts a little until the controller leans it into the wind.
- **Still air costs nothing.** Without a wind the plant takes the same path as before, bit for bit, and
  its fingerprint is unchanged. The states of the turbulence's filters join the fingerprint.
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

`crates/mjk-sim/tests/rotor_inflow.rs` covers dynamic inflow:

- **Hover.** The trimmed hover's force and torques are within 1% of tier 3's, and it holds its place.
- **Direction.** Turning the flight and the flow by 90° turns the loads and the rates with them to
  $`10^{-12}`$ N. With no motion in the disk plane they are the limit of a creeping motion in any
  direction, for a rotor facing up and one facing forward.
- **Spin.** In forward flight the flow settles stronger toward the back of the disk, and the other
  spin's is its mirror image to $`10^{-9}`$ m/s.
- **Stopped rotor.** Its flow dies away and it pushes on nothing.
- **Step size.** Steps of 1 ms settle the flow at 25 m/s across the disk, 12 m/s up, and both at
  once.
- **Fingerprint.** Without the states a plant hashes as its body and power alone. With them, a change
  of $`10^{-9}`$ m/s in any part of the flow changes it.
- **Memory.** 100 steps of the controlled example allocate nothing.
- **Refusals.** Another tier, missing blades and a rate below 1000 Hz are each refused by name.

`crates/mjk-sim/tests/wind_flight.rs` covers wind:

- **Only the motion through the air counts.** At every tier, a tilted and turning vehicle in a wind of
  7 m/s has the loads of one flying against still air at that speed, to $`10^{-12}`$ N.
- **Each rotor's own place.** In air that turns with the vehicle, every rotor's force is that of a vehicle
  that does not turn.
- **Drag balance.** The example quadrotor holds its position at tier 0 in steady winds of 5, 10 and 15 m/s.
  After 40 s it stands within 1 cm of its place at the tilt of VEH-10, to 0.1%: 1.0°, 3.9° and 8.7°.
- **Still air.** A wind of zero gives still air's flight and fingerprint. Turbulence of zero strength
  gives the same flight with another fingerprint.
- **Refusal.** A vehicle narrower than the turbulence model's 0.1 m is refused by name.

The Holybro X500 V2 also passes its [hover scenario](https://github.com/MatthewK84/MJKPhysics/blob/main/scenarios/x500-hover.toml) with
`rotor_inflow = "dynamic"`, and the WebAssembly build replays the native run bit for bit; this was
done once by hand, not in CI.

The [mission of the rotor-tiers page](rotor-tiers.md#one-mission-at-every-tier) flies it whole,
braking included.

## Limitations

- **The held flow is not a model of braking.** When air comes up through a rotor, its wake is held at
  a small downward flow and flagged. That keeps the vehicle flying, but it does not predict what a
  real one would do.
- **No data for the lag.** Dynamic inflow is compared with theory and with tier 3's quasi-steady
  solve, not with a flight test or a measured rotor of this size.
- **Rotor inertia across its axis** is lumped into the body's mass properties; only the inertia
  about the spin axis is carried apart.
- **The air does not change with altitude**, though the wind does.
- **A hovering vehicle is outside the turbulence model's range.** It assumes flight well above the gusts'
  own speed, so what a multirotor holding its place meets is plausible, not validated
  ([Wind and turbulence](wind.md#validity-range)).
- **The tilt in wind is checked against theory, not a flight test.** With tier 3's rotors the tilt is
  larger than VEH-10's, as they are pushed back too.
- **No ground contact** before [#55](https://github.com/MatthewK84/MJKPhysics/issues/55).
- **Lag-tier motors** give no spin-up reaction.

## References

- S. Bouabdallah, P. Murrieri and R. Siegwart, "Design and control of an indoor micro
  quadrotor," *Proc. IEEE International Conference on Robotics and Automation*, 2004: the rotor
  inertia's reaction and gyroscopic moments on the body.
- R. Mahony, V. Kumar and P. Corke, "Multirotor aerial vehicles: modeling, estimation, and
  control of quadrotor," *IEEE Robotics & Automation Magazine* 19(3), 20–32, 2012: rotor
  reaction and gyroscopic moments.
