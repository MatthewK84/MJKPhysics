# Body aerodynamics and ground effect

- **Issue:** [#24](https://github.com/MatthewK84/MJKPhysics/issues/24)
- **Code:** `mjk_aero::body::{ParasiteDrag, ground_effect, hover_induced_m_s}`,
  `mjk_sim::vehicle::Multirotor`, `mjk_sim::validation::body_aero`
- **Equation prefix:** `BODY`

## Summary

A multirotor's aerodynamic loads are its rotors' loads, placed on the body at their hubs, plus
the drag of the airframe itself. This page covers three pieces:

- **Parasite drag:** a drag area $`C_D A`$ along each body axis, acting at a center of pressure,
  so an offset from the center of mass gives a moment.
- **Ground effect:** near the ground a rotor gives more thrust at the same speed. Cheeseman and
  Bennett's ratio covers hover and forward flight.
- **Rotor loads on the body:** each rotor's thrust, H-force, side force, hub moments and torque
  reaction, from the [rotor tier](rotor-tiers.md) its airframe names, moved from rotor axes to
  body axes and summed about the center of mass.

`Multirotor::loads(state, speeds, air)` is a pure function of the rigid-body state, the rotor
speeds and the air. It leaves gravity to the caller. The motors and the battery are the
[plant's](vehicle.md), and the [flight controller](flight-control.md) chooses the rotor speeds.

## Assumptions

1. **The air is the same all over the body.** The drag uses the velocity of the center of mass through
   the air, so [wind](wind.md) counts. It ignores the rotation of the body, so a center of pressure
   away from the center of mass sees the same airspeed.
2. **Drag along each body axis is independent:** the drag along an axis is quadratic in the
   speed and proportional to that axis's velocity component, Eq. (BODY-1).
3. **Flat ground at Down = 0** in world axes. The height of a rotor is the height of its hub.
4. **Ground effect scales thrust only,** at the same rotor speed. The torque and the in-plane
   forces are those of the rotor away from the ground.
5. **The forward-flight term uses the rotor's edgewise speed** over its hover induced velocity,
   computed from its present thrust by momentum theory, Eq. (BODY-5).
6. **A stopped rotor carries nothing.** A rotor speed of exactly zero gives no loads and no ground
   effect. A negative speed is refused, as for every rotor tier.

## Equations

### Parasite drag

With the velocity of the center of mass in body axes $`\mathbf v_b = R_{bw}\,\mathbf v_w`$, its
speed $`V = |\mathbf v_b|`$ and drag areas $`(C_D A)_i`$ along the three body axes:

```math
F_{D,i} = -\tfrac12\,\rho\,(C_D A)_i\,V\,v_{b,i}, \qquad i \in \{x, y, z\}
\qquad\text{(BODY-1)}
```

The drag acts at the center of pressure $`\mathbf r_{cp}`$, measured from the center of mass in
body axes:

```math
\mathbf M_D = \mathbf r_{cp} \times \mathbf F_D
\qquad\text{(BODY-2)}
```

### Ground effect

Cheeseman and Bennett model the ground as an image source under the rotor. For a rotor of radius
$`R`$ at height $`z`$, moving edgewise at $`V`$ with induced velocity $`v_i`$, the thrust near the
ground over the thrust far from it at the same rotor speed is

```math
\frac{T_{\mathrm{IGE}}}{T_{\mathrm{OGE}}}
= \frac{1}{1 - \left(\dfrac{R}{4z}\right)^2 \dfrac{v_i^2}{v_i^2 + V^2}}
= \frac{1}{1 - \left(\dfrac{R}{4z}\right)^2 \dfrac{1}{1 + (V/v_i)^2}}
\qquad\text{(BODY-3)}
```

In hover this is $`1/(1 - (R/4z)^2)`$; it grows to $`4/3`$ at half a radius, and forward speed
weakens it. Below half a radius the expression is no longer a good model, so the height is held
there and the result is flagged:

```math
z_{\mathrm{eff}} = \max\!\left(z,\ \tfrac12 R\right), \qquad
\text{below range} \iff z < \tfrac12 R
\qquad\text{(BODY-4)}
```

A rotor whose axis is tilted more than 30° from the vertical is flagged too. The ratio is still
applied, using the hub's height. With no induced flow and some edgewise speed the ratio is 1.
With neither, it is the hover ratio.

The induced velocity is the hover value for the rotor's present thrust:

```math
v_i = \sqrt{\frac{\max(T, 0)}{2\rho\pi R^2}}
\qquad\text{(BODY-5)}
```

### Rotor loads on the body

A rotor with its hub at $`\mathbf r_h`$ from the center of mass and a unit thrust axis
$`\mathbf a`$ (both in body axes) moves with the body's velocity plus the body's rotation. The
part of that velocity along $`\mathbf a`$ is the axial wind (positive in climb), and the rest is
edgewise. The rotor's axes are $`\mathbf z = \mathbf a`$, with $`\mathbf x`$ along the hub's
edgewise motion and $`\mathbf y = \mathbf z \times \mathbf x`$:

```math
\mathbf v_h = \mathbf v_b + \boldsymbol\omega \times \mathbf r_h, \qquad
V_z = \mathbf v_h \cdot \mathbf a, \qquad
\mathbf v_\parallel = \mathbf v_h - V_z\,\mathbf a, \qquad
\mathbf x = \frac{\mathbf v_\parallel}{|\mathbf v_\parallel|}, \qquad
\mathbf y = \mathbf a \times \mathbf x
\qquad\text{(BODY-6)}
```

With no edgewise motion every tier gives no in-plane force or hub moment, so $`\mathbf x`$ and
$`\mathbf y`$ are not needed and are taken as zero. The rotor model returns thrust $`T`$, H-force
$`H`$ (against $`\mathbf x`$), side force $`Y`$, shaft torque $`Q`$ and hub moments $`M_x`$,
$`M_y`$ in these axes. Its force and moment about the center of mass, with $`k`$ the
ground-effect ratio and $`s = -1`$ for a rotor turning counterclockwise about its axis and
$`+1`$ for clockwise, are

```math
\mathbf F_r = k\,T\,\mathbf z - H\,\mathbf x + Y\,\mathbf y, \qquad
\mathbf M_r = \mathbf r_h \times \mathbf F_r + s\,Q\,\mathbf z + M_x\,\mathbf x + M_y\,\mathbf y
\qquad\text{(BODY-7)}
```

The torque reaction $`s\,Q\,\mathbf z`$ turns the body against the rotor's spin. The sum over the
rotors and the drag is

```math
\mathbf F_w = R_{wb}\Big(\textstyle\sum_r \mathbf F_r + \mathbf F_D\Big), \qquad
\mathbf M_b = \textstyle\sum_r \mathbf M_r + \mathbf M_D
\qquad\text{(BODY-8)}
```

### Free fall with quadratic drag

Falling level from rest with the drag area $`(C_D A)_z`$ in air of fixed density, the speed and
the distance fallen are

```math
v(t) = v_t \tanh\frac{g_0 t}{v_t}, \qquad
v_t = \sqrt{\frac{2 m g_0}{\rho\,(C_D A)_z}}
\qquad\text{(BODY-9)}
```

```math
x(t) = \frac{v_t^2}{g_0}\,\ln\cosh\frac{g_0 t}{v_t}
\qquad\text{(BODY-10)}
```

## Validity range

- **Ground effect:** heights from half a radius up. Above about two radii the ratio is within
  2 % of 1. Below half a radius the ratio is held and flagged. A tilt of more than 30° from the
  vertical is flagged at any height, where the ratio is close to 1 far from the ground.
- **Drag:** a body with a symmetric shape about each axis, at speeds where the drag coefficients
  are constant. Cross-coupling between axes, lift from the body and changes with the angle of
  attack are not modeled.
- **Rotor loads:** those of the [rotor tier](rotor-tiers.md#validity-range), with its flags
  passed on per rotor.
- **At most eight rotors.** Each rotor needs a unit thrust axis (to $`2^{-40}`$), a finite hub
  and a positive radius.

## Parameters

| Symbol | Meaning | Unit | Typical value | Source |
|---|---|---|---|---|
| $`(C_D A)_{x,y,z}`$ | Drag area along each body axis, `drag.area` | m² | 120, 120 and 300 cm² for a 1 kg quadrotor | Wind tunnel, or a coast-down flight test |
| $`\mathbf r_{cp}`$ | Center of pressure, `drag.center_of_pressure` | m | About 1 cm above the center of mass | Wind tunnel; left out, the center of mass |
| $`R`$ | Rotor radius, half the propeller's `diameter` | m | 0.127 | Manufacturer |
| $`\mathbf r_h`$, $`\mathbf a`$ | Hub position and thrust axis, `rotors[#].position`, `axis` | m, — | | Airframe geometry |

## Implementation notes

- **Pure and fixed-size.** `Multirotor::loads` reads the state, the speeds and the air and
  returns the sum, the drag and each rotor's share and flags in arrays of eight. It allocates
  nothing: a test counts allocations over 100 loads at every tier, near the ground, moving and
  turning.
- **From the airframe file.** `Multirotor::from_airframe(airframe, tier)` takes the hubs from the
  center of mass, the radius from each propeller's diameter, and the drag and its center of
  pressure from `[drag]`. Every rotor uses `tier`, or the tier its propeller names. A rotor
  without a model at that tier is refused.
- **The ground uses world axes.** The height and the tilt come from the hub's position and the
  thrust axis rotated to world axes; the rest stays in body axes until the force is rotated to
  world axes at the end.

## Validation

### Unit tests

- **Drag** along each axis is $`\tfrac12\rho\,C_D A\,V^2`$ to $`10^{-15}`$; in any direction it uses
  the speed and each component, opposes the motion and scales with the density; its moment is
  $`\mathbf r_{cp} \times \mathbf F_D`$.
- **Ground effect** equals Cheeseman and Bennett's expression to $`10^{-15}`$ at seven heights in
  hover and five forward speeds; it falls with forward speed, tends to 1 far from the ground, is
  held and flagged below half a radius, and flags a tilt beyond 30°.
- **The example quadrotor** at its hover speed carries its weight to $`10^{-6}`$ with no moment
  at every tier; near the ground its thrust rises by the ratio; faster counterclockwise rotors
  yaw it nose right; a pitch rate meets an opposing moment from tier 1 up; forward flight adds
  the drag and its moment about the center of pressure; turning the heading turns the force and
  leaves the body moment.
- **A tilted rotor** pushes along its axis with the moment of its hub and its torque reaction.
- **Every refusal,** from the rotor count to a speed list of the wrong length, and the center of
  pressure in the airframe file.

### The study

`mjk validate body-aero` drops the [example quadrotor](../airframes/example-quadrotor.md), level
with its rotors stopped, from rest 1 km up through the simulation loop, `World` with RKMK4 at
1 kHz. The air's density is held at sea level, so (BODY-9) and (BODY-10) are exact. The center of
pressure lies on the vertical through the center of mass, so the fall has no moment. It then
hovers the example at the calibration speed of its blade element rotors, with its hubs from half
a radius to five radii above the ground, still and moving forward. It compares the airframe's
vertical force over its rotors' thrust with no ground with Cheeseman and Bennett's expression
written out. Each tolerance is fixed before the run from an error estimate, as in the
[analytic suite](../validation/README.md#analytic-checks).

{{#include ../validation/body-aero.md}}

*Generated by `mjk validate body-aero`. A test fails if this page no longer matches the code, and
CI requires the WebAssembly build to print the same bytes.*

## Limitations

- **No body rotation in the drag.**
- **One flat ground plane.** No slopes, obstacles, ceilings or partial ground under some rotors
  only: each rotor sees the ground straight below its hub, at the height where the flight's Down is 0.
  Hills and slopes carry the vehicle, but its ground effect is still that of the flat plane.
- **Ground effect on thrust only,** quasi-steady, with no change of power or torque and no
  interaction between the rotors' wakes. Recirculation near the ground is not modeled.
- **No measured drag or ground-effect data yet.** The example's drag areas and center of pressure
  are illustrative, and the [Crazyflie 2.x](../validation/crazyflie.md) and the
  [Holybro X500 V2](../validation/x500.md) have none.

## References

- I. C. Cheeseman, W. E. Bennett, "The effect of the ground on a helicopter rotor in forward
  flight," Aeronautical Research Council R&M 3021, 1955.
- J. G. Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge University Press,
  2006. Ground effect on rotor performance.
- R. Mahony, V. Kumar, P. Corke, "Multirotor aerial vehicles: modeling, estimation, and control
  of quadrotor," *IEEE Robotics & Automation Magazine*, vol. 19, no. 3, pp. 20–32, 2012.
