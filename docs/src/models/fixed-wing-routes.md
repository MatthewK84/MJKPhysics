# Fixed-wing routes

- **Issues:** [#49](https://github.com/MatthewK84/MJKPhysics/issues/49),
  [#54](https://github.com/MatthewK84/MJKPhysics/issues/54)
- **Code:** `mjk_control::fixed_wing::{EnergyLoops, Route, Follower, Autopilot}`,
  `mjk_sim::analysis::{design_energy, guidance, turn_limits}`, `mjk_sim::route::RouteSession`
- **Equation prefix:** `FWC`, continued from the [control loops](fixed-wing-control.md)

## Summary

The outer loops that fly a fixed-wing aircraft along a route. A route is planned as straight legs, arcs
and circles, each touching the next. The guidance banks the aircraft onto the path, and the energy loops
hold height and airspeed together with pitch and throttle. The [inner loops](fixed-wing-control.md) take
the bank and the pitch from there. Routes are written as [files](../scenarios.md#routes-for-fixed-wing-aircraft).

## Assumptions

1. **The arcs are planned for calm air.** The guidance follows the course over the ground, so a steady
   [wind](wind.md) does not mislead it. But the arcs are planned for the airspeed, and with the wind behind
   it the aircraft needs more bank to fly them.
2. **Banks and pitches are reached quickly** beside the outer loops, which are several times slower than the
   inner ones.
3. **The climb is shallow,** so its angle and its slope are the same number.

## Equations

### Speed and height

With the climb rate $`\dot h`$, the airspeed $`V`$ and gravity $`g`$, the aircraft's slope and its
acceleration in units of gravity are the two parts of its energy rate, each per unit of weight and speed.
The acceleration is that of the airspeed filtered over $`\tau = 0.5`$ s:

```math
\gamma = \frac{\dot h}{V}, \qquad
a = \frac{V - \bar V}{g\,\tau}, \qquad \dot{\bar V} = \frac{V - \bar V}{\tau}
\qquad\text{(FWC-12)}
```

The errors of height and airspeed ask for both, each within $`\pm a_{\max}`$:

```math
\gamma_c = \frac{k_h (h_c - h) + \dot h_c}{V}, \qquad
a_c = \frac{k_V (V_c - V)}{g}
\qquad\text{(FWC-13)}
```

The throttle answers for their sum, the rate at which the aircraft gains energy, $`\dot E = \gamma + a`$:

```math
\delta_t = \delta_{t,0} + k_t\left(\dot E_c + k_p(\dot E_c - \dot E)
  + k_i\!\int\!(\dot E_c - \dot E)\,dt\right)
\qquad\text{(FWC-14)}
```

While the throttle is at an end of its range, there is only the energy rate $`\dot E`$ to share. The height
takes its part first, until the airspeed nears an end of its envelope. At full throttle:

```math
a_s = \min\left(a_c,\ \max\left(\dot E - \gamma_c,\ \frac{k_V(V_{\min} - V)}{g}\right)\right), \qquad
\gamma_s = \min(\gamma_c,\ \dot E - a_s)
\qquad\text{(FWC-15)}
```

and at idle the same with the signs turned and $`V_{\max}`$. Otherwise $`\gamma_s = \gamma_c`$ and
$`a_s = a_c`$. The pitch answers for how the energy is shared out, and adds the angle of attack a bank
needs, with $`\alpha_L`$ that of level flight above that of no lift:

```math
\theta_c = \theta_0 + \alpha_L\left(\frac{1}{\cos\phi} - 1\right) + \gamma_s + k_p e + k_i\!\int\! e\,dt,
\qquad e = \tfrac12\left[(\gamma_s - \gamma) - (a_s - a)\right]
\qquad\text{(FWC-16)}
```

### Planning a route

Each step is a point or a circle. The leg between two of them is the straight line that touches both.
With $`d`$ and $`\chi_{12}`$ the distance and the bearing between their centers and $`s`$ how far each
center lies to the right of the line, which is the radius for a clockwise circle, minus the radius for the
other way and zero for a point:

```math
\ell = \sqrt{d^2 - (s_2 - s_1)^2}, \qquad
\chi = \chi_{12} - \operatorname{atan2}(s_2 - s_1,\ \ell)
\qquad\text{(FWC-17)}
```

A point's corner, a change of course $`\Delta\chi`$, is cut by the arc of the bank $`\phi_a`$, which takes the
same length off both lines:

```math
R = \frac{V^2}{g\tan\phi_a}, \qquad c = R\tan\frac{|\Delta\chi|}{2}
\qquad\text{(FWC-18)}
```

The aircraft climbs evenly along the straight legs and keeps its height on arcs and circles. A new
airspeed holds from the end of the step before.

### Following it

The guidance aims at the point of the path that is $`L = T_L V_g`$ away in a straight line, at the ground speed
$`V_g`$. On a line passed at the distance $`e`$ it lies ahead of the aircraft by

```math
\sqrt{L^2 - e^2}
\qquad\text{(FWC-19)}
```

along the line, and on a circle where the triangle of the center, the aircraft and the point closes. With
$`\eta`$ the angle from the velocity to that point, the arc that leaves
along the velocity and passes through the point needs the bank:

```math
\tan\phi_c = \frac{2V_g^2\sin\eta}{g L}
\qquad\text{(FWC-20)}
```

If the point lies behind the aircraft, $`\sin\eta`$ is taken as ±1, the sharpest turn toward it. On a
circle flown exactly, this is the bank of the circle itself, so a turn needs no correction. Each leg gives
way to the next $`T_s`$ before its end, about the time a bank takes to build.

### Starting in wind

In a steady wind $`\mathbf w`$, slower than the airspeed, the aircraft starts with its nose turned into the
wind so that it moves along the first leg's course $`\chi`$ over the ground:

```math
\psi_a = \chi - \sin^{-1}\frac{w_e\cos\chi - w_n\sin\chi}{V}
\qquad\text{(FWC-22)}
```

where $`\psi_a`$ is the direction of its velocity through the air, and that velocity plus the wind is the one
over the ground.

### Gains

The throttle for a slope comes from two trimmed flights at the design airspeed, level and descending at
0.02 rad:

```math
k_t = \frac{\delta_t(0) - \delta_t(-0.02)}{0.02}
\qquad\text{(FWC-21)}
```

## Validity range

- **Turns of up to 160° at a point.** A sharper one is refused, and a circle in its place turns the aircraft
  around.
- **Circles banked by at most 40°** at their airspeed; tighter ones are refused.
- **Airspeeds between 0.8 and 1.25 times the design's,** the envelope the energy loops keep.

- **A steady wind at the start slower than the airspeed;** a stronger one is refused.

## Parameters

| Parameter | Value |
|---|---:|
| Loop rate | 50 Hz |
| $`k_h`$, $`k_V`$ | 0.4 1/s |
| $`k_p`$ | 1 |
| $`k_i`$ | 0.4 1/s |
| $`a_{\max}`$ | 0.2 |
| $`V_{\min}`$, $`V_{\max}`$ | 0.8, 1.25 of the design airspeed |
| Lead time $`T_L`$ | 2.5 s |
| Early switch $`T_s`$ | 0.5 s |
| Bank of the arcs $`\phi_a`$ | 30° |

These are our choices, not a source's.

## Implementation notes

- **The throttle is given the whole demand** and the pitch the shared-out one. A throttle given what it can
  already serve would leave its limit at once and chatter against it.
- **The filter of (FWC-12)** is there for a propeller without lag, such as the Aerosonde's: its thrust
  follows the throttle at once, and the throttle would otherwise answer its own acceleration.
- **The integrals start at the trim,** so a route begins in steady flight along its first leg.
- **A step allocates nothing.**

## Validation

`mjk validate wing-routes` flies both aircraft around a rectangle in calm air, both ways round, and straight
on through two changes of airspeed.

{{#include ../validation/wing-routes.md}}

*Generated by `mjk validate wing-routes`. A test fails if this page no longer matches the code, and CI checks
that the WebAssembly build prints the same bytes.*

- **The height hardly follows the airspeed.** While the airspeed changes by up to 7 m/s, the height stays within a
  third of a meter: the throttle brings the energy for the change, and the pitch keeps it out of the height.
- **The X8 flies beside its route.** Its reference model is lopsided, which costs it 0.37 m on the straights
  and up to 2.6 m where it rolls into a left turn. The symmetric Aerosonde settles to a centimeter on the
  straights and stays within 1.2 m in the corners. The guidance has no integral to take a lasting offset out.
- **In closed form,** each of (FWC-12) to (FWC-20).
- **On a point mass** that banks at once, a route of every kind of leg is followed without a lasting offset.
- **A leg too steep to climb** is climbed at the steepest slope, late, without a loss of airspeed.
- **Across a wind.** In a steady 8 m/s from the side, the X8 at 18 m/s keeps to its line within 2 cm of where
  it flies in calm air. Its nose turns 26.4° into the wind, the $`\sin^{-1}(8/18)`$ of FWC-22, without more
  slip. On a circle of 150 m the wind comes from every side in turn, and it stays within 8 m.
- **In turbulence** the X8 flies `scenarios/fixed-wing/x8-crosswind.toml`: 9 m/s across its first leg, which it
  keeps to within a meter. It passes 11 m outside a corner turned with the wind behind it.
- **Return to launch** from the middle of a leg ends on the circle asked for.

## Limitations

- **Corners in wind are flown wide,** as they are planned for calm air.
- **No takeoff and no landing.** A flight begins in trimmed flight along its first leg.
- **A lasting offset is not taken out,** as the X8 shows.
- **The corners are cut.** The aircraft passes a point at a distance, by the arc of (FWC-18), rather than over it.

## References

- A. A. Lambregts, "Vertical flight path and speed control autopilot design using total energy principles,"
  AIAA Guidance and Control Conference, 1983, AIAA 83-2239.
- S. Park, J. Deyst, J. P. How, "A new nonlinear guidance logic for trajectory tracking," AIAA Guidance,
  Navigation, and Control Conference, 2004, AIAA 2004-4900.
- R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012,
  ch. 6 and 10.
