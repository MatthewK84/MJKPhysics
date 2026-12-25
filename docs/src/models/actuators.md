# Control-surface actuators

- **Issue:** [#45](https://github.com/MatthewK84/MJKPhysics/issues/45)
- **Code:** `mjk_aero::actuator::{Servo, ServoState, Mixer}`
- **Equation prefix:** `ACT`

## Summary

What lies between a control command and a deflected surface: the mix that spreads elevator, aileron
and rudder over the surfaces an aircraft has, and the servo that turns each one, with rate and
position limits, a deadband and backlash.

## Assumptions

1. **The servo is a linear second-order system** within its limits.
2. **Air loads do not slow it down.** There is no hinge moment and no stall torque.
3. **The linkage is rigid** apart from its play, and friction holds the surface where the servo left
   it: the air does not move it within the play.
4. **Coefficients see the controls, not the surfaces.** Published derivatives are for elevator,
   aileron and rudder, so the surfaces' real deflections are turned back into those.

## Equations

### Servo

The command is first held to the surface's limits. With the servo's angle $`\delta`$, its natural
frequency $`\omega`$, damping $`\zeta`$ and rate limit $`L`$:

```math
\ddot\delta = \omega^2\, d(\delta_c - \delta) - 2\zeta\omega\,\dot\delta, \qquad
\delta_c = \mathrm{clamp}(\delta_{\mathrm{cmd}},\ \delta_{\min},\ \delta_{\max})
\qquad\text{(ACT-1)}
```

The deadband $`\epsilon`$ lets a small error stand and takes itself off a larger one:

```math
d(e) = \begin{cases} 0 & |e| \le \epsilon \\ e - \epsilon\,\mathrm{sign}(e) & |e| > \epsilon \end{cases}
\qquad\text{(ACT-2)}
```

The rate is held within the limit, and at the limit only a deceleration acts:

```math
|\dot\delta| \le L, \qquad
\ddot\delta = 0 \ \text{ if } |\dot\delta| = L \text{ and (ACT-1) gives } \ddot\delta\,\dot\delta > 0
\qquad\text{(ACT-3)}
```

After each step the angle is held to $`[\delta_{\min}, \delta_{\max}]`$. A servo that overshoots into a
stop loses its speed there:

```math
\dot\delta \leftarrow 0 \ \text{ if } \delta \text{ is at a stop or past it and } \dot\delta \text{ points beyond it}
\qquad\text{(ACT-4)}
```

### Backlash

With a play of $`B`$ from stop to stop, the surface $`\delta_s`$ stays where it is until the servo
has taken the play up, then moves with it:

```math
\delta_s \leftarrow \mathrm{clamp}\!\left(\delta_s,\ \delta - \tfrac12 B,\ \delta + \tfrac12 B\right)
\qquad\text{(ACT-5)}
```

### Mixing

Row $`i`$ of $`\mathbf M`$ is a surface's `mix`: how far it moves for one of each control. For
elevons:

```math
\begin{bmatrix} \delta_1 \\ \vdots \\ \delta_n \end{bmatrix}
= \mathbf M \begin{bmatrix} \delta_e \\ \delta_a \\ \delta_r \end{bmatrix},
\qquad
\mathbf M_{\text{elevons}} = \begin{bmatrix} 1 & 1 & 0 \\ 1 & -1 & 0 \end{bmatrix}
\qquad\text{(ACT-6)}
```

The way back is the controls that would put the surfaces where they are, or nearest to it by least
squares when there are more surfaces than controls:

```math
\begin{bmatrix} \delta_e \\ \delta_a \\ \delta_r \end{bmatrix}
= (\mathbf M^{\mathsf T}\mathbf M)^{-1}\,\mathbf M^{\mathsf T}
\begin{bmatrix} \delta_1 \\ \vdots \\ \delta_n \end{bmatrix}
\qquad\text{(ACT-7)}
```

A control that no surface moves for, such as the rudder of a flying wing, comes back as zero. An
aileron that stops at its limit while the other goes on therefore gives the mean of the two, as in
the definition of aileron deflection in the [conventions](../conventions.md).

## Validity range

Commands and limits of small surfaces, up to a few tens of degrees. The step must resolve the servo:
at the engine's 1 ms, natural frequencies up to a few hundred rad/s.

## Parameters

| Symbol | Field | Where |
|---|---|---|
| $`\omega`$, $`\zeta`$ | `natural_frequency`, `damping` | `[fixed_wing.servos.<key>]` |
| $`\epsilon`$, $`B`$ | `deadband`, `backlash` | `[fixed_wing.servos.<key>]` |
| $`\delta_{\min}`$, $`\delta_{\max}`$, $`L`$ | `min_deflection`, `max_deflection`, `max_rate` | `[[fixed_wing.control_surfaces]]` |
| rows of $`\mathbf M`$ | `mix` | `[[fixed_wing.control_surfaces]]` |

See [Fixed-wing aircraft](../configuration.md#fixed-wing-aircraft). A surface without a servo follows
its command at once, within its limits.

## Implementation notes

- **`Servo::rate` is smooth inside a step** apart from the corners of (ACT-2) and (ACT-3), and joins
  the aircraft's other equations in the integrator. **`Servo::settle`** applies (ACT-4) and (ACT-5)
  once after each step.
- **The command is held to the limits before the servo sees it,** so nothing winds up: the servo
  leaves a stop on the first step after the command does.
- **A mix whose controls cannot be told apart is refused,** by the determinant of
  $`\mathbf M^{\mathsf T}\mathbf M`$ over the product of its diagonal: two controls must move the surfaces
  in directions more than a thousandth of a radian apart.

## Validation

- **A small step** matches the closed form of the underdamped second-order response to
  $`10^{-8}`$ rad.
- **A rate-limited step** matches its closed form in three pieces: the free response until the rate
  reaches $`L`$; a line of slope $`L`$; and, from an error of $`2\zeta L/\omega`$, the free response
  again. It agrees to $`3\times10^{-4}`$ rad at a limit of 2 rad/s, about a seventh of one step's
  travel: the limit starts and ends within a step.
- **Stops, deadband and backlash:** no overshoot past a stop and no windup; an error within the band
  is left alone, and a larger one follows the free response to the band's near edge; the surface
  stays put within the play and is carried beyond it.
- **Mixing** of elevons, a V-tail with ailerons, and separate surfaces goes there and back to
  $`10^{-15}`$, and a surface at its stop gives the least-squares controls.

## Limitations

- **No input delay.** The X8's paper reports 0.07 s between a command and the servo's start.
- **No hinge moments, voltage dependence or servo failure.**

## References

- B. L. Stevens, F. L. Lewis, E. N. Johnson, *Aircraft Control and Simulation*, 3rd ed., Wiley, 2015.
- R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University
  Press, 2012, ch. 4 (elevons and V-tails).
