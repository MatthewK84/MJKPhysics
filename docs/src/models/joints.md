# Ropes and joints

- **Issue:** [#59](https://github.com/MatthewK84/MJKPhysics/issues/59)
- **Code:** `mjk_contact::{ContactWorld::add_joint, Joint, JointEnd}`, `mjk_sim::flight::slung::Slung`
- **Equation prefix:** `JNT`

## Summary

What holds two bodies together, or a body to the world: a **rope**, which pulls once it is taut and never
pushes; a **ball joint**, which keeps two points together; and a **hinge**, which also leaves only one axis
to turn about, between limits if it has any.

They are solved by the impulses of the [contact solver](contact.md), in the same passes as the contacts, so
that a load on a rope can land, or a hinged leg can stand. A joint acts twice in each step, as the RATTLE
method does. The first impulse is sought so that the ends are together *where the step ends*. The second, once
the bodies have moved, takes away the speed at which the ends would part *there*. Joints therefore do not drift
and need no spring to pull them back, and a pendulum keeps its energy.

A scenario's [`[payload]`](../scenarios.md#slung-loads) hangs a load on a rope under a multirotor. The controller can
[damp its swing](flight-control.md#slung-loads).

## Assumptions

1. **A rope is a straight line** without mass, thickness, stretch or damping. It does not sag, wrap around things
   or hit them.
2. **A rope that snaps taut does not bounce.** Its ends go on without parting, and the energy of their parting is
   lost. Real ropes stretch and give some of it back.
3. **Joints have no friction,** and no strength at which they break.
4. **The bodies start out joined.** A joint that starts out of place jumps there in one step.
5. **Bodies on a ball joint or a hinge pass through each other.** They overlap there by design. Bodies on a rope
   stay solid.

## Equations

### Together at the end of the step

The first body holds its end at $`\mathbf a_1`$ from its center of mass, in its own axes, and the second at
$`\mathbf a_2`$. The way from one end to the other is

```math
\mathbf d = \left(\mathbf x_2 + \mathbf R_2\,\mathbf a_2\right) - \left(\mathbf x_1 + \mathbf R_1\,\mathbf a_1\right)
\qquad\text{(JNT-1)}
```

Let $`\mathbf d^+`$ be that way after the step $`h`$ that the bodies take with their velocities, Eq. (CON-9). A ball
joint and a hinge need $`\mathbf d^+ = \mathbf 0`$. A rope of the length $`L`$ needs, with the unit vector
$`\mathbf u`$ along it at the start of the step and its pull $`\lambda`$:

```math
|\mathbf d^+| \le L, \qquad \lambda \ge 0, \qquad \lambda\,\left(L - |\mathbf d^+|\right) = 0
\qquad\text{(JNT-2)}
```

An impulse $`\mathbf j`$ on the second end, and $`-\mathbf j`$ on the first, changes the speed at which they part by
$`\mathbf K\,\mathbf j`$. With the arms $`\mathbf r_i = \mathbf R_i\,\mathbf a_i`$ and the inertias of (CON-1):

```math
\mathbf K = \sum_i\left[\frac{1}{m_i}\,\mathbf 1
  + [\mathbf r_i]_\times (\mathbf J_i^w)^{-1} [\mathbf r_i]_\times^{\mathsf T}\right]
\qquad\text{(JNT-3)}
```

Each pass corrects the impulse for what is still missing, which depends on the bodies' turning and so is not
quite linear:

```math
\Delta\mathbf j = -\mathbf K^{-1}\,\frac{\mathbf d^+}{h}, \qquad
\Delta\lambda = \max\!\left(\frac{|\mathbf d^+| - L}{h\;\mathbf u\cdot\mathbf K\,\mathbf u},\ -\lambda\right)
\qquad\text{(JNT-4)}
```

### Not parting there

After the bodies have moved, a second impulse, along the joint as it is now, ends the speed $`\dot{\mathbf d}`$ at
which the ends part. A rope that did not pull in the first phase does not pull in the second:

```math
\Delta\mathbf j = -\mathbf K^{-1}\,\dot{\mathbf d}, \qquad
\Delta\lambda = \max\!\left(\frac{\mathbf u\cdot\dot{\mathbf d}}{\mathbf u\cdot\mathbf K\,\mathbf u},\ -\lambda\right)
\qquad\text{(JNT-5)}
```

### Hinges

A hinge also turns the bodies, by $`\boldsymbol\ell`$ on the second and $`-\boldsymbol\ell`$ on the first. That would
part its ends, so an impulse $`\mathbf j`$ goes with it that keeps them together. Both then change the bodies'
relative turning by $`\mathbf S\,\boldsymbol\ell`$:

```math
\mathbf j = \mathbf K^{-1}\mathbf P\,\boldsymbol\ell, \qquad
\mathbf P = \sum_i [\mathbf r_i]_\times (\mathbf J_i^w)^{-1}, \qquad
\mathbf S = \sum_i (\mathbf J_i^w)^{-1} - \mathbf P^{\mathsf T}\mathbf K^{-1}\mathbf P
\qquad\text{(JNT-6)}
```

The hinge's axis is $`\mathbf s_1`$ on the first body and $`\mathbf s_2`$ on the second. In the first phase they must
be parallel at the end of the step, and in the second the bodies must not turn against each other across the axis.
With $`\mathbf S_\perp`$, the part of $`\mathbf S`$ across it:

```math
\Delta\boldsymbol\ell = -\mathbf S_\perp^{-1}\,\frac{\mathbf s_1^+\times\mathbf s_2^+}{h}
\qquad\text{and}\qquad
\Delta\boldsymbol\ell = -\mathbf S_\perp^{-1}\,(\boldsymbol\omega_2 - \boldsymbol\omega_1)
\qquad\text{(JNT-7)}
```

Its angle is counted from the attitude $`\mathbf R_0`$ of the second body as seen from the first. Between limits it is
free. At one it is stopped by a turning impulse $`\mu`$ about the axis, as the rope by its pull; for the lower:

```math
\theta = \mathbf s\cdot\log\!\left(\mathbf R_1^{\mathsf T}\mathbf R_2\,\mathbf R_0^{\mathsf T}\right), \qquad
\theta^+ \ge \theta_{\min}, \qquad \mu \ge 0, \qquad \mu\,(\theta^+ - \theta_{\min}) = 0
\qquad\text{(JNT-8)}
```

### A slung load

The load is a body of its own, on a rope from the vehicle. Until the rope pulls it falls freely. Its center of mass
hangs a length $`L`$ below the vehicle's end: the rope, and for a box, whose rope is tied to the middle of its top, half
its height. The box is solid. With its sides $`a`$ forward, $`b`$ right and $`c`$ down:

```math
\mathbf J = \frac{m}{12}\,\operatorname{diag}\!\left(b^2 + c^2,\ a^2 + c^2,\ a^2 + b^2\right)
\qquad\text{(JNT-9)}
```

## Parameters

| Joint | Parameter | Unit |
|---|---|---|
| Rope | Length, more than zero | m |
| Hinge | Axis on the first body, a unit vector | – |
| | Attitude of the second body at the angle zero | – |
| | Limits, within half a turn of zero | rad |

A scene has room for 32 joints.

## Validity range

- **A slung load feels no air:** neither its own drag, nor the wind, nor the rotors' wash.
- **Long chains with a heavy end** converge slowly: with eight links and a weight 20 times theirs, the joints open by up
  to 0.2 mm while it swings.
- **A snatch takes one step,** so its force depends on the step: only its impulse means anything.
- **A hinge that turns by more than half a turn in a step,** or whose limits are farther apart than one turn, cannot be
  described.

## Implementation notes

- A joint acts twice a step, as the RATTLE method does: so that the ends are together where the step ends, and so that they
  do not move apart there. No drift is left to correct, so there is no gain to tune.
- A contact world holds up to 32 joints.

## Validation

`crates/mjk-contact/tests/joints.rs`:

- **The first criterion of #59.** Let go at 0.05, 0.5 and 1.5 rad, a pendulum of 1 m swings on each joint with the exact
  period $`4\sqrt{L/g}\,K(\sin\tfrac{\theta_0}{2})`$, to 2 parts in a million. After 20 s it still rises to where it
  started, to 0.1 % of the height. Neither the rope's length nor the joints are ever off by more than a picometer.
- **The second.** Two bodies tied together off their centers, one of which flies away, keep momentum and angular
  momentum to $`10^{-12}`$ before, while and after the rope snaps taut.
- **A straight snatch** leaves both at their common speed, by the one impulse that takes.
- **Two weights on two ropes** swing at both natural frequencies, $`\omega^2 = (2\mp\sqrt 2)\,g/L`$.
- **Hinges** keep their axis to $`10^{-9}`$ when pushed aside, stop at their limits, and carry there exactly the moment
  that presses them on.

`crates/mjk-sim/tests/slung_load.rs`: a load hangs still under a hovering vehicle and the rope carries its weight, a box
can be set down on the ground and the vehicle stays where it is, and seven seconds after a push the swing is
less than a fifth, with a damping ratio of 0.3, of what it is without, under either controller.

## References

- H. C. Andersen, "RATTLE: a 'velocity' version of the SHAKE algorithm for molecular dynamics calculations," *Journal of
  Computational Physics*, 52, 1983.
- E. Catto, "Iterative dynamics with temporal coherence," *Game Developers Conference*, 2005.
