# Contact solver

- **Issues:** [#57](https://github.com/MatthewK84/MJKPhysics/issues/57),
  [#58](https://github.com/MatthewK84/MJKPhysics/issues/58)
- **Code:** `mjk_contact::{ContactWorld, Material, SolveReport, Spring, Touch}`
- **Equation prefix:** `CON`

## Summary

The impulses that keep bodies out of each other and out of the ground, and
[joined](joints.md) where they are joined, by the method of
[ADR 0003](../adr/0003-contact-solver.md): sequential impulses. Each point where two bodies touch
([collision detection](collision.md)) corrects their velocities in turn, over and over, until no point
changes anything.

A step has two parts, one after the other (operator splitting):

1. **The integrator takes the step as if nothing touched**, with all the forces of flight.
2. **The contacts correct it.** Impulses change the velocities the integrator found, and the bodies
   that were pushed take the step again at the new velocities. A body that nothing pushes keeps the
   integrator's step to the last bit.

`ContactWorld::solve` reports, for each step, the points, the passes over them and what the last pass still
changed. A scenario's [`[ground]`](../scenarios.md#ground) puts the solver under an aircraft of either kind: the
integrator flies the step, and the solver corrects its end.

## Assumptions

1. **Bodies are rigid.** They touch at up to four points a pair, and an impact takes no time.
2. **Friction is Coulomb's,** with one coefficient for sticking and sliding. Nothing resists rolling or
   spinning on the spot, so a ball on flat ground rolls on.
3. **Restitution is Newton's:** the bodies part at a fixed share of the speed at which they met.
4. **A contact force acts through a whole step,** from its start. The error is one step of the
   motion: half a millimeter at 1 m/s and 1 kHz.
5. **A hard contact's softness is numerical,** and not that of foam or turf. Landing legs have
   [springs](#springy-surfaces) of their own.
6. **A leg's spring is linear,** straight, and without mass. Each point where the leg is touched has a whole
   one, so a skid that lies on the ground at both ends is twice as stiff as one that touches at one end.

## Equations

### Impulses

At a point $`\mathbf p`$ the second body is pushed by $`\lambda\,\mathbf n`$ and the first by the opposite. With
$`\mathbf r_i = \mathbf p - \mathbf x_i`$, mass $`m_i`$ and world inertia
$`\mathbf J_i^w = \mathbf R_i\mathbf J_i\mathbf R_i^{\mathsf T}`$ at the start of the step:

```math
\Delta\mathbf v_i = \pm\frac{\lambda\,\mathbf n}{m_i},\qquad
\Delta\boldsymbol\omega_i = \pm\lambda\,(\mathbf J_i^w)^{-1}(\mathbf r_i\times\mathbf n)
\qquad\text{(CON-1)}
```

The world has no $`1/m`$ and no $`\mathbf J^{-1}`$. The impulse that changes the speed at which the bodies part
by 1 m/s is the mass it has to move:

```math
\frac{1}{m_e} = \sum_i\left[\frac{1}{m_i} + (\mathbf r_i\times\mathbf n)\cdot(\mathbf J_i^w)^{-1}(\mathbf r_i\times\mathbf n)\right]
\qquad\text{(CON-2)}
```

### Staying apart

The gap $`g`$ at the start of the step, and the way both bodies have gone since, give the gap now:

```math
g = g_0 + \mathbf n\cdot\left[(\Delta\mathbf x_2+\Delta\boldsymbol\theta_2\times\mathbf r_2)
 - (\Delta\mathbf x_1+\Delta\boldsymbol\theta_1\times\mathbf r_1)\right]
\qquad\text{(CON-3)}
```

Points count while $`g_0`$ is less than the bodies can move in the step, plus 1 mm. So the impulse acts
before they overlap, and a fast body does not pass through a thin wall. The impulse is corrected until
the bodies part at the speed $`w`$ that is wanted, and it never pulls:

```math
\lambda \leftarrow \max\!\left(0,\ (1-\gamma)\lambda + \sigma\,m_e\,(w - v_n)\right),\qquad
w = \begin{cases} -g/h & g>0\\ \min(-\beta g,\ 3\ \text{m/s}) & g\le 0\end{cases}
\qquad\text{(CON-4)}
```

$`v_n`$ is the speed at which they part now. While there is a gap the contact is rigid ($`\sigma=1`$,
$`\gamma=0`$). An overlap is removed by a spring and a damper that act over one step $`h`$, with frequency
$`\omega_c`$ and damping ratio $`\zeta`$:

```math
\beta=\frac{\omega_c}{2\zeta+h\omega_c},\qquad
\sigma=\frac{s}{1+s},\qquad \gamma=\frac{1}{1+s},\qquad s=h\omega_c\,(2\zeta+h\omega_c)
\qquad\text{(CON-5)}
```

This is Catto's soft step. After the bodies have moved, the passes are made again with $`w=0`$ for overlaps:
the speed that pushed them out is not their own, and is taken away. Where the first passes found nothing to push
and a gap is left, the next step finds the impulse.

### Springy surfaces

A surface can have a stiffness $`k`$ and a damping $`c`$, as landing legs do. It pushes only once it is pressed
in, and never pulls. The force at the end of the step acts through the whole step,

```math
\lambda = \max\!\left(0,\ -h\left[k\,(g + h\,v_n) + c\,v_n\right]\right)
\quad\Longleftrightarrow\quad
\beta=\frac{k}{c+hk},\qquad s=\frac{h\,(c+hk)}{m_e}
\qquad\text{(CON-11)}
```

in CON-4 and CON-5, without the limit on $`w`$. This is stable for any stiffness, and adds the damping of a
damper of $`hk/2`$. The speed a spring gives is the body's own and is kept, and the restitution does not
count. Two springs that meet share the way: $`1/k=1/k_1+1/k_2`$, and the same for $`c`$.

### Friction

The two tangential impulses that would stop the sliding are found in the same way, and shortened together
to the normal impulse's share:

```math
\sqrt{\lambda_1^2+\lambda_2^2}\le\mu\lambda,\qquad \mu=\sqrt{\mu_1\mu_2}
\qquad\text{(CON-6)}
```

So friction is the same in all directions.

### Bouncing

Where the bodies met faster than 0.2 m/s, and pushed each other, they part in the end at

```math
v_n \ge e\,v_{\text{met}},\qquad e=\max(e_1,e_2)
\qquad\text{(CON-7)}
```

### From step to step

A point that also was there in the last step starts from its impulse there:

```math
\boldsymbol\lambda^{(0)}_{k+1} = \boldsymbol\lambda_k
\qquad\text{(CON-8)}
```

At rest nothing is left to correct, and three passes are enough. The bodies that were pushed end the step at

```math
\mathbf x_{k+1} = \mathbf x_k + h\,\mathbf v,\qquad
\mathbf R_{k+1} = \mathbf R_k\exp\!\left(h\,\mathbf R_k^{\mathsf T}\boldsymbol\omega\right)
\qquad\text{(CON-9)}
```

with the velocities before the overlap's speed is taken away.

### Energy

The impulse at a point takes from the two bodies the energy

```math
E_i = -\tfrac12\,\boldsymbol\lambda_i\cdot\left(\mathbf v_i^- + \mathbf v_i^+\right)
\qquad\text{(CON-12)}
```

where $`\mathbf v_i^-`$ is the velocity at which they would part at the point after a step without contacts, and
$`\mathbf v_i^+`$ the one at which they do. Over all points of a step this adds up to the whole loss, because
velocities change in proportion to the impulses. [Crashes](crash.md) are logged with it.

### Sleep

Bodies that push each other form a group. If all of a group have been slower than 2 mm/s for 0.5 s, at
every point, and one of them rests on the world, the group sleeps: it is held still, and its impulses are
kept. It wakes when another body touches it, or when the change of velocity $`\Delta\mathbf v`$ by a step
without contacts is no longer that at which it fell asleep:

```math
\lVert\Delta\mathbf v-\Delta\mathbf v_{\text{asleep}}\rVert > 0.05\ \text{m/s}^2\cdot h
\qquad\text{(CON-10)}
```

and the same for the turning at the body's farthest point.

## Validity range

- **Up to 16 bodies and 256 points.** A seventeenth body is refused. Points beyond the limit are dropped,
  and the report counts them.
- **Masses that are not too unlike.** A heavy body on a light one converges slowly, a known weakness of the
  method: the report's residual shows it.
- **Slopes that tip the vehicle.** The controller holds the vehicle level until its motors stop, and it then drops
  onto its downhill legs. With its estimated springs the X500 tips over there on 15°, across the short side of its skids.
- **Several impacts at once** are resolved one after the other. Newton's cradle does not come out right if its balls
  touch ([contact report](../validation/contact-report.md#known-limits)).

## Parameters

| Parameter | Value |
|---|---|
| Passes over the points, at most, for each of the three rounds | 50 |
| Change of speed below which the impulses count as found | $`10^{-7}`$ m/s |
| Contact frequency $`\omega_c h/2\pi`$ | 0.125 (125 Hz at 1 kHz) |
| Contact damping ratio $`\zeta`$ | 10 |
| Fastest push out of an overlap | 3 m/s |
| Slowest impact that bounces | 0.2 m/s |

## Validation

`crates/mjk-contact/tests/scene.rs`, at 1 kHz:

- **The first criterion of #57.** A quad on four feet, let go 7 cm up with a tilt, stands within half a second at
  less than 1 µm/s, held by the solver alone, and the ground's impulses add up to its weight. A tower of ten boxes
  settles by less than 2 mm, never faster than one step of falling, and is still from 1.4 s on.
- **The second.** Every step reports its points, passes and residual.
- **Coulomb's law.** On a slope of 0.4 rad a box holds at a coefficient just above $`\tan 0.4`$, and slides at
  $`g(\sin 0.4-\mu\cos 0.4)`$ below it, to 0.1 mm/s after a second, in three directions.
- **Restitution.** A ball dropped from 1 m rises to $`e^2`$ m, to 0.5 %, for $`e`$ from 0.3 to 1.
- **Springs.** A ball of 1 kg on 1 kN/m sinks in by $`mg/k`$, to 1 µm. Let go, it swings in half the period
  $`\pi\sqrt{m/k}`$ and to twice that depth, to 3 %. A better damped spring throws it back less.
- **Rolling.** A ball that starts by sliding ends up rolling at 5/7 of its speed, to 0.1 mm/s.
- **Momentum** is kept to $`10^{-9}`$ when balls collide off center, and they leave at a right angle.
- **Thin walls.** A box at 20 m/s, 20 mm a step, stops at a wall of 1 mm.
- **Overlaps** of 10 cm are undone without leaving any speed.
- **Uneven ground and obstacles** hold a box at their slope.

`crates/mjk-sim/tests/ground_contact.rs`, with whole aircraft:

- **Landing gear.** The example quadrotor, the X500 and the Crazyflie fall 0.5 m and stand on their gear, at the
  height it is drawn, less the millimeter or less by which it gives way, then fly off again. One on its back rests on its motors.
- **The criterion of #58.** On a slope 5 % less steep than their friction angle all three rest, whichever side is
  uphill. On one 5 % steeper they slide, at Coulomb's $`g(\sin\theta-\mu\cos\theta)`$ to 2 %.
- **Slopes.** `scenarios/x500-slope.toml` starts the X500 on a slope of 10° with its motors stopped, flies it up the
  slope, and lands it there. It ends standing square to the slope.
- **Bellies.** The Aerosonde and the X8 come down at trim speed with the throttle closed, slide and stop, the right way up. The
  friction slows the X8 by $`\mu g`$, to 3 %, once its wings carry next to nothing.
- **Free flight** is the same to the last bit with ground below as without.

## Implementation notes

- The points are sorted by what touches what, so the order of the search does not matter.
- Point memory is set aside when the scene is made.

## References

- E. Catto, "Iterative dynamics with temporal coherence," *Game Developers Conference*, 2005.
- E. Catto, "Solver2D," box2d.org, 2024: the soft step.
- D. Baraff, "Analytical methods for dynamic simulation of non-penetrating rigid bodies," *SIGGRAPH*, 1989.
