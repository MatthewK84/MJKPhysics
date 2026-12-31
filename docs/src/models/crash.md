# Crashes

- **Issue:** [#60](https://github.com/MatthewK84/MJKPhysics/issues/60)
- **Code:** `mjk_sim::flight::breakage::Breakage`, `mjk_sim::flight::crash::CrashLog`,
  `mjk_sim::config::{Obstacle, Crash}`
- **Equation prefix:** `CRA`

## Summary

What happens when an aircraft runs into something: how hard each blow was, propellers that stop and break where they
strike, and a battery that its strap cannot hold. The [contact solver](contact.md) finds the forces; this page is
what they do to the aircraft.

[Obstacles](../scenarios.md#obstacles) and uneven ground are written in the scenario. What can break is written in the
[`[crash]` table](../configuration.md#what-breaks) of the airframe.

## Assumptions

1. **Obstacles stand still** and do not break. A net is a stiff sheet, and a tree's crown is a solid ball.
2. **Turning blades are a disk** as wide as the propeller. It is springy, because blades bend.
3. **A strike stops the rotor at once.** Blade by blade, it takes a few milliseconds. The motor then
   starts it again.
4. **A damaged propeller gives less of everything:** thrust, torque and drag in the same proportion. A real one
   also shakes.
5. **A part that comes off keeps the motion it had.** Nothing springs it away.
6. **Parts that are off feel their weight and what they touch, but no air.** They pass through the aircraft they came
   from, though not through each other.
7. **The flight controller is not told.** It flies on with the mass and the propellers it knew.

## Equations

### A blow

A blow begins when a part of the aircraft meets a thing at 0.2 m/s or faster. Everything the two do to each other within
the next $`T = 50`$ ms belongs to it. Its impulse and its energy add up those of all their points in all those
steps:

```math
\mathbf J = \sum_{t < t_0 + T}\ \sum_i \boldsymbol\lambda_i, \qquad J = \lVert\mathbf J\rVert
\qquad\text{(CRA-1)}
```

```math
E = \sum_{t < t_0 + T}\ \sum_i E_i
\qquad\text{(CRA-2)}
```

with the $`E_i`$ of [Eq. (CON-12)](contact.md#energy). For an obstacle or the ground, which never moves, $`E`$ is the energy
that the aircraft lost.

### A strike

The blades of a rotor turn at $`\omega`$ about the unit vector $`\hat{\mathbf a}`$, by the right hand, and what turns with
them has the inertia $`I`$. They touch something at $`\mathbf r`$ from the hub, seen along the axis. There they lose
all their angular momentum to it, through an impulse against the way they move. The hub passes that on to the aircraft:

```math
\mathbf J_s = -\frac{I\omega}{r}\,\frac{\hat{\mathbf a}\times\mathbf r}{\lVert\hat{\mathbf a}\times\mathbf r\rVert}, \qquad
E_s = \tfrac12 I\omega^2, \qquad r = \max\!\left(\lVert\mathbf r\rVert,\ \tfrac12 R\right)
\qquad\text{(CRA-3)}
```

So a strike at the front of a disk throws the aircraft sideways. $`R`$ is the propeller's radius: closer to the hub than
half of that, a thing counts as hit at half of it.

### What a strike breaks

A propeller comes off once its strikes have cost it the energy $`E_b`$. Until then it gives the share $`k`$ of its loads:

```math
k = \max\!\left(0,\ 1 - \frac{1}{E_b}\sum E_s\right)
\qquad\text{(CRA-4)}
```

### The strap

The strap gives the battery, of mass $`m_b`$, whatever change of velocity $`\Delta\mathbf v_b`$ contacts give the aircraft
at the battery's place in a step $`h`$. It gives a little, so what it remembers fades:

```math
\mathbf J_b \leftarrow e^{-h/\tau}\,\mathbf J_b + m_b\,\Delta\mathbf v_b, \qquad \tau = 20\ \text{ms}
\qquad\text{(CRA-5)}
```

The battery comes off when $`\lVert\mathbf J_b\rVert`$ is more than the strap holds, and the motors have no supply
from then on. The log then gives $`J_b^2/2m_b`$ as its energy.

### Coming off

A part at $`\mathbf d`$ from the aircraft's center of mass, and what is left, whose center of mass is
at $`\mathbf d'`$, move on as they did at their places:

```math
\mathbf v_{\text{part}} = \mathbf v + \boldsymbol\omega\times\mathbf d, \qquad
\mathbf v_{\text{left}} = \mathbf v + \boldsymbol\omega\times\mathbf d', \qquad
\boldsymbol\omega_{\text{part}} = \boldsymbol\omega_{\text{left}} = \boldsymbol\omega
\qquad\text{(CRA-6)}
```

This keeps the momentum, the angular momentum and the energy. The mass and the inertia of what is left come from
[Eq. (RB-9)](rigid-body.md#mass-properties-from-components).

### A loose propeller

It is a slender rod of the length $`2R`$ and the mass $`m_p`$. It was turning, so its inertia is averaged over a turn
about $`\hat{\mathbf a}`$:

```math
\mathbf J_p = \frac{m_p R^2}{6}\left(\mathbf I + \hat{\mathbf a}\hat{\mathbf a}^{\mathsf T}\right)
\qquad\text{(CRA-7)}
```

## Parameters

| Parameter | Value | Source |
|---|---|---|
| How long a blow lasts $`T`$ | 50 ms | Chosen: longer than a leg swings, shorter than a tumble |
| Slowest meeting that is a blow | 0.2 m/s | As for [bouncing](contact.md#bouncing) |
| How long a strap remembers $`\tau`$ | 20 ms | Estimate |
| Least radius of a strike | $`R/2`$ | Estimate |
| Entries that the log keeps | 128 | |

| Obstacle | Friction | Restitution |
|---|---:|---:|
| Building | 0.6 | 0.2 |
| Pole | 0.4 | 0.2 |
| Tree | 0.6 | 0.05 |
| Net | 1.0 | 0.0 |

All of these are estimates, as is every number in the `[crash]` tables: neither Holybro nor anyone else says at which energy
a propeller breaks or what a battery strap holds.

## Validity range

- **It shows what a crash is like, not what one costs.** Momentum and energy are accounted for, but which part
  breaks when depends on estimates.
- **The log follows the center of mass.** When the battery comes off, the logged position jumps by the few
  centimeters that the center of mass moves.
- **Arms and frames do not break.** Only propellers and the battery come off.
- **A fixed-wing aircraft** meets obstacles and has its blows logged. Its propeller strikes nothing, and nothing comes off it.
- **A slung load** meets obstacles too, but the log holds only what happens to the aircraft.

## Implementation notes

- What a blow, a strike and the strap feel are the impulses of the [contact solver](contact.md), read after each step. No
  force is added for the log's sake.
- A part that comes off is a body of the same contact world from then on, and what is left gets a new mass, center and
  inertia. It passes through the aircraft it came from.
- The log has room for 128 entries from the start, so a step allocates nothing. Later blows are counted.

## Validation

`crates/mjk-sim/tests/crash.rs`, with aircraft that coast without weight or air:

- **The criterion of #60 on impulse and energy.** A quadrotor hits a wall with one motor and flies off turning. The
  logged impulse is the momentum it lost, to $`10^{-9}`$ N·s, and the logged energy its loss of energy, to $`10^{-5}`$ J of 8 J.
- **Strikes.** The impulse times the radius is the angular momentum of the rotor, the impulse is against the blades'
  motion, and it turns the aircraft as an impulse at the hub does.
- **Coming off.** A propeller and a battery together with what is left keep momentum, angular momentum and energy to
  $`10^{-12}`$, however the aircraft turns.
- **The strap** holds a push of 10 m/s spread over a tenth of a second and lets go at a jolt of half of that.

`crates/mjk-sim/tests/crash_flight.rs`, with whole flights:

- **The criterion of #60 on determinism.** `scenarios/x500-crash.toml` ends in the same crashes with the same
  fingerprint however it is stepped. CI also compares it tick by tick with the browser's engine.
- **A wreck lies still,** with its motors stopped once the battery is off.
- **An aircraft that could break and touches nothing** flies the same to the last bit.

`crates/mjk-contact/tests/parts.rs`: the energy that all contacts of a step take is what the bodies lose, to
$`10^{-12}`$ J, when two balls collide and one meets a wall.

## References

- W. J. Stronge, *Impact Mechanics*, Cambridge University Press, 2000: the work that an impulse does.
