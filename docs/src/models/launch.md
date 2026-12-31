# Launching a fixed-wing aircraft

- **Issue:** [#58](https://github.com/MatthewK84/MJKPhysics/issues/58)
- **Code:** `mjk_sim::flight::launch::{Launcher, LaunchPush}`, `mjk_sim::config::Launch`
- **Equation prefix:** `LCH`

## Summary

How a fixed-wing aircraft without wheels gets into the air: thrown by hand, or pulled off a ramp by a
stretched cord. The launcher pushes it along a straight line and lets it go, after which the
[autopilot](fixed-wing-routes.md) has it. Launches are written in the
[`[launch]` table](../scenarios.md#launching) of a route.

It comes down again on its belly, which the [contact solver](contact.md) does.

## Assumptions

1. **The launcher guides the aircraft.** Until it lets go, it holds the attitude and carries the weight, so only
   the speed along the line changes. A real hand turns and wobbles, and a real aircraft can leave a ramp askew.
2. **A throw is a half sine.** Its impulse decides the speed. Its shape hardly matters for so short a push.
3. **The cord is a spring without mass or losses.** Real rubber gives back less than it takes to
   stretch, so use the pull measured as it shortens.
4. **The motor is stopped until the release,** and as long after it as the file says. Its propeller turns in the
   wind and holds the aircraft back a little.
5. **The aircraft meets the ground only after the release.** The ramp and the thrower are not obstacles.

## Equations

### Along the line

The line leaves the start $`\mathbf p_0`$ at the climb angle $`\gamma`$ and the heading $`\psi`$. The push
$`F`$ along it adds to what the air, the propeller and gravity do:

```math
\hat{\mathbf l} = \begin{bmatrix}\cos\gamma\cos\psi\\ \cos\gamma\sin\psi\\ -\sin\gamma\end{bmatrix}, \qquad
\mathbf p = \mathbf p_0 + s\,\hat{\mathbf l}, \qquad
m\,\ddot s = F + \left(\mathbf F_{\text{air}} + \mathbf F_{\text{prop}} + m\,\mathbf g\right)\cdot\hat{\mathbf l}
\qquad\text{(LCH-1)}
```

It does not slide back below $`s = 0`$. It lies with its nose as far above the line as it flies above its path in
steady level flight.

### By hand

A throw of the impulse $`J`$ that lasts $`T`$ pushes with a half sine. Each step takes its mean, so that the steps
add up to $`J`$:

```math
F(t) = \frac{\pi J}{2T}\,\sin\frac{\pi t}{T}, \qquad
\int_0^t F\,dt' = \frac{J}{2}\left(1 - \cos\frac{\pi t}{T}\right), \qquad 0 \le t \le T
\qquad\text{(LCH-2)}
```

### By a cord

A cord that pulls with $`F_0`$ at the start and $`F_1`$ where it lets go, a stroke $`L`$ later, pulls in
between with

```math
F(s) = F_0 - (F_0 - F_1)\,\frac{s}{L}, \qquad 0 \le s \le L
\qquad\text{(LCH-3)}
```

### The speed at the release

Without the air's part, the speeds $`v_J`$ of a throw and $`v_L`$ from a cord are

```math
v_J = \frac{J}{m} - g\,T\sin\gamma, \qquad
v_L^2 = \frac{(F_0 + F_1)\,L}{m} - 2\,g\,L\sin\gamma
\qquad\text{(LCH-4)}
```

## Parameters

| Launch | Push | Speed at the release |
|---|---|---:|
| `x8-hand-launch.toml` | 28 N·s in 0.3 s, at 15° | 7.3 m/s, into a wind of 5 m/s |
| `x8-bungee.toml` | 130 N falling to 10 N over 6 m, at 15° | 13.9 m/s |

These are estimates of what a person and a common cord can do, not measurements.

## Validity range

- Nothing says how a real thrower or ramp disturbs the attitude.
- Below its lowest flying speed the aircraft's [aerodynamics](fixed-wing-aero.md) are extrapolated: they were
  measured in flight.
- No automatic landing approach is flown. A pilot, or a closed throttle, brings the aircraft down onto its belly.

## Implementation notes

- The push is one of the forces that the integrator adds up. At the end of each step the launcher sets the position across
  the line, the velocity across it and the attitude back, so that only the speed along the line changes.
- A hand's push is its mean over each step, so the steps add up to exactly the impulse in the file.
- The motor may run a set time after the release. Until then the autopilot's throttle does not reach it.

## Validation

`crates/mjk-sim/tests/launch.rs`:

- **Momentum and energy.** At the release, the X8's momentum is $`J`$, and its energy $`(F_0+F_1)L/2`$, less what the air
  and gravity took on the way, to 0.5 %.
- **The line.** It leaves along the line, at the end of the throw or stroke, without having turned.
- **The motor** stays off until it may run.
- **Both examples** climb away without touching the ground, and fly the same every time.

`crates/mjk-sim/tests/ground_contact.rs`: the X8 on its belly slows down by Coulomb's $`\mu g`$, to 3 %, once its wings
carry next to nothing.

## References

None: the equations are Newton's second law along a line.
