# Steady flight (trim)

- **Issue:** [#47](https://github.com/MatthewK84/MJKPhysics/issues/47)
- **Code:** `mjk_sim::analysis::{trim, Trim, TrimTarget, BodyRates, body_rates, jacobian, least_squares}`
- **Equation prefix:** `TRIM`

## Summary

The attitude and controls with which a [fixed-wing aircraft](fixed-wing-plant.md) holds an airspeed
$`V`$ and a climb angle $`\gamma`$, straight or in a turn of radius $`R`$. Flights start from it, and
linear models are taken about it.

## Assumptions

1. **The air's density and the supply's voltage do not change.** A climb through a real atmosphere or
   a draining battery is never quite steady. A battery is taken as full.
2. **The air is still** relative to the ground, so the turn is a circle over it.
3. **A coordinated turn** is one without sideslip.

## Equations

In steady flight these rates are zero, in a turn too:

```math
\mathbf f = \left(\dot{\mathbf v}_b,\ \dot{\boldsymbol\omega}_b,\ \dot\phi,\ \dot\theta,\ \dot\Omega\right) = 0,
\qquad
\dot{\mathbf v}_b = \mathbf R_{wb}^\top\,\dot{\mathbf v}_w - \boldsymbol\omega_b\times\mathbf v_b
\qquad\text{(TRIM-1)}
```

The heading turns and the height changes at constant rates:

```math
\dot\psi = \frac{V\cos\gamma}{R}, \qquad \dot h = V\sin\gamma
\qquad\text{(TRIM-2)}
```

The state follows from the angle of attack $`\alpha`$, the sideslip $`\beta`$ and the bank
$`\phi`$. The velocity is

```math
\mathbf v_b = V\left(\cos\alpha\cos\beta,\ \sin\beta,\ \sin\alpha\cos\beta\right)
\qquad\text{(TRIM-3)}
```

the pitch is the one that climbs at $`\gamma`$,

```math
\begin{aligned}
a &= \cos\alpha\cos\beta, \qquad b = \sin\phi\sin\beta + \cos\phi\sin\alpha\cos\beta, \qquad
c = \sqrt{a^2 + b^2 - \sin^2\gamma} \\
\theta &= \operatorname{atan2}\left(a\sin\gamma + b\,c,\ a\,c - b\sin\gamma\right)
\end{aligned}
\qquad\text{(TRIM-4)}
```

and the body rates are the turn seen from the body, which leaves $`\phi`$ and $`\theta`$ alone:

```math
\boldsymbol\omega_b = \mathbf R_{wb}^\top\,(0,\ 0,\ \dot\psi)
\qquad\text{(TRIM-5)}
```

That leaves six rates, or seven where the propeller's speed is a state, and as many unknowns:

```math
\mathbf x = \left(\alpha,\ \delta_r \text{ or } \beta,\ \phi,\ \delta_e,\ \delta_a,\ \delta_t,\ \Omega\right)
```

With a rudder, $`\beta = 0`$ and $`\delta_r`$ is unknown. Without one, as on the Skywalker X8,
$`\beta`$ is whatever balances the aircraft.

### Solution

The derivatives are central differences with the step of [ADR 0008](../adr/0008-derivatives.md), where
$`s_j`$ is the unknown's scale:

```math
J_{ij} = \frac{f_i(\mathbf x + h s_j\,\mathbf e_j) - f_i(\mathbf x - h s_j\,\mathbf e_j)}{2 h s_j},
\qquad h = 10^{-5}
\qquad\text{(TRIM-6)}
```

Each step is the damped least-squares one of Levenberg and Marquardt, with the unknowns then held to
their limits:

```math
\left(\mathbf J^\top\mathbf J + \lambda\operatorname{diag}(\mathbf J^\top\mathbf J)\right)\Delta\mathbf x
= -\mathbf J^\top\mathbf f
\qquad\text{(TRIM-7)}
```

It is taken if it makes the sum of squares smaller, and the damping falls; otherwise the damping
grows and the step is tried again, shorter:

```math
\lambda \leftarrow \begin{cases} \lambda/10 & \lVert\mathbf f(\mathbf x + \Delta\mathbf x)\rVert < \lVert\mathbf f(\mathbf x)\rVert \\ 10\,\lambda & \text{otherwise} \end{cases}
\qquad \lambda_0 = 10^{-3}
\qquad\text{(TRIM-8)}
```

It ends when every rate is below $`10^{-11}`$, or fails after 100 steps.

## Validity range

- **Up to the stall** the solution found is the ordinary one. Past it another may exist, with a higher
  angle of attack and more power; the solver starts from a small angle and finds the first.
- **Steep climbs** ($`|\gamma|`$ above 1.5 rad) are refused, and so is a bank past 1.5 rad.

## Parameters

| Parameter | Value | Why |
|---|---:|---|
| First guess | $`\alpha`$ = 0.05 rad, half throttle, the bank of a point turning level, 700 rad/s | near any cruise; without the bank, turns of 60 m are not found |
| Scale of $`\Omega`$ and $`\dot\Omega`$ | 1000 rad/s | alike in size to the other unknowns and rates |
| Largest rate left | $`10^{-11}`$ | $`10^{-8}`$ rad/s² for the propeller |
| Most steps | 100 | the tests' flights take four or five |

## Implementation notes

- **Failure is an answer.** A flight faster than the motor can drive, or slower than the wing can
  carry, ends with `EngineError::Convergence` and the largest rate left, never with the best try as if
  it were a trim.
- **The propeller's rate is scaled.** Its inertia is so small that the rounding of its torques alone
  is $`10^{-11}`$ rad/s²; unscaled, it took up to 49 steps to get under the limit.
- **The surfaces' servos are at rest** where the controls put them, so nothing moves at the start.

## Validation

- **Stationary flight.** Both aircraft fly eight trimmed flights of 10 s with their controls held:
  straight and level, climbing, turning level at 120 m, and descending in a 90 m turn to the left.
  Every rate of (TRIM-1) stays below $`10^{-8}`$, and the aircraft ends within a micrometer of the
  circle or line it was asked to fly.
- **The iteration alone** solves problems worked out by hand. From 3, undamped steps for the arctangent's
  zero run away; the solver refuses four of them, takes the fifth at the damping of (TRIM-8), and arrives.
  No flight in the tests needs a step refused, so this is what checks it.
- **Across the envelope,** 2835 targets for three airframe files, 10 to 36 m/s, climbing and descending up to
  0.6 rad, straight and in turns down to 25 m, were tried once. Of these, 1617 have a trim that the solver
  finds, in at most 8 steps; the others stall, need more than full throttle or less than none, or have not
  been looked into.
- **The published flight of the X8.** At 17.9 m/s, where its source took its linear models:

| | Trim here | Published flight |
|---|---:|---:|
| Angle of attack | 7.8° | 7.9° |
| Sideslip | 0.9° | 1.2° |
| Elevator | −2.1° | −2.35° |
| Aileron | −2.3° | −2.16° |
| Throttle | 0.54 | 0.44 |

The angles agree within the scatter of a flight. The throttle does not; the
[X8's validation](https://github.com/MatthewK84/MJKPhysics/issues/51) takes that up.

## Limitations

- **The Aerosonde's level flight here is from 17.3 to 32.4 m/s**, in air of 1.2 kg/m³. The fast end is
  full throttle with the published propeller and motor. The slow end is the elevator at its 25° stop,
  well before the wing stalls, and that stop is an
  [estimate](../airframes/aerosonde.md), because the textbook gives none.
- **No wind** and no trim at a given throttle or angle of attack.

## References

- B. L. Stevens, F. L. Lewis, E. N. Johnson, *Aircraft Control and Simulation*, 3rd ed., Wiley, 2016,
  ch. 3.
- R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University
  Press, 2012, ch. 5.
- D. W. Marquardt, "An algorithm for least-squares estimation of nonlinear parameters," *Journal of
  the Society for Industrial and Applied Mathematics*, vol. 11, no. 2, 1963.
- J. R. R. A. Martins, P. Sturdza, J. J. Alonso, "The complex-step derivative approximation," *ACM
  Transactions on Mathematical Software*, vol. 29, no. 3, 2003.
  [doi:10.1145/838250.838251](https://doi.org/10.1145/838250.838251)
