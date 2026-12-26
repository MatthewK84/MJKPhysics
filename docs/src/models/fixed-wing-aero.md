# Fixed-wing aerodynamics

- **Issue:** [#44](https://github.com/MatthewK84/MJKPhysics/issues/44)
- **Code:** `mjk_aero::fixed_wing::{FixedWingAero, AirData, Coefficients}`
- **Equation prefix:** `FWA`

## Summary

The force and moment of the air on a fixed-wing aircraft, from the nondimensional coefficients of
its [airframe file](../configuration.md#fixed-wing-aircraft). One model covers both kinds of source
in use: a textbook set with a stall and induced drag, and sets identified from wind-tunnel or flight
tests, whose drag follows the angle of attack or the lift and thrust. Terms a source does not have
are zero.

`FixedWingAero::loads(point)` is a pure function of the velocity through the air, the angular
velocity, the control deflections, the propeller's thrust coefficient and the air's density. Gravity
and the propeller's own thrust are left to the caller.

## Assumptions

1. **Quasi-steady.** The loads depend on the present motion alone. There is no term in the rate of
   change of the angle of attack, and the flow does not remember a stall.
2. **One wind for the whole aircraft.** The velocity is that of the center of mass through the air; the
   rates enter only through the rate derivatives, and gusts that vary over the aircraft as
   [rates of the air](fixed-wing-plant.md#wind).
3. **Moments are about the center of mass.** The sources give their moment coefficients there.
4. **Small sideslip and small deflections.** Side force and lateral moments are linear in both, and
   every control derivative is constant.
5. **The stall changes lift alone.** Drag, pitching moment and control power stay those of attached
   flow.
6. **Incompressible flow** and coefficients that do not change with the Reynolds number.

## Equations

With the velocity through the air in body axes, the airspeed $`V_a`$, the angle of attack
$`\alpha`$ and the sideslip $`\beta`$ follow from (CONV-2). The dynamic pressure is

```math
\bar q = \tfrac12\,\rho\,V_a^2
\qquad\text{(FWA-1)}
```

### Rates

```math
\hat p = \frac{p\,b}{2V'}, \qquad
\hat q = \frac{q\,\bar c}{2V'}, \qquad
\hat r = \frac{r\,b}{2V'}, \qquad
V' = \max(V_a,\ 1\ \mathrm{m/s})
\qquad\text{(FWA-2)}
```

Above 1 m/s these are the usual rates. See [low airspeed](#low-airspeed) for the floor.

### Lift

```math
C_L = (1 - \sigma(\alpha))\,(C_{L_0} + C_{L_\alpha}\alpha) + \sigma(\alpha)\,C_{L,\mathrm{plate}}(\alpha)
+ C_{L_q}\hat q + C_{L_{\delta_e}}\delta_e
\qquad\text{(FWA-3)}
```

The blend $`\sigma`$ goes from 0 in attached flow to 1 past the stall angle $`\alpha_0`$ on either
side, with sharpness $`M`$:

```math
\sigma(\alpha) = \frac{1 + e^{-M(\alpha - \alpha_0)} + e^{M(\alpha + \alpha_0)}}
{\left(1 + e^{-M(\alpha - \alpha_0)}\right)\left(1 + e^{M(\alpha + \alpha_0)}\right)}
= 1 - \frac{1}{1 + e^{-M(\alpha_0 - \alpha)}}\cdot\frac{1}{1 + e^{-M(\alpha_0 + \alpha)}}
\qquad\text{(FWA-4)}
```

The first form is the published one. The second equals it and is the one computed, because no
argument makes it overflow. Past the stall the wing is a flat plate:

```math
C_{L,\mathrm{plate}}(\alpha) = 2\,\mathrm{sign}(\alpha)\,\sin^2\!\alpha\,\cos\alpha
\qquad\text{(FWA-5)}
```

An airframe without a `stall` keeps $`\sigma = 0`$ and its lift linear.

### Drag

```math
\begin{aligned}
C_D ={}& C_{D_0} + C_{D_\alpha}\alpha + C_{D_{\alpha^2}}\alpha^2
+ C_{D_\beta}\beta + C_{D_{\beta^2}}\beta^2 + C_{D_q}\hat q
+ C_{D_{\delta_e}}\delta_e + C_{D_{\delta_e^2}}\delta_e^2 \\
&+ k_1 C_L + k_2 C_L^2 + C_{D_{C_T}} C_T
+ \frac{(C_{L_0} + C_{L_\alpha}\alpha)^2}{\pi e A}
\end{aligned}
\qquad\text{(FWA-6)}
```

$`k_1`$ and $`k_2`$ multiply the total lift coefficient of (FWA-3). The last term is the
textbook's induced drag with Oswald's efficiency $`e`$ and the aspect ratio $`A = b^2/S`$; it uses
the linear lift at this angle of attack, as printed. $`C_T = T/(\rho n^2 D^4)`$ is the propeller's.

### Side force and moments

```math
C_i = C_{i_0} + C_{i_\beta}\beta + C_{i_p}\hat p + C_{i_r}\hat r
+ C_{i_{\delta_a}}\delta_a + C_{i_{\delta_r}}\delta_r, \quad i \in \{Y, l, n\}, \qquad
C_m = C_{m_0} + C_{m_\alpha}\alpha + C_{m_q}\hat q + C_{m_{\delta_e}}\delta_e
\qquad\text{(FWA-7)}
```

```math
\mathbf M_b = \bar q S \begin{bmatrix} b\,C_l \\ \bar c\,C_m \\ b\,C_n \end{bmatrix}
```

### To body axes

For a source with `force_axes = "stability"`, lift and drag are turned by the angle of attack and the
side force acts along the body's y axis:

```math
\mathbf F_b = \bar q S \left(\mathbf R_{BS}(\alpha)
\begin{bmatrix} -C_D \\ 0 \\ -C_L \end{bmatrix}
+ \begin{bmatrix} 0 \\ C_Y \\ 0 \end{bmatrix}\right)
\qquad\text{(FWA-8)}
```

For `force_axes = "wind"`, all three are turned by both angles:

```math
\mathbf F_b = \bar q S\ \mathbf R_{BS}(\alpha)\,\mathbf R_{SA}(\beta)
\begin{bmatrix} -C_D \\ C_Y \\ -C_L \end{bmatrix}
\qquad\text{(FWA-9)}
```

The rotations are those of (CONV-3).

### Low airspeed

The angles are undefined at rest and the usual rates are infinite there. The model is defined at
every airspeed:

- **At rest** both angles are taken as zero, and the force and moment are exactly zero, even while
  the aircraft turns.
- **Below 1 m/s** the rates are made nondimensional with 1 m/s, (FWA-2). Every coefficient then stays
  finite and the loads fall with the square of the airspeed, so they reach zero without a jump
  whatever the direction of the air. What is lost is the damping of a turn at nearly no airspeed,
  which these coefficients do not describe anyway.

## Validity range

- **Angle of attack:** that of the source. The Skywalker X8's sets were fitted over small angles, up
  to 12° in the wind tunnel, and have no stall: beyond that their lift keeps growing and means
  nothing. The Aerosonde's stall makes its lift plausible at any angle, but its induced drag keeps
  following the linear lift and is too large in reversed flow.
- **Rates:** nondimensional rates of a few tenths at most, as in ordinary flight. A tumble at low
  speed is far outside.
- **Sideslip:** about ±15°.

Nothing is cut off or flagged outside these ranges yet; the airframes' validation pages will state
theirs ([#50](https://github.com/MatthewK84/MJKPhysics/issues/50),
[#51](https://github.com/MatthewK84/MJKPhysics/issues/51)).

## Parameters

Every coefficient comes from the airframe file, with its source; the file's fields are listed under
[Fixed-wing aircraft](../configuration.md#fixed-wing-aircraft).

| Symbol | Field | Aerosonde | Skywalker X8 (2025) |
|---|---|---:|---:|
| $`S`$, $`b`$, $`\bar c`$ | `reference.area`, `span`, `chord` | 0.55 m², 2.8956 m, 0.18994 m | 0.75 m², 2.10 m, 0.36 m |
| $`C_{L_\alpha}`$ | `lift.alpha` | 5.61 | 2.573 |
| $`C_{D_0}`$ | `drag.zero` | 0.043 | 0.058 |
| $`k_1`$, $`k_2`$ | `drag.lift`, `drag.lift_squared` | — | −0.034, 0.225 |
| $`C_{D_{C_T}}`$ | `drag.thrust` | — | −0.217 |
| $`e`$ | `drag.oswald_efficiency` | 0.9 | — |
| $`\alpha_0`$, $`M`$ | `stall.angle`, `stall.sharpness` | 0.47 rad, 50 rad⁻¹ | — |

## Implementation notes

- **Pure, fixed-size and without allocation.** The loads are returned with the air data and the six
  coefficients they came from, for telemetry and tests.
- **Sideslip as `atan2(v, √(u² + w²))`.** It equals the arcsine of (CONV-2) and needs no division,
  so it is defined at rest and exact near 90°.
- **Elementary functions come from `libm`,** so native and WebAssembly runs agree to the last bit.

## Validation

- **Reference values.** A separate program in Python writes the three sets' published equations out,
  with rotation matrices and the overflowing form of (FWA-4). It covers the textbook's (Aerosonde),
  Løw-Hansen's (X8, 2025) and Gryte's in wind axes (X8, 2018). At five points, from cruise to flying
  tail first, with rates and every control deflected, force and moment agree to $`10^{-12}`$ of their
  size.
- **The stall.** $`\sigma`$ equals the published form to $`10^{-14}`$ over ±3 rad and stays finite
  where that overflows; lift is linear below the stall and a flat plate's beyond it; and over ±3 rad
  the change of $`C_L`$ shrinks in proportion to the step in $`\alpha`$ down to $`10^{-7}`$ rad, so it
  has no jump.
- **Low airspeed.** The loads are exactly zero at rest while turning, fall as the square of the
  airspeed below 1 m/s, and are continuous there.
- **Refusals** of a reference length, efficiency or stall number that is not positive and finite.

## Limitations

- **No ground effect, propeller wash, gyroscopic coupling or unsteady aerodynamics.** The propeller's
  own loads come with [#46](https://github.com/MatthewK84/MJKPhysics/issues/46).
- **No spin model.** Damping keeps its attached-flow value past the stall.
- **No check against flight here.** That is the work of the airframes' validation.

## References

- R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University
  Press, 2012, ch. 4.
- B. L. Stevens, F. L. Lewis, E. N. Johnson, *Aircraft Control and Simulation*, 3rd ed., Wiley, 2015.
- K. Gryte et al., "Aerodynamic modeling of the Skywalker X8 fixed-wing unmanned aerial vehicle,"
  *ICUAS*, 2018. [doi:10.1109/ICUAS.2018.8453370](https://doi.org/10.1109/ICUAS.2018.8453370)
- B. Løw-Hansen et al., "Modeling and identification of a small fixed-wing UAV using estimated
  aerodynamic angles," *CEAS Aeronautical Journal*, 2025.
  [doi:10.1007/s13272-025-00816-3](https://doi.org/10.1007/s13272-025-00816-3)
