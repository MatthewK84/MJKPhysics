# Fixed-wing flight control

- **Issue:** [#49](https://github.com/MatthewK84/MJKPhysics/issues/49)
- **Code:** `mjk_control::fixed_wing::{InnerLoops, WingPilot}`, `mjk_sim::analysis::design`,
  `mjk_sim::flight::fixed_wing::WingFlight`
- **Equation prefix:** `FWC`

## Summary

The loops that hold a [fixed-wing aircraft](fixed-wing-plant.md) at a roll and pitch angle: each
angle's error asks for a body rate, and each rate's error for a deflection. Their gains come from the
aircraft's own [linear model](modes.md). A pilot flies through them in two modes, stabilized and
fly-by-wire.

## Assumptions

1. **The controller reads the true state.** Sensors and estimators arrive with milestone M7.
2. **The air is calm** or changes slowly beside the loops.
3. **Control effects grow with dynamic pressure,** so one set of gains serves every airspeed.

## Equations

### Attitude

The attitude asked for is kept within the envelope, and each error asks for a rate up to a limit:

```math
\dot\phi_c = k_\phi\left(\operatorname{clamp}(\phi_d) - \phi\right), \qquad
\dot\theta_c = k_\theta\left(\operatorname{clamp}(\theta_d) - \theta\right)
\qquad\text{(FWC-1)}
```

The pitch rate is held below what would carry the angle of attack past its limit:

```math
\dot\theta_c \le k_\theta\,(\alpha_{\max} - \alpha)
\qquad\text{(FWC-2)}
```

A banked aircraft turns, and the loops ask for the turn of the bank it has, so that they do not fight
it:

```math
\dot\psi_c = \frac{g\tan\phi}{V}
\qquad\text{(FWC-3)}
```

The three angle rates become body rates. An aircraft with a rudder also turns into the wind:

```math
\begin{aligned}
p_c &= \dot\phi_c - \dot\psi_c\sin\theta \\
q_c &= \dot\theta_c\cos\phi + \dot\psi_c\cos\theta\sin\phi \\
r_c &= -\dot\theta_c\sin\phi + \dot\psi_c\cos\theta\cos\phi + k_\beta(\beta - \beta_d)
\end{aligned}
\qquad\text{(FWC-4)}
```

### Rates

With the design airspeed $`V_0`$, each control is its trim, a feedforward for the damping of the rate
asked for, and a proportional and integral correction:

```math
\delta = \delta_0 + s\,k_f\,\omega_c + s^2\left(k_p e + k_i\!\int\! e\,dt\right),
\qquad e = \omega_c - \omega
\qquad\text{(FWC-5)}
```

```math
s = \frac{V_0}{\max(V, V_0/2)}
\qquad\text{(FWC-6)}
```

The effect of a deflection grows as $`V^2`$ and the damping it works against as $`V`$, which is why
the two parts shrink differently. An integral stands still while its control is cut by a surface's
limit.

### A pilot

Stabilized, the sticks $`\sigma`$, each from −1 to 1, set the attitude. Released, the aircraft flies its
trim; the yaw stick moves the rudder:

```math
\phi_d = \sigma_\phi\,\phi_{\max}, \qquad
\theta_d = \theta_0 + \begin{cases} \sigma_\theta(\theta_{\max} - \theta_0) & \sigma_\theta \ge 0 \\ \sigma_\theta(\theta_0 - \theta_{\min}) & \sigma_\theta < 0\end{cases}
\qquad\text{(FWC-7)}
```

Fly-by-wire, they turn the attitude held, which leads the aircraft's own by no more than 0.35 rad;
released, it stays. The yaw stick asks for sideslip:

```math
\dot\phi_d = \sigma_\phi\,\dot\phi_{\max}, \qquad \dot\theta_d = \sigma_\theta\,\dot\theta_{\max}
\qquad\text{(FWC-8)}
```

In both the throttle stick runs from idle over the trim's throttle, released, to full.

### Gains

From the [linear model](modes.md) at $`V_0`$, with $`L`$, $`M`$ and $`Z`$ the entries of its rows for
$`\dot p`$, $`\dot q`$ and $`\dot w`$: the aileron that holds a steady roll,

```math
k_{f,p} = -\frac{L_p}{L_{\delta_a}}
\qquad\text{(FWC-9)}
```

the elevator that holds a steady pitch rate once the angle of attack has settled,

```math
k_{f,q} = \frac{Z_w M_q - Z_q M_w}{M_w Z_{\delta_e} - Z_w M_{\delta_e}}
\qquad\text{(FWC-10)}
```

and for every axis, with $`b`$ the effect of its control on its rate, corrections that add the damping
$`a`$ to the airframe's own and take a lasting error out at the rate $`c`$:

```math
k_p = \frac{a}{b}, \qquad k_i = c\,k_p
\qquad\text{(FWC-11)}
```

## Validity range

- **Below the stall,** and between about 0.8 and 1.25 times the design airspeed, where the tests fly.
- **Banks up to 45°.** Past that the turn of (FWC-3) is held at the envelope's.

## Parameters

| Parameter | Value |
|---|---:|
| Loop rate | 500 Hz |
| $`k_\phi`$, $`k_\theta`$ | 4 1/s |
| $`k_\beta`$ | 2 1/s |
| Added damping $`a`$ | 8 1/s |
| $`c`$ | 3 1/s |
| Integral limit | 0.2 rad |
| $`\phi_{\max}`$ | 45° |
| $`\theta_{\min}`$, $`\theta_{\max}`$ | −20°, 25° |
| $`\dot\phi_{\max}`$, $`\dot\theta_{\max}`$ | 90, 45 °/s |
| $`\alpha_{\max}`$ | 3° short of the stall; 15° if the airframe gives none |
| Full yaw stick | 0.2 rad of rudder or sideslip |

These are our choices, not a source's: each loop is about a third as quick as the one inside it, and the
X8's servos, at 100 rad/s, are quicker than all of them.

## Implementation notes

- **Elevons serve two axes.** The controller compares the elevator and aileron it asked for with what
  the limited surfaces give, so a roll past their limits also stops the pitch loop's integral.
- **A step allocates nothing.**

## Validation

- **In closed form,** every term of (FWC-1) to (FWC-8).
- **The gains against the linear model:** the added damping, and that each feedforward leaves no moment
  in its steady motion.
- **Steps of attitude** on both aircraft at three airspeeds each, 15 to 21 m/s for the X8 and 19 to
  31 m/s for the Aerosonde: 30° of bank is overshot by less than a tenth and held within 0.6° after
  three seconds, while pitch moves by less than 3.5°.
- **Coordination:** in a 0.5 rad bank the Aerosonde's rudder keeps the sideslip below 0.2°. The X8 has
  no rudder and slips by 3°.
- **The stall:** at idle with full back stick the X8's angle of attack settles at its limit of 15°. On
  the way, as it slows, it passes the limit by 1.8°, within the margin kept from a stall.

## Limitations

- **No priority between the axes** when elevons reach their limits.
- **The limit of the angle of attack is soft,** as above: a quick pull at low speed passes it.

## References

- R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University
  Press, 2012, ch. 6.
- B. L. Stevens, F. L. Lewis, E. N. Johnson, *Aircraft Control and Simulation*, 3rd ed., Wiley, 2016,
  ch. 4.
