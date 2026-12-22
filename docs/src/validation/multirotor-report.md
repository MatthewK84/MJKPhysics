# Multirotor validation report

- **Issue:** [#31](https://github.com/MatthewK84/MJKPhysics/issues/31)
- **Command:** `mjk validate --suite multirotor`
- **Equation prefix:** `MR`

This report checks whole multirotors: the [example quadrotor](../airframes/example-quadrotor.md),
the [Crazyflie 2.x](crazyflie.md) and the [Holybro X500 V2](x500.md), each wherever it has the
data. It covers hover, induced velocity, climb, rotor drag, step responses, saturation and
endurance. The studies of the single models run again inside it, for their verdicts.

What it can't show is under [Known gaps](#known-gaps), with the size of each gap. The largest is
that no flight log is compared.

## What is checked

**Hover.** The allocator's hover speeds are given to each rotor's own model, and the thrust must
equal the weight. The vehicle then holds its position for 10 s and must not drift.

**Induced velocity.** The dynamic inflow model is stepped to its steady state under each rotor's
share of the weight. It must reach momentum theory's induced velocity for a climb at $`V`$:

```math
v_i = \sqrt{\left(\frac{V}{2}\right)^2 + v_h^2} - \frac{V}{2}, \qquad
v_h = \sqrt{\frac{T}{2\rho A}}
\qquad\text{(MR-1)}
```

The Crazyflie's blades are not described, so it has no such rotor.

**Climb.** The tier 3 rotor is trimmed to carry the same weight at each climb speed. No rotor can
use less shaft power than momentum theory's ideal one, and the power must rise with climb speed:

```math
P \ge T\,(V + v_i)
\qquad\text{(MR-2)}
```

The bound is on the whole power, not on the power added to hover's. The example's rotor adds a
little less than the ideal one at 0.5 m/s, because the losses of its blades fall as the climb
begins.

**Rotor drag.** At hover speed the in-plane drag must stay within 5 % of a line through the origin
up to 5 m/s, the criterion of the [rotor-drag study](../models/rotor-oblique.md). It is also shown
beside NASA's wind-tunnel measurements of another 10-inch rotor (Russell and others, 2016), at the
0.48 lb/ft² of dynamic pressure they used, 6.1 m/s. That comparison has no limit: the rotor is not
one of these, and a misalignment of 1° changes the drag by 1.75 % of the lift, the bars in the
plot.

**Step responses.** The Crazyflie flies Bitcraze's gains and the X500 PX4's, both as published. The
steps are those of the [flight-control study](../models/flight-control.md), which judges the
example. These gains are slower, so each step is watched for longer: 1 s for a rate, 2 s for an
attitude, 5 s for a velocity and 10 s for a position.

- **A rate step** is judged against the same loop on paper, which shares no code with the
  simulator. It has the published gains $`K_P, K_I, K_D`$ on the rate error
  $`e = 1 - \omega`$, and one motor lag $`\tau`$:

  ```math
  \tau\,\dot a = K_P\,e + K_I \int e\,dt - K_D\,\dot\omega - a, \qquad
  \dot\omega = a + \tau_r\,\dot a
  \qquad\text{(MR-3)}
  ```

  In yaw the body also feels the rotors spin up: $`\tau_r = J_r / (2 k_Q \Omega)`$. In roll and
  pitch $`\tau_r = 0`$, and so it is for the Crazyflie, whose motor model has no inertia. The
  overshoots must agree within 5 points.
- **The other steps** may overshoot by at most 25 %.
- **Every step** must end within 10 % of its size.

**Saturation.** The vehicle climbs with every rotor at the largest thrust it can hold, then is
asked for 20° of roll. The [allocator](../models/allocation.md) must give up thrust for the roll,
which must settle within 10 % in 2 s, and no rotor may pass its largest thrust. This check found a
fault: the allocator left out the motors' current limit, and the X500 swung between 17.5° and
22.6° until it was put right
([#125](https://github.com/MatthewK84/MJKPhysics/pull/125)).

**Endurance.** The X500's battery is run down at the electrical power of its hover, $`P_h`$. The
current solves the power balance at the source voltage $`V_s`$ and resistance $`R`$:

```math
V = \tfrac12\left(V_s + \sqrt{V_s^2 - 4 R P_h}\right), \qquad I = P_h / V
\qquad\text{(MR-4)}
```

The time to the cutoff voltage must be within 10 % of Holybro's "~18 minutes" on a 5000 mAh pack
with no payload.

## How the limits were set

The limits on hover, induced velocity, rotor drag, the ends of the steps, the roll at full thrust
and the rotors' thrust were set before their results were seen. The others were not:

| Limit | What had been seen |
|---|---|
| Climb power above (MR-2) | It replaced a limit on the power added to hover's, which the example missed by 3 % at 0.5 m/s. That limit was not a bound of momentum theory. |
| Rate steps within 5 points of (MR-3) | It replaced a limit of 25 % on their overshoot, which the published gains miss in roll and pitch with these motors. The reaction $`\tau_r`$ was added after the X500's yaw step differed by 15 points without it. |
| Endurance within 10 % | The [X500's page](x500.md) already gave 17.2 min, from a separate sum over the charge instead of over time. |

## Results

{{#include multirotor.md}}

*Generated by `mjk validate --suite multirotor`. A test fails if this page no longer matches the
code, and CI requires the WebAssembly build to print the same bytes.*

## References

- M. Faessler, A. Franchi, D. Scaramuzza, "Differential flatness of quadrotor dynamics subject to
  rotor drag for accurate tracking of high-speed trajectories," *IEEE Robotics and Automation
  Letters*, vol. 3, no. 2, pp. 620–626, 2018, [arXiv:1712.02402](https://arxiv.org/abs/1712.02402).
- Holybro, [PX4 Development Kit X500 v2](https://docs.holybro.com/drone-development-kit/px4-development-kit-x500v2),
  the hover time.
- J. G. Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge University Press,
  2006. Momentum theory in climb (Ch. 2).
- C. Russell, J. Jung, G. Willink, B. Glasner, "Wind tunnel and hover performance test results for
  multicopter UAS vehicles," *AHS 72nd Annual Forum*, West Palm Beach, 2016,
  [NASA](https://rotorcraft.arc.nasa.gov/Publications/files/72-2016-374.pdf). Figures 31 and 32,
  the points at 0° of pitch read from the drawing. A work of the U.S. Government, not subject to
  copyright.
