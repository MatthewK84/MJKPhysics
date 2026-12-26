# Fixed-wing propulsion and plant

- **Issues:** [#46](https://github.com/MatthewK84/MJKPhysics/issues/46),
  [#54](https://github.com/MatthewK84/MJKPhysics/issues/54)
- **Code:** `mjk_aero::rotor::AdvancePropeller`, `mjk_aero::propulsion::SteadyMotor`,
  `mjk_sim::flight::fixed_wing::{FixedWingPlant, Propulsor, OpenLoopWing}`
- **Equation prefix:** `FWP`

## Summary

What pushes a fixed-wing aircraft, and the aircraft as one system: the rigid body, the
[air's loads](fixed-wing-aero.md) on it, its propeller, motor and supply, and its
[control surfaces](actuators.md).

The propeller is given by polynomials in the advance ratio, as both sources give theirs, or by any
of the [rotor tiers](rotor-tiers.md). Its speed is a state, driven by the [motor](motor.md) and
[battery](battery.md) the multirotors use, or always the steady one, as in the textbook. The second
is an alternate tier for direct comparison with the textbook, and the only one an airframe without a
propeller inertia can have.

## Assumptions

1. **The propeller sees the airspeed,** not its part along the shaft, as both sources define the
   advance ratio. At cruise angles the difference is under 1 %.
2. **Thrust along the shaft and torque about it only,** with polynomials. There is no in-plane force
   and no wash over the wing or tail.
3. **One propeller.**
4. **The air's density is fixed** for the flight. The air is still unless the flight is given
   [wind](wind.md), which is held over each step of 1 ms.
5. **The steady tier's motor has no inertia,** current limit or one-way current, and its supply has
   a fixed voltage.

## Equations

### Propeller

With $`n = \Omega/2\pi`$ and the diameter $`D`$, the advance ratio is

```math
J = \min\!\left(\frac{V_a}{nD},\ 2\right)
\qquad\text{(FWP-1)}
```

and the coefficients are cubics in it, so that

```math
\begin{aligned}
T &= \rho D^2\left[c_0 (nD)^2 + c_1 (nD) V_a + (c_2 + c_3 J)\,V_a^2\right] \\
Q &= \rho D^3\left[d_0 (nD)^2 + d_1 (nD) V_a + (d_2 + d_3 J)\,V_a^2\right]
\end{aligned}
\qquad\text{(FWP-2)}
```

Below $`J = 2`$ this is exactly $`T = \rho n^2 D^4 C_T(J)`$ and $`Q = \rho n^2 D^5 C_Q(J)`$, written
without a division by $`n`$. A quadratic needs no limit. A cubic term would grow without end as a
propeller stops in the wind; with $`J`$ held there, its loads grow with the airspeed squared, as drag
does. The limit is far above the advance ratio of no thrust, which is under 1 for both aircraft.

### Steady speed

The textbook's motor turns at the speed where its torque at the voltage $`V`$ equals the
propeller's:

```math
\frac{\rho D^5 d_0}{4\pi^2}\,\Omega^2
+ \left(\frac{\rho D^4 d_1 V_a}{2\pi} + \frac{1}{K_v^2 R}\right)\Omega
+ \left(\rho D^3 d_2 V_a^2 - \frac{V}{K_v R} + \frac{I_0}{K_v}\right) = 0
\qquad\text{(FWP-3)}
```

Calling its coefficients $`a`$, $`b`$ and $`c`$, the speed is the positive root, written without
cancellation:

```math
\Omega = \begin{cases} \dfrac{-2c}{b + \sqrt{b^2 - 4ac}} & c < 0 \\ 0 & c \ge 0 \end{cases}
\qquad\text{(FWP-4)}
```

Where $`c \ge 0`$, the motor's friction is more than the voltage and the wind can overcome. The torque
may not have a cubic term, which would leave no such closed form; neither source's has one.

### On the airframe

A propeller at $`\mathbf r`$ from the center of mass pushes along the unit axis $`\mathbf a`$ and turns
about it in the sense $`s = +1`$ (counterclockwise seen from ahead of the thrust) or $`-1`$. With the
turning inertia $`I_p`$:

```math
\mathbf F_b = T\,\mathbf a, \qquad
\mathbf M_b = \mathbf r \times T\,\mathbf a - s\,Q\,\mathbf a
- s\,I_p\,\dot\Omega\,\mathbf a - \boldsymbol\omega \times s\,I_p\,\Omega\,\mathbf a
\qquad\text{(FWP-5)}
```

These are the torque's reaction, the reaction to spinning the propeller up, and its gyroscopic
moment. Where the speed is a state,

```math
I_p\,\dot\Omega = \tau_m(\Omega, V) - Q
\qquad\text{(FWP-6)}
```

with the motor's torque of (MOT-3) at the bus voltage of (BAT-6). The steady tier has no $`I_p`$ and
keeps only the first two terms of the moment.

### The aircraft

The state is the rigid body, the battery and propeller speed, and the servos:

```math
\mathbf y = \left(\mathbf p_w,\ \mathbf v_w,\ \mathbf q_{wb},\ \boldsymbol\omega_b;\ \text{battery},\ \Omega;\ 
\delta_i,\ \dot\delta_i\right)
\qquad\text{(FWP-7)}
```

```math
m\,\dot{\mathbf v}_w = \mathbf R_{wb}\left(\mathbf F_{\text{air}} + \mathbf F_{\text{prop}}\right) + m\,\mathbf g,
\qquad
\mathbf J\,\dot{\boldsymbol\omega} + \boldsymbol\omega \times \mathbf J\,\boldsymbol\omega
= \mathbf M_{\text{air}} + \mathbf M_{\text{prop}}
\qquad\text{(FWP-8)}
```

### Wind

The coefficients describe the whole aircraft, so it meets one wind, that at its center of mass. The
gusts' variation over it counts as a rotation of the air, $`\boldsymbol\Omega_w`$ of Eq. (WIND-21), as the
military specification has it. The [air's loads](fixed-wing-aero.md) are found with the velocity and the
rates through the air:

```math
\mathbf v_a = \mathbf R_{wb}^T\left(\mathbf v_w - \mathbf w_w(\mathbf 0)\right)
\qquad\text{(FWP-9)}
```

```math
\boldsymbol\omega_a = \boldsymbol\omega_b - \mathbf R_{wb}^T\,\boldsymbol\Omega_w
\qquad\text{(FWP-10)}
```

A propeller given by polynomials takes the airspeed $`\lVert\mathbf v_a\rVert`$. One of another tier meets
the wind at its own hub, as a [multirotor's](vehicle.md#wind) do.

The surfaces' angles become elevator, aileron and rudder by (ACT-7), and the propeller's thrust
coefficient goes to the drag of (FWA-6) for an aircraft whose source has that term.

## Validity range

- **Advance ratio:** from 0 to a little past the ratio of no thrust, where the propellers were
  measured. Beyond it, and for a propeller the wind turns, the loads are extrapolated.
- **Flow along the shaft.** At high angles of attack a propeller also has in-plane forces; use tier
  `bemt-oblique` for a propeller whose blades are known.
- **Tail-first flight** is outside: the airspeed has no sign here.

## Parameters

| Symbol | Field | Aerosonde | Skywalker X8 (2025) |
|---|---|---:|---:|
| $`D`$ | `propellers.<key>.diameter` | 20 in | 14 in |
| $`c_0 \ldots c_3`$ | `polynomials.thrust` | 0.09357, −0.06044, −0.1079, 0 | 0.1400, −0.0300, −0.2370, 0.0847 |
| $`d_0 \ldots d_3`$ | `polynomials.torque` | 0.005230, 0.004970, −0.01664, 0 | 0.0082, 0.0112, −0.0211, 0 |
| $`K_v`$ or $`1/K_v`$ | `motors.<key>.kv`, `back_emf` | 145 rpm/V | 0.0157 V·s/rad |
| $`R`$, $`I_0`$ | `resistance`, `no_load_current` | 42 mΩ, 1.5 A | 17 mΩ, 0 A |
| $`I_p`$ | `propellers.<key>.inertia` | not published | $`3.46\times10^{-4}`$ kg·m² |
| voltage | `supply.voltage` | 44.4 V | 15.8 V |

## Implementation notes

- **A supply of fixed voltage is a battery** without resistance whose voltage does not depend on its
  charge, so one bus serves both.
- **A rotor tier in place of the polynomials** goes through the multirotor's load assembly as a
  vehicle of one rotor, without its ground effect: that model is for a hovering rotor's downwash.
- **The duty cycle and surface commands are held for the step.** `OpenLoopWing` passes the throttle
  through the ESC and the controls through the mix each tick, and settles the servos and the battery's
  cutoff after it.
- **The wind is found once a tick**, before the controllers run, so what they read is what the aircraft
  meets. Without a wind the path is the same as before, bit for bit.
- **A step allocates nothing.**

## Validation

- **Thrust against airspeed at fixed throttle.** A separate program balances the published torques by
  bisection, with $`T = \rho n^2 D^4 C_T(J)`$ as printed, at half and full throttle and six airspeeds
  for each aircraft. The steady tier's speed, thrust and torque agree to $`10^{-11}`$, and the dynamic
  tier's motor, started from rest, settles at the same speed to $`10^{-7}`$ rad/s.
- **Moments.** On the X8 the reaction rolls the airframe left, and the reaction to spin-up and the
  gyroscopic moment are $`-[I_p\dot\Omega,\ I_p\Omega r,\ -I_p\Omega q]`$, its paper's equation 11 on
  the airframe.
- **Tiers.** The X8's polynomials written as a table and flown at tier `table` give the same loads at
  the table's points.
- **Dynamics.** The rates satisfy (FWP-8) for a turning, slipping aircraft; a second of flight agrees
  between the quaternion's chart and the Lie group's; and at rest without power the aircraft falls at
  $`g`$.

- **Wind.** In a wind that is the same everywhere, five seconds of an unsteady, open-loop flight are still
  air's flight carried along, to $`10^{-8}`$ m. Air that turns has the loads of the aircraft turning that
  much slower.

Full throttle, from the reference program:

| Aerosonde, $`V_a`$ (m/s) | 0 | 10 | 20 | 25 | 30 | 40 |
|---|---:|---:|---:|---:|---:|---:|
| Thrust (N) | 84.6 | 70.3 | 50.1 | 37.8 | 23.9 | −8.7 |

| X8, $`V_a`$ (m/s) | 0 | 8 | 14 | 18 | 22 | 26 |
|---|---:|---:|---:|---:|---:|---:|
| Thrust (N) | 58.0 | 52.6 | 46.8 | 42.1 | 37.0 | 31.5 |

## Limitations

- **No throttle lag beyond the motor's.** The X8's paper adds 0.05 s of delay and a time constant of
  0.2 s, which its airframe file does not have yet.
- **No takeoff or landing:** there is no ground contact.
- **Shear does not roll the aircraft.** The steady wind's growth with height is not part of
  $`\boldsymbol\Omega_w`$: a banked wing's upper tip meets the same wind as its lower one.

## References

- R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University
  Press, 2012, ch. 4, with its supplement on the propeller and motor.
- B. Løw-Hansen et al., "Modeling and identification of a small fixed-wing UAV using estimated
  aerodynamic angles," *CEAS Aeronautical Journal*, 2025.
  [doi:10.1007/s13272-025-00816-3](https://doi.org/10.1007/s13272-025-00816-3)
