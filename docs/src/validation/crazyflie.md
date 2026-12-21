# Crazyflie 2.x

- **Issue:** [#29](https://github.com/MatthewK84/MJKPhysics/issues/29)
- **Files:** `airframes/crazyflie-2.toml` ([its parameters](../airframes/crazyflie-2.md)),
  `scenarios/crazyflie-hover.toml`
- **Equation prefix:** `CF`

The airframe is the Crazyflie 2.0 that Förster identified at ETH Zurich in 2015. This page
checks it against his published fits, lists the values other sources give, and says why each one
was chosen. `crates/mjk-sim/tests/crazyflie.rs` computes the numbers in the first three tables,
and fails if this page quotes others.

## Against the published identification

Förster fitted one motor's thrust to its 16-bit command $`c`$ (eq. 3.3), in newtons:

```math
f(c) = 2.130295\times10^{-11}\,c^2 + 1.032633\times10^{-6}\,c + 5.484560\times10^{-4}
\qquad\text{(CF-1)}
```

He measured the rotor's speed separately and fitted two straight lines to it (eq. 3.4), one for
each series of measurements. The simulator needs one thrust coefficient that ties the two
together, $`T = k_T\Omega^2`$, and no constant does so exactly. The file therefore takes its speed
map from the thrust fit, with the duty cycle $`d = c/65535`$:

```math
S(d) = \sqrt{f(65535\,d)/k_T}, \qquad k_T = 1.8196\times10^{-8}\ \mathrm{N\,s^2}
\qquad\text{(CF-2)}
```

The thrust at a command is then his. The value of $`k_T`$ is the one that keeps the largest
difference between $`S`$ and his second, better speed fit as small as possible.

| Check | Förster | This airframe |
|---|---:|---:|
| Hover command | 37278 | 37292 |

**Thrust.** The map has twelve points, straight between them, so it is not exactly Eq. (CF-1). It
is within 0.25 % of it from 30 % command up, and within 0.0005 N everywhere above 2 %. Förster
reports no fit error for thrust. Below command 1000 he advises taking the rotor as stopped; the
map rises in a straight line from rest there.

**Speed.** He does report the norm of the residuals of each speed fit. The norm of this airframe's
differences from each line, over the same commands from 2000 to 64 000, is smaller:

| Speed fit | His residuals | This airframe's difference |
|---|---:|---:|
| $`0.03950236\,c + 420.9420`$ rad/s | 599.6 rad/s | 288.7 rad/s |
| $`0.04076521\,c + 380.8359`$ rad/s | 471.1 rad/s | 321.9 rad/s |

At the hover command the airframe's rotors turn at 1942 rad/s. His two fits give 1894 and
1900 rad/s, about 2.4 % less.

**Torque.** The torque coefficient is $`k_Q = 0.005964552\,k_T`$, the slope of his eq. 3.5. The
fit's offset, $`1.56\times10^{-5}`$ N·m, does not fit $`Q = k_Q\Omega^2`$ and is left out. It is
3.8 % of the torque at hover.

## Against Bitcraze's thrust stand

Bitcraze published a table of its own in 2015: all four motors' thrust and mean speed, against PWM.

| PWM | Bitcraze | This airframe | Bitcraze, rpm | This airframe, rpm |
|---:|---:|---:|---:|---:|
| 6.25 % | 1.6 g | 1.9 g | 4485 | 4834 |
| 12.5 % | 4.8 g | 4.2 g | 7570 | 7174 |
| 18.75 % | 7.9 g | 6.7 g | 9374 | 9054 |
| 25 % | 10.9 g | 9.4 g | 10885 | 10751 |
| 31.25 % | 13.9 g | 12.5 g | 12277 | 12383 |
| 37.5 % | 17.3 g | 15.8 g | 13522 | 13932 |
| 43.25 % | 21.0 g | 19.1 g | 14691 | 15328 |
| 50 % | 24.4 g | 23.4 g | 15924 | 16940 |
| 56.25 % | 28.6 g | 27.5 g | 17174 | 18396 |
| 62.5 % | 32.8 g | 32.0 g | 18179 | 19842 |
| 68.75 % | 37.3 g | 36.8 g | 19397 | 21273 |
| 75 % | 41.7 g | 41.9 g | 20539 | 22691 |
| 81.25 % | 46.0 g | 47.3 g | 21692 | 24103 |
| 87.5 % | 51.9 g | 52.9 g | 22598 | 25504 |
| 93.75 % | 57.9 g | 58.9 g | 23882 | 26900 |

From 50 % PWM up, thrust agrees within 5 %. Below that, this airframe's is up to 16 % less, except
at the lowest step, where it is 0.3 g more. Its rotors turn up to 13 % faster than Bitcraze's for about the same thrust,
because Bitcraze's data give a larger thrust coefficient: $`2.15`$ to $`2.27\times10^{-8}`$ N·s²
from 50 % up, against $`1.82\times10^{-8}`$. The speeds here are Förster's.

## Values and their spread

| Quantity | Used | Others | Why |
|---|---|---|---|
| Mass | 28.0 g, Förster | 27 g, Crazyflie 2.0 datasheet and Eschmann et al.; 29 g, Crazyflie 2.1 datasheet and firmware 2026.08 | The vehicle whose thrust and inertia were measured |
| $`I_{xx}`$, $`I_{yy}`$ | 16.66 and 16.57 × 10⁻⁶ kg·m², Förster | 12.5, 13.9, 14.0 and 24.0 × 10⁻⁶ in the survey of Eschmann et al. | Measured by swinging the vehicle |
| $`I_{zz}`$ | 29.26 × 10⁻⁶ kg·m², Förster | 21.7, 23.4, 27.3 and 32.3 × 10⁻⁶ in the survey; 19.6 × 10⁻⁶, identified by Eschmann et al. | The same |
| Largest thrust of a motor | 0.160 N, Förster | 0.142 N at 93.75 % PWM, Bitcraze 2015; 0.120 N, the limit the firmware sets; 0.130 N, Eschmann et al. | The end of the same fit |
| Torque per thrust | 5.96 mm, Förster | 3.73, 4.55 and 6.25 mm, quoted or found by Eschmann et al.; 6.99 and 7.35 mm, firmware, for 2.1+ and earlier propellers | The same vehicle |
| Motor time constant | 64.7 ms, Förster's second series | 77.5 ms, his first; 72 ms, Eschmann et al.; about 73 ms, read by them from Bitcraze's step response | He recommends the second |
| Arm, center to motor | 46 mm, firmware | 92 × 92 mm “motor-to-motor”, Crazyflie 2.0 datasheet: the same, if that is the diagonal | The firmware's mixer uses it |

Förster's transfer function runs from command to thrust; the simulator lags the rotor's speed
with the same time constant. The two are the same for small changes about hover.

### Axes and products of inertia

Förster's figure 2.4 draws x to the vehicle's right, y forward and z up. Turned to FRD, his x
moment is this file's $`I_{yy}`$ and his y moment its $`I_{xx}`$.

His matrix also has products of inertia: 0.83, 0.72 and 1.80 × 10⁻⁶ kg·m². They are left out,
because their sign is ambiguous: his eq. 2.1 puts $`-I_{xy}`$ in the matrix, his script solves for
$`I_{xy}`$, and eq. 2.18 prints positive numbers in the matrix. He notes that by symmetry they
would be zero if the center of mass were at the geometric center, which he assumes. The largest
is 6 % of $`I_{zz}`$.

## Gains

The gains are the defaults of Bitcraze's firmware, release 2026.08. The firmware's rate loops
turn degrees per second into command units $`r`$, and its mixer adds or takes $`r/2`$ at each
motor for roll and pitch, and $`r`$ for yaw. The cascade here asks for angular acceleration
instead. With $`s`$ the thrust of one command unit, $`a`$ = 46 mm · sin 45° and
$`\kappa`$ = 5.96 mm the torque per thrust, a rate gain $`G`$ of the firmware becomes

```math
K_{x} = \frac{180}{\pi}\,\frac{2\,a\,s}{I_{xx}}\,G_{x}, \qquad
K_{y} = \frac{180}{\pi}\,\frac{2\,a\,s}{I_{yy}}\,G_{y}, \qquad
K_{z} = \frac{180}{\pi}\,\frac{4\,\kappa\,s}{I_{zz}}\,G_{z}
\qquad\text{(CF-3)}
```

By default the firmware compensates for the battery's voltage, which makes thrust close to linear
in command with 0.12 N at the top: $`s = 0.12/65535`$ N. Its velocity loops ask for degrees of
tilt, at $`g_0\pi/180`$ m/s² each, and for thousands of command units of thrust, at
$`4000\,s/m`$ m/s² each.

| Loop | Firmware P, I, D | Here P, I, D |
|---|---|---|
| Roll rate | 250, 500, 2.5 | 102.4 1/s, 204.9 1/s², 1.024 |
| Pitch rate | 250, 500, 2.5 | 103.0 1/s, 205.9 1/s², 1.030 |
| Yaw rate | 120, 16.7, 0 | 10.26 1/s, 1.429 1/s², 0 |
| Roll and pitch angle | 6, 3, 0 | 6 1/s |
| Yaw angle | 6, 1, 0.35 | 6 1/s |
| Horizontal velocity | 25, 1, 0 | 4.279 1/s, 0.1712 1/s², 0 |
| Vertical velocity | 25, 15, 0 | 6.540 1/s, 3.924 1/s², 0 |
| Horizontal position | 2, 0, 0 | 2 1/s |
| Vertical position | 2, 0.5, 0 | 2 1/s |

The tilt limit is the firmware's 20°. The speed limits are its 1 m/s with the 10 % it allows above.
Without battery compensation, the slope of Eq. (CF-1) at hover, $`2.62\times10^{-6}`$ N, would
replace $`s`$ and make the rate and vertical velocity gains 43 % larger.

The two controllers differ in these ways:

- The attitude and vertical position loops here have no integral or derivative terms.
- The integral limits, the angle loop's rate limits and the filter on the derivative are this
  [controller's defaults](../models/flight-control.md#parameters). The firmware does not
  limit the rates its angle loops ask for, and does not filter the derivative by default.
- The firmware runs its position and velocity loops at 100 Hz and its attitude and rate loops at
  500 Hz.

## In flight

`scenarios/crazyflie-hover.toml` takes off to 1 m, holds for 10 s and lands. It is pushed east at
0.3 m/s at 6 s and knocked 15° in roll at 10 s.

| Assertion | Limit | Worst |
|---|---:|---:|
| position before the push, 4–6 s | 0.02 m | 0.008 m |
| position after the push, 9–10 s | 0.02 m | 0.002 m |
| position after the knock, 13–14 s | 0.02 m | 0.005 m |
| tilt, whole run | 20° | 15.0°, the knock |
| landing point, last second | 0.05 m | 0.024 m |

## Known limitations

- **No flight data.** The static maps are compared with measurements; the flight is not.
- **Tier 0 rotors only.** No blade geometry is published, so thrust and torque do not change with
  climb or forward speed.
- **No drag.** Förster also identified the rotors' drag, linear in airspeed and rotor speed. The
  airframe format has no such term yet.
- **The battery does nothing.** The lag-tier motor draws no current and its speed map does not
  depend on voltage. The file gives a battery because a vehicle needs one to fly: one 240 mAh
  cell with the firmware's charge curve, which never discharges.
- **More thrust than the stock firmware allows.** The motors here reach 0.160 N; the firmware caps
  its commands at 0.12 N.
- **The rotors are level with the center of mass.** Their height above it is not published.
- **The Crazyflie 2.1+ differs.** It has other propellers, and is not identified here.

## References

- J. Förster, "System Identification of the Crazyflie 2.0 Nano Quadrocopter," B.Sc. thesis, ETH
  Zurich, 2015. <https://hdl.handle.net/20.500.11850/214143>
- J. Eschmann, D. Albani, G. Loianno, "Data-driven system identification of quadrotors subject to
  motor delays," 2024. <https://arxiv.org/abs/2404.07837>
- Bitcraze AB, `crazyflie-firmware`, release 2026.08:
  [platform defaults](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/platform/interface/platform_defaults_cf2.h),
  [mixer](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/power_distribution_quadrotor.c),
  [thrust stand table](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/docs/functional-areas/pwm-to-thrust.md),
  [battery compensation](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/docs/functional-areas/battery_compensation.md)
- Bitcraze AB, datasheets of the Crazyflie 2.0, the Crazyflie 2.1 and the propeller pack.
  <https://github.com/bitcraze/hardware>
