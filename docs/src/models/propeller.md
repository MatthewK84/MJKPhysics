# Propeller (BEMT)

- **Issue:** [#21](https://github.com/MatthewK84/MJKPhysics/issues/21)
- **Code:** `mjk_aero::rotor::{Polar, Blade, Propeller}`, `mjk_sim::validation::propeller`
- **Equation prefix:** `BEMT`

## Summary

Blade element momentum theory (BEMT) gives a propeller's thrust, torque and power from its
geometry and its airfoil, in hover and in axial climb or descent. The blade is cut into annuli.
On each annulus, the thrust that the blade elements produce from their lift and drag must equal
the thrust that momentum theory gives for the same induced velocity. That one equation, in the
induced velocity, is solved on every annulus, and the annuli are summed.

The model is the axial tier of the rotor ladder. Edgewise flow, flapping and dynamic inflow
extend it on the [oblique-flow page](rotor-oblique.md)
([#22](https://github.com/MatthewK84/MJKPhysics/issues/22)); the simpler tiers and
the choice between them are on the page about [rotor tiers](rotor-tiers.md). The airfoil comes from a polar
table: lift and drag against angle of attack and Reynolds number, extended past the table's ends
by Viterna's flat-plate model so that every angle has a value.

## Assumptions

1. **The flow is axial.** The free stream is along the rotor's axis; edgewise flow is on the
   [oblique-flow page](rotor-oblique.md).
2. **Annuli are independent.** Each annulus balances its own momentum; there is no radial flow.
3. **Swirl is neglected.** The wake does not rotate, so the tangential velocity at the blade is
   $`\Omega r`$. For lightly loaded propellers the swirl velocity is a few percent of
   $`\Omega r`$.
4. **Prandtl's losses** stand in for the finite number of blades, at the tip and the root.
5. **The flow is incompressible.** The tip Mach number is flagged above 0.3.
6. **The airfoil is the same at every station,** and its polar is two-dimensional and steady:
   no rotational stall delay and no unsteady aerodynamics.
7. **Viterna's flat-plate model** describes the section past the table's last angle, with the
   maximum drag set by the blade's aspect ratio, taken as $`R/c_{0.75}`$.
8. **The rotor turns,** $`\Omega > 0`$. A stopped rotor is outside the model.

## Equations

### Annuli

The blade from the root radius $`r_h`$ (the first station) to the tip $`R`$ is cut into $`N`$
equal annuli. Annulus $`i`$ has width $`\Delta r`$ and midpoint $`r_i`$, where chord $`c`$ and
twist $`\theta`$ are linear between the published stations:

```math
\Delta r = \frac{R - r_h}{N}, \qquad r_i = r_h + \left(i + \tfrac12\right)\Delta r,
\quad i = 0, \dots, N - 1
\qquad\text{(BEMT-1)}
```

### Blade element

With the axial velocity $`V`$ (positive in climb) and induced velocity $`v`$, both along the
direction the air moves through the disk, the velocities at the blade, the inflow angle
$`\phi`$, the angle of attack and the Reynolds number are

```math
U_P = V + v, \quad U_T = \Omega r, \quad W^2 = U_P^2 + U_T^2, \quad
\phi = \operatorname{atan2}(U_P, U_T), \quad \alpha = \theta - \phi, \quad
\mathrm{Re} = \frac{\rho W c}{\mu}
\qquad\text{(BEMT-2)}
```

The $`B`$ blade elements of one annulus give thrust and torque

```math
\Delta T_{\text{BE}} = \tfrac12 \rho W^2 B c\left(C_l\cos\phi - C_d\sin\phi\right)\Delta r,
\qquad
\Delta Q = \tfrac12 \rho W^2 B c\left(C_l\sin\phi + C_d\cos\phi\right) r\,\Delta r
\qquad\text{(BEMT-3)}
```

### Momentum

Momentum theory for the annulus, with the loss factor $`F`$:

```math
\Delta T_{\text{M}} = 4\pi\rho\, r F\,\left|V + v\right| v\,\Delta r
\qquad\text{(BEMT-4)}
```

The absolute value keeps the windmill-brake state, where $`V + v < 0`$, on the same equation
(Leishman, 2006, Ch. 2).

### Losses

Prandtl's tip loss, with $`\sin\phi`$ held above $`10^{-9}`$ so that $`F \to 1`$ as the inflow
vanishes:

```math
F_{\text{tip}} = \frac{2}{\pi}\arccos\!\left(e^{-f}\right), \qquad
f = \frac{B}{2}\,\frac{R - r}{r\,\left|\sin\phi\right|}
\qquad\text{(BEMT-5)}
```

and the root loss, the same function of the distance from the root:

```math
F_{\text{root}} = \frac{2}{\pi}\arccos\!\left(e^{-g}\right), \qquad
g = \frac{B}{2}\,\frac{r - r_h}{r_h\left|\sin\phi\right|}, \qquad
F = F_{\text{tip}}\,F_{\text{root}}
\qquad\text{(BEMT-6)}
```

### Polar

Each row of the polar is one Reynolds number, sampled every $`\Delta\alpha`$ from
$`\alpha_0`$. Between samples the coefficients are linear:

```math
C(\alpha) = C_k + \left(C_{k+1} - C_k\right)\frac{\alpha - \alpha_k}{\Delta\alpha}, \qquad
\alpha_k \le \alpha < \alpha_{k+1}
\qquad\text{(BEMT-7)}
```

Between rows they are linear in Reynolds number; outside the rows the nearest row is used, and
the annulus is flagged:

```math
C(\alpha, \mathrm{Re}) = C_j(\alpha) + \left(C_{j+1}(\alpha) - C_j(\alpha)\right)
\frac{\mathrm{Re} - \mathrm{Re}_j}{\mathrm{Re}_{j+1} - \mathrm{Re}_j}
\qquad\text{(BEMT-8)}
```

### Viterna extension

Past a row's last angle $`\alpha_s`$, Viterna and Janetzke's flat-plate model takes over. Its
drag at 90° depends on the aspect ratio $`\mathrm{AR}`$, capped at 50:

```math
C_{d,\max} = 1.11 + 0.018\,\mathrm{AR}
\qquad\text{(BEMT-9)}
```

Its constants make lift and drag continuous at the anchor $`(\alpha_s, C_{l,s}, C_{d,s})`$:

```math
A_2 = \left(C_{l,s} - C_{d,\max}\sin\alpha_s\cos\alpha_s\right)
\frac{\sin\alpha_s}{\cos^2\alpha_s}, \qquad
B_2 = \frac{C_{d,s} - C_{d,\max}\sin^2\alpha_s}{\cos\alpha_s}
\qquad\text{(BEMT-10)}
```

From $`\alpha_s`$ to 90°:

```math
C_l = \tfrac12 C_{d,\max}\sin 2\alpha + A_2\frac{\cos^2\alpha}{\sin\alpha}, \qquad
C_d = C_{d,\max}\sin^2\alpha + B_2\cos\alpha
\qquad\text{(BEMT-11)}
```

From 90° to 180° the flow meets the trailing edge. The model mirrors (BEMT-11) about 90° with
70 % of the lift, reversed in sign, and below $`180° - \alpha_s`$ takes the lift linearly to zero
at 180° with the anchor's drag, with $`\beta = 180° - \alpha`$:

```math
C_l(\alpha) =
\begin{cases}
-0.7\,C_l^{(11)}(\beta), & \beta \ge \alpha_s \\
-0.7\,C_{l,s}\,\beta/\alpha_s, & \beta < \alpha_s
\end{cases}
\qquad
C_d(\alpha) =
\begin{cases}
C_d^{(11)}(\beta), & \beta \ge \alpha_s \\
C_{d,s}, & \beta < \alpha_s
\end{cases}
\qquad\text{(BEMT-12)}
```

Below the row's first angle the same construction is used with the signs of the angle and the
lift reversed, anchored at the first sample:

```math
C_l(\alpha) = -C_l^{+}(-\alpha), \qquad C_d(\alpha) = C_d^{+}(-\alpha), \qquad \alpha < \alpha_0
\qquad\text{(BEMT-13)}
```

where $`C^{+}`$ is (BEMT-11) and (BEMT-12) anchored at $`(-\alpha_0, -C_{l,0}, C_{d,0})`$.

### Solving each annulus

On each annulus the residual is the blade elements' thrust less the momentum thrust, and the
root is sought in a bracket on the induced velocity that depends on the direction of the flow
through the disk:

```math
R(v) = \Delta T_{\text{BE}}(v) - \Delta T_{\text{M}}(v),
\qquad
\left[v_{\text{lo}}, v_{\text{hi}}\right] =
\begin{cases}
\left[0,\; -V/2\right] & V < 0 \text{ and } R(-V/2) \le 0 \\
\left[\max(-V/2,\, -V),\; \Omega r\tan\phi_{\max} - V\right] & \text{otherwise}
\end{cases}
\qquad\text{(BEMT-14)}
```

with $`\tan\phi_{\max} = 100`$, an inflow angle of 89.4°.

- **Flow down through the disk** (climb, hover, and descent too slow for the next case). At the
  low end the far wake would just stop ($`v = -V/2`$ in climb) or the flow through the disk
  stops ($`v = -V`$ in descent), and at the high end the inflow is within 0.6° of the axis, so
  the section meets the air far below its chord line and pushes backward while the momentum
  thrust is large: $`R(v_{\text{lo}}) \ge 0 \ge R(v_{\text{hi}})`$ for any blade twisted below
  89.4° and any speed below 100 Ωr.
- **Flow up through the disk,** the windmill-brake state. In descent the momentum thrust of
  (BEMT-4) with the flow coming up through the disk is largest at $`v = -V/2`$; where it can
  carry the blade elements' thrust there, $`R(-V/2) \le 0`$, the root on that branch, between no
  induced velocity and $`-V/2`$, is taken. This is momentum theory's windmill-brake solution, the
  smaller of its two roots. Each annulus decides for itself, so in a fast descent a heavily
  loaded annulus can stay on the other branch.

If $`R(v_{\text{lo}}) \ge 0 \ge R(v_{\text{hi}})`$, 60 halvings narrow the bracket, which for a
subsonic blade is under $`4\times10^{4}`$ m/s wide, to under $`4\times10^{-14}`$ m/s. Otherwise
the end with the smaller $`|R|`$ is used and the annulus is flagged. Loads come from (BEMT-3) at
the solved $`v`$.

### Totals and coefficients

With $`n = \Omega/2\pi`$ and $`D = 2R`$:

```math
T = \sum \Delta T_{\text{BE}}, \quad Q = \sum \Delta Q, \quad P = Q\Omega, \quad
C_T = \frac{T}{\rho n^2 D^4}, \quad C_P = \frac{P}{\rho n^3 D^5}, \quad J = \frac{V}{nD}
\qquad\text{(BEMT-15)}
```

In hover with positive thrust and power, the figure of merit compares the ideal induced power
with the shaft power. The same hover induced velocity $`v_h`$, from the present thrust, bounds
the vortex-ring band, which is flagged:

```math
v_h = \sqrt{\frac{|T|}{2\rho\pi R^2}}, \qquad
\mathrm{FM} = \frac{T v_h}{P}, \qquad
\text{vortex ring: } -2 \le \frac{V}{v_h} < 0
\qquad\text{(BEMT-16)}
```

### A closed form for the solver

A rotor can be built so that the exact solution is known: for a chosen uniform induced velocity
$`v`$ in hover, with no losses, $`C_l = 2\pi\alpha`$ and no drag, set each annulus's twist to
the inflow angle plus the angle of attack whose lift balances (BEMT-3) against (BEMT-4):

```math
\theta(r) = \operatorname{atan2}(v, \Omega r) + \frac{1}{2\pi}\,
\frac{8\pi r v^2}{B c\,W^2\cos\phi}
```

Then $`v`$ solves every annulus, and because the midpoint sum of $`r\,\Delta r`$ is exact,

```math
T = 2\pi\rho v^2 R^2\left(1 - \frac{r_h^2}{R^2}\right), \qquad P = T v, \qquad
\mathrm{FM} = \sqrt{1 - \frac{r_h^2}{R^2}}
```

This is the ideally twisted rotor of Leishman (2006, §3.3) without the small-angle
approximation.

## Validity range

- **Axial flow,** hover to climb, and descent faster than twice the hover induced velocity
  (the windmill-brake state). Descent within $`-2 \le V/v_h < 0`$ returns a result flagged
  `vortex_ring_state`; momentum theory does not hold there.
- **Tip Mach number up to 0.3;** above it the result is flagged `tip_mach_above_limit`.
- **Reynolds numbers within the polar's rows;** annuli outside are counted in
  `reynolds_out_of_range`, and the nearest row is used.
- **Every annulus bracketed;** an annulus whose residual does not change sign is counted in
  `unbracketed`.
- **The rotor turns:** $`\Omega \le 0`$ is an error.

`Validity::is_valid` is true only when nothing is flagged. Nothing is clamped silently.

## Parameters

| Symbol | Meaning | Unit | Typical value | Source |
|---|---|---|---|---|
| $`R`$ | Tip radius | m | 0.127 (10-inch) | Manufacturer |
| $`B`$ | Number of blades | — | 2 | Manufacturer |
| $`(r/R, c/R, \theta)`$ | Stations: radius, chord, twist; 2 to 64 | —, —, rad | UIUC geometry files | Measured geometry |
| $`N`$ | Annuli, 1 to 64 | — | 40 | Model choice |
| Polar | Rows of $`C_l, C_d`$ against $`\alpha`$; 1 to 8 rows of 2 to 96 points | — | XFOIL or wind tunnel | Per airfoil |
| $`\mathrm{AR}`$ | Aspect ratio for Viterna | — | $`R/c_{0.75} \approx 5`$ | Geometry |

Each row of a polar must run from below 0° to above 0°, within ±90°.

## Implementation notes

- **Fixed storage.** Stations, annuli and polars live in fixed-size arrays (64 stations, 64
  annuli, 8 × 96 polar samples), so a propeller is `Copy` and a solve never allocates; a test
  counts allocations over 1000 solves.
- **Uniform angle steps** make the table lookup a division, not a search.
- **Fixed work.** Every annulus takes 60 halvings after two bracket evaluations, and one more in
  descent to choose the branch: at most 63 residuals and one load evaluation, so the cost of a
  solve is bounded. With 40 annuli that is about 2500 polar lookups.
- **Deterministic.** Transcendental functions come from `libm`, so a solve gives the same bits
  on every platform.
- **Interpolation of the blade.** Chord and twist are linear between stations; the annuli start
  at the first station.

## Validation

### The solver against a closed form

The uniform-inflow rotor above, with 40 annuli, $`v`$ = 5 m/s and $`\Omega`$ = 600 rad/s, gives
thrust, power and figure of merit within $`10^{-12}`$ relative of the closed form. Other unit
tests check the polar's interpolation in angle and Reynolds number, the continuity of the
Viterna extension at both table ends and at $`180° - \alpha_s`$, its drag of
$`C_{d,\max}`$ at ±90°, the definitions of $`C_T`$, $`C_P`$ and $`J`$, the flags, and that a
solve repeats to the bit. A property test, over 256 random speeds from 3000 to 7000 rpm and pairs
of climb speeds from 0 to 20 m/s, checks that thrust falls as climb speed rises, as momentum
theory requires.

### The solver against an independent reference

The closed form has no losses, no drag and one Reynolds number. A second test writes (BEMT-2) to
(BEMT-6) out again, separately from the engine, with a polar whose lift slope and drag change with
Reynolds number, and finds each annulus's root by a scan in 1 mm/s steps and 200 halvings. On
the 10-inch geometry, with each combination of Prandtl's losses, in hover, in climb, past zero
thrust to an advance ratio of 1.9, and in descent at 20 and 35 m/s, the engine's thrust and
torque agree with the reference within $`10^{-9}`$ relative, with every annulus bracketed.
Other tests take a blade below zero lift, which no bracket can hold, and a polar whose rows miss
every annulus's Reynolds number, and check that every annulus is counted.

### Two propellers against the UIUC measurements

`mjk validate propeller` builds two propellers from the UIUC Propeller Data Site's geometry and compares
them with the site's static and wind-tunnel data. Nothing is fitted to the measurements:

- **The DA4002 9×6.75** is UIUC's own design, printed to test how thrust changes with Reynolds number
  (Deters, Ananda and Selig, 2014). Its airfoil, the SDA1075, is published, and runs along the blade
  except near the hub. The blade's shape is the one measured on the print, whose twist is up to 1.8°
  more than designed on the outer half.
- **The APC Slow Flyer 10×4.7** (Brandt and Selig, 2011) is a real drone propeller. APC's
  geometry file names the Eppler E63 out to 98 % of its radius, blending from there to an NACA 4412
  at the very tip. Over the outer 60 % of the blade it gives a thickness of 4.25 %, close to the
  E63's own 4.27 %. Kutty and Rajendran (2017) name the E63 too. The model uses it at every station,
  a choice made before any comparison, and the blade shape that UIUC measured.
- **The airfoil data** are XFOIL 6.99 runs with Ncrit 9, at Reynolds numbers from 15 000 to 100 000 for
  the SDA1075 and from 20 000 to 200 000 for the E63. `crates/mjk-sim/src/airfoils/xfoil/` holds the
  coordinates, every converged point and the script that produces them.
- **The air** is the standard atmosphere at sea level.
- **The criterion,** fixed before the comparison: $`|\Delta C_T| \le 0.10\,C_{T,\text{static}}`$,
  with the static $`C_T`$ measured at the same speed, so the allowance does not vanish where the
  measured thrust crosses zero. The relative error is shown where the measured $`C_T`$ is above
  0.02.

The Slow Flyer's static points and climb trend decide the study's result. The other points are reported
beside them, because the model does not meet the criterion there yet.

{{#include ../validation/propeller.md}}

### What the study shows

**The solver is right where the airfoil data are.** At about 4000 rpm and up, and below an advance ratio
of 0.7, all 38 of the DA4002's wind-tunnel points are within the allowance, by a third of it on
average. The Slow Flyer's static points pass too, 1 % to 8 % below the measurements.

**The model loses thrust too soon** in two places, always on the low side:

- **At high advance ratio.** The outer blade then works near and below zero angle of attack, where
  XFOIL's lift drops much faster than thin-airfoil theory says. The DA4002 stops pulling at $`J \approx 0.83`$ in the model and
  at 0.89 in the tunnel, at 5064 rpm. The Slow Flyer stops near 0.50 and 0.65.
- **At low speed.** Below about 3500 rpm the DA4002's blade works at Reynolds numbers under about 45 000. XFOIL's flow
  separates there and stays separated, and the model gives as little as two thirds of the measured static thrust.

**For the DA4002, XFOIL is the cause.** Its section is 12 % thick, and a measured airfoil of that
thickness shows the error directly. UIUC tested a Clark-Y at Reynolds numbers of about 60 000, 82 000 and
99 000 (Selig, Donovan and Fraser, 1989). At −2° the tunnel gave lift coefficients of 0.00, 0.10 and
0.10. XFOIL, with that model's measured coordinates and the settings used here, gives −0.28, −0.13 and −0.06.

UIUC's own blade element program shows the same gap. With XFOIL data for the same airfoil, its thrust
at 5000 rpm runs out near $`J = 0.78`$ (Deters, Ananda and Selig, 2014, Figure 33). So the DA4002's gap is
in the airfoil data, not in this solver. Closing it needs airfoil data measured at these Reynolds
numbers, or a better method than XFOIL's:
[#102](https://github.com/MatthewK84/MJKPhysics/issues/102).

**The Slow Flyer's twist is uncertain.** APC's file gives the outer blade more twist than UIUC
measured: 11.28° against 10.27° at 75 % of the radius, and 9.21° against 7.27° at 90 %. UIUC's
measurements were published in 2011 and APC's file is from 2026, so the design may have changed.
Nothing here says which shape the tested propeller had.

The model was run once with APC's chord and twist, outside the table above. Of the 68 wind-tunnel
points, 16 were within the allowance in place of 1. Thrust ran out near $`J = 0.53`$ in place of 0.50,
where the tunnel gave 0.65, and the static thrust was 3 % to 9 % too high in place of 1 % to 8 % too low.
So the twist may explain a small part of the gap.

**The rest of the Slow Flyer's gap is unexplained,** and XFOIL does not seem to be its main cause. The E63
itself has not been measured, but UIUC tested two airfoils nearly as thin and about as curved (Lyon and
others, 1997). At −2°, and Reynolds numbers of about 60 000 and 100 000, the lift coefficients were:

| Airfoil | Thickness | Camber | Tunnel | XFOIL |
|---|---:|---:|---:|---:|
| BW-3 | 5.0 % | 5.6 % | −0.05, −0.12 | −0.06, −0.01 |
| Göttingen 417a, a curved plate | 3.4 % | 5.8 % | −0.22, −0.16 | −0.11, −0.08 |

So a thin airfoil really does lose its lift just below 0°, and there XFOIL gives as much lift as the
tunnel or more. Two causes remain possible: a blade shape other than the one used here, and flow over a
turning blade that a still airfoil in a wind tunnel does not show.

**The climb trend.** Thrust falls with climb speed at every run of the Slow Flyer. For the DA4002 it rises
by up to 0.5 % between some neighboring steps below $`J = 0.12`$, at 4000 rpm and up. The steep inner
blade is stalled there, and a stalled section may gain lift as its angle falls, so momentum theory's
trend does not hold.

*Generated by `mjk validate propeller`. A test fails if this table no longer matches the code,
and CI requires the WebAssembly build to print the same bytes.*

## Limitations

- **One airfoil for the whole blade,** and its polars are two-dimensional XFOIL results at low
  Reynolds number, where XFOIL is least reliable. With them the model falls short of the measured
  thrust at high advance ratio and at low Reynolds number (see the validation above).
- **Descent is solved annulus by annulus.** In a fast descent each annulus takes the
  windmill-brake root where momentum theory has one; the vortex-ring band is flagged, not
  modeled.
- **No swirl, no stall delay, no compressibility.**
- **Axial flow only;** edgewise flow, flapping and dynamic inflow are on the
  [oblique-flow page](rotor-oblique.md).
- **No wake beyond the rotor's own.** What one rotor does to the air of the next is not modeled.

## References

- J. G. Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge University Press,
  2006. Momentum theory in climb and descent (Ch. 2), blade element momentum theory, Prandtl's
  tip loss and the ideally twisted rotor (Ch. 3).
- J. B. Brandt, M. S. Selig, "Propeller performance data at low Reynolds numbers," 49th AIAA
  Aerospace Sciences Meeting, AIAA 2011-1255, 2011.
- UIUC Propeller Data Site, volume 1, https://m-selig.ae.illinois.edu/props/propDB.html: files
  `apcsf_10x4.7_geom.txt`, `apcsf_10x4.7_static_kt0835.txt`, `apcsf_10x4.7_kt0836_4014.txt`,
  `apcsf_10x4.7_kt0837_5018.txt`, `apcsf_10x4.7_rd0840_6020.txt` and
  `apcsf_10x4.7_rd0842_6513.txt`.
- R. W. Deters, G. K. Ananda, M. S. Selig, "Reynolds number effects on the performance of small-scale
  propellers," 32nd AIAA Applied Aerodynamics Conference, AIAA 2014-2151, 2014. The DA4002 (Section III),
  the SDA1075's coordinates (Table 4) and the calculation with XFOIL data (Figures 30 to 36).
- UIUC Propeller Data Site, volume 2, https://m-selig.ae.illinois.edu/props/volume-2/propDB-volume-2.html:
  files `da4002_geom.txt`, `da4002_9x6.75_geom.txt`, `da4002_9x6.75_static_1107rd.txt`,
  `da4002_9x6.75_1100md_2013.txt`, `da4002_9x6.75_1101md_3030.txt`, `da4002_9x6.75_1102rd_4054.txt`,
  `da4002_9x6.75_1103rd_4049.txt`, `da4002_9x6.75_1104rd_5028.txt` and `da4002_9x6.75_1105rd_5064.txt`.
- M. Drela, "XFOIL: An analysis and design system for low Reynolds number airfoils," in
  *Low Reynolds Number Aerodynamics*, Lecture Notes in Engineering 54, Springer, 1989.
- UIUC Airfoil Coordinates Database, `e63.dat`, https://m-selig.ae.illinois.edu/ads/coord_database.html.
- M. S. Selig, J. F. Donovan, D. B. Fraser, *Airfoils at Low Speeds*, SoarTech 8, H. A. Stokely, 1989.
  Data files `CLARK-Y.COR`, `CLARK-Y.06`, `CLARK-Y.08` and `CLARK-Y.10`,
  https://m-selig.ae.illinois.edu/uiuc_lsat.html.
- C. A. Lyon, A. P. Broeren, P. Giguère, A. Gopalarathnam, M. S. Selig, *Summary of Low-Speed Airfoil
  Data*, vol. 3, SoarTech, 1997. The BW-3 and the Göttingen 417a in `COORD03.TXT` and
  `LIFT03.TXT`, https://m-selig.ae.illinois.edu/pd.html.
- A. J. Viterna, D. C. Janetzke, "Theoretical and experimental power from large horizontal-axis
  wind turbines," NASA TM-82944, 1982.
- APC Propellers, geometry file `10x47SF-PERF.PE0`, February 2026, from
  https://www.apcprop.com/technical-information/file-downloads/: the airfoils, the radii of their
  blend, the thickness and the twists quoted here.
- H. A. Kutty, P. Rajendran, "3D CFD simulation and experimental validation of small APC Slow
  Flyer propeller blade," *Aerospace*, vol. 4, no. 1, p. 10, 2017.
