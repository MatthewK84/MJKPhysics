# Wind and turbulence

- **Issue:** [#53](https://github.com/MatthewK84/MJKPhysics/issues/53)
- **Code:** `mjk_env::wind::{SteadyWind, Turbulence, Gust, WindField, WindSample}`,
  `mjk_sim::validation::turbulence`
- **Equation prefix:** `WIND`

## Summary

The motion of the air around one aircraft, in three parts that add up:

- **Steady wind:** one direction, with a speed that grows with height by the logarithmic law or a
  power law.
- **Turbulence:** random gusts along, across and down, with the spectra of Dryden or von Kármán
  and the low-altitude intensities of MIL-F-8785C, and their variation across the aircraft as
  rolling, pitching and yawing gusts.
- **Discrete gusts:** a rise of 1 − cos that stays, or that passes.

`WindField::step` gives a `WindSample` for each physics step. The sample answers for any point of
the aircraft, so rotors a meter apart meet different air.

Multirotors fly in it ([Vehicle plant](vehicle.md#wind)) when a
[scenario](../scenarios.md#wind) asks for it. Fixed-wing aircraft follow with
[#54](https://github.com/MatthewK84/MJKPhysics/issues/54).

## Assumptions

1. **The gusts are frozen while the aircraft flies through them** (Taylor's hypothesis). The
   turbulence is a pattern in space, and the aircraft meets it at its airspeed. This holds for an
   airspeed well above the gusts' own speed. A hovering multirotor breaks it.
2. **The turbulence is Gaussian**, and the gusts along, across and down are independent. Real
   turbulence has rare gusts stronger than a Gaussian process gives.
3. **The aircraft's response to gusts across its span is that to a rotation of the air.** The
   gusts vary linearly over the aircraft, and those shorter than the span average out.
4. **The ground is flat and even**, with no wakes from buildings or trees, and no convection.
5. **The steady wind is horizontal** and keeps its direction with height.

## Equations

### Steady wind

For a wind of speed $`W_r`$ at the height $`h_r`$, over ground of roughness length $`z_0`$, or with
an exponent $`a`$:

```math
W(h) = W_r\,\frac{\ln(h/z_0)}{\ln(h_r/z_0)}
\qquad\text{(WIND-1)}
```

```math
W(h) = W_r\left(\frac{h}{h_r}\right)^{a}
\qquad\text{(WIND-2)}
```

A wind *from* the direction $`\chi`$, clockwise from north, moves the air the other way:

```math
\mathbf{W}^W = -W(h)\begin{bmatrix}\cos\chi & \sin\chi & 0\end{bmatrix}^T
\qquad\text{(WIND-3)}
```

### Scale lengths and intensities

With the height $`h`$ in feet, from 10 ft to 1000 ft, and the wind at 20 ft $`W_{20}`$:

```math
L_w = h, \qquad L_u = L_v = \frac{h}{(0.177 + 0.000823\,h)^{1.2}}
\qquad\text{(WIND-4)}
```

```math
\sigma_w = 0.1\,W_{20}, \qquad \sigma_u = \sigma_v = \frac{\sigma_w}{(0.177 + 0.000823\,h)^{0.4}}
\qquad\text{(WIND-5)}
```

The specification calls a $`W_{20}`$ of 15 kt light, 30 kt moderate and 45 kt severe turbulence.
Above 2000 ft all three lengths are $`L_\infty`$: 1750 ft for Dryden's spectrum and 2500 ft for von
Kármán's. From 1000 ft to 2000 ft they go in a straight line:

```math
L(h) = L(1000) + \frac{h - 1000}{1000}\left(L_\infty - L(1000)\right)
\qquad\text{(WIND-6)}
```

### Spectra

The densities are one-sided, over the angular frequency $`\omega`$ at which an aircraft of airspeed
$`V`$ meets the gusts, so that each integrates over positive frequencies to $`\sigma^2`$. With
$`x = \omega L/V`$, Dryden's are

```math
\Phi_u = \sigma_u^2\,\frac{2 L_u}{\pi V}\,\frac{1}{1 + x^2}
\qquad\text{(WIND-7)}
```

```math
\Phi_{v,w} = \sigma^2\,\frac{L}{\pi V}\,\frac{1 + 3x^2}{(1 + x^2)^2}
\qquad\text{(WIND-8)}
```

and von Kármán's are

```math
\Phi_u = \sigma_u^2\,\frac{2 L_u}{\pi V}\,\frac{1}{\left(1 + (1.339x)^2\right)^{5/6}}
\qquad\text{(WIND-9)}
```

```math
\Phi_{v,w} = \sigma^2\,\frac{L}{\pi V}\,\frac{1 + \tfrac83(1.339x)^2}{\left(1 + (1.339x)^2\right)^{11/6}}
\qquad\text{(WIND-10)}
```

MIL-HDBK-1797 defines $`L_v`$ and $`L_w`$ as half of these and writes $`2L`$ where they appear, so it
has the same spectra. One implementation covers both documents.

For a span $`b`$ the rolling gusts have the density

```math
\Phi_p = \frac{\sigma_w^2}{V L_w}\,\frac{0.8\left(\pi L_w/4b\right)^{1/3}}{1 + \left(4b\omega/\pi V\right)^2}
\qquad\text{(WIND-11)}
```

and the pitching and yawing gusts are the lagged slopes of the vertical and lateral gusts:

```math
\Phi_q = \frac{(\omega/V)^2}{1 + \left(4b\omega/\pi V\right)^2}\,\Phi_w,
\qquad
\Phi_r = \frac{(\omega/V)^2}{1 + \left(3b\omega/\pi V\right)^2}\,\Phi_v
\qquad\text{(WIND-12)}
```

### Filters

Filters turn white noise into gusts with these spectra. In the time $`\theta = t/\tau`$, with
$`\tau = L/V`$, their coefficients are pure numbers. With $`p`$ for the derivative with respect to
$`\theta`$, and unit variance:

| | Along | Across and down |
|---|---|---|
| Dryden | $`\dfrac{1}{1 + p}`$ | $`\dfrac{1 + \sqrt3\,p}{(1 + p)^2}`$ |
| Von Kármán | $`\dfrac{1 + 0.25p}{1 + 1.357p + 0.1987p^2}`$ | $`\dfrac{1 + 2.7478p + 0.3398p^2}{1 + 2.9958p + 1.9754p^2 + 0.1539p^3}`$ |

Von Kármán's spectra are not rational, so their filters are approximations. The noise is held for
each step of length $`\Delta\theta`$ and has the intensity $`q`$, 2 along and 1 across, so with a
standard normal draw $`n`$ for each step it is

```math
u = \sqrt{q/\Delta\theta}\;n
\qquad\text{(WIND-13)}
```

A filter of order $`N`$ with the numerator $`n_i`$ and denominator $`d_i`$, scaled so that
$`d_N = 1`$, has as its state $`\xi`$, its first $`N-1`$ derivatives, and a copy $`\bar y`$ of its
output that lags by $`\tau_l`$:

```math
\xi^{(N)} = u - \sum_{i<N} d_i\,\xi^{(i)}, \qquad
y = \sum_{i<N} n_i\,\xi^{(i)}, \qquad
\bar y' = \frac{\tau}{\tau_l}\,(y - \bar y)
\qquad\text{(WIND-14)}
```

The gust is $`\sigma y`$. Its lagged derivative $`\sigma(y - \bar y)/\tau_l`$, divided by $`V`$, is
its slope along the flight, with $`\tau_l = 3b/\pi V`$ for the horizontal gusts and $`4b/\pi V`$
for the vertical ones. That is the filter of Eq. (WIND-12).

The first state is drawn from the distribution that the filter keeps, so the turbulence is as
strong at the start as later. Its covariance $`P`$ solves $`AP + PA^T + q\,BB^T = 0`$. For $`N = 3`$,

```math
\operatorname{E}\xi'^2 = -\operatorname{E}\xi\xi'' = s = \frac{q}{2(d_1d_2 - d_0)}, \qquad
\operatorname{E}\xi^2 = \frac{d_2 s}{d_0}, \qquad
\operatorname{E}\xi''^2 = d_1 s
\qquad\text{(WIND-15)}
```

and for $`N = 2`$, $`\operatorname{E}\xi'^2 = q/2d_1`$ and
$`\operatorname{E}\xi^2 = q/2d_0d_1`$. The other covariances are zero.

The rolling gust is a lag of $`\tau_l = 4b/\pi V`$ alone:

```math
y_{k+1} = e^{-\Delta t/\tau_l}\,y_k + \left(1 - e^{-\Delta t/\tau_l}\right)\sqrt{2\tau_l/\Delta t}\;n_k
\qquad\text{(WIND-16)}
```

times the standard deviation that Eq. (WIND-11) integrates to:

```math
\sigma_p^2 = \sigma_w^2\,\frac{0.1\,\pi^2}{L_w\,b}\left(\frac{\pi L_w}{4b}\right)^{1/3}
\qquad\text{(WIND-17)}
```

### Discrete gusts

A gust of peak velocity $`\mathbf{G}`$ and length $`d`$, after the aircraft has crossed $`s`$ of its
air, is

```math
\mathbf{g} = \frac{\mathbf{G}}{2}\left(1 - \cos\frac{\pi s}{d}\right), \quad 0 \le s \le d
\qquad\text{(WIND-18)}
```

The specification's gust then stays at $`\mathbf{G}`$. A pulse follows the same curve down:

```math
\mathbf{g} = \frac{\mathbf{G}}{2}\left(1 - \cos\frac{\pi s}{d}\right), \quad 0 \le s \le 2d,
\qquad \mathbf{g} = \mathbf{0}, \quad s > 2d
\qquad\text{(WIND-19)}
```

The distance $`s`$ is the airspeed summed from the gust's start.

### The wind at a point

At low altitude the specification lays the axes of the turbulence along the wind and the vertical.
With $`\hat{\mathbf t}`$ the direction the steady wind blows toward,
$`\hat{\mathbf s} = \hat{\mathbf z} \times \hat{\mathbf t}`$ the direction to its right, and
$`\hat{\mathbf z}`$ down:

```math
\mathbf{g} = u\,\hat{\mathbf t} + v\,\hat{\mathbf s} + w\,\hat{\mathbf z},
\qquad
\mathbf{g}' = u'\,\hat{\mathbf t} + v'\,\hat{\mathbf s} + w'\,\hat{\mathbf z}
\qquad\text{(WIND-20)}
```

where $`\mathbf{g}'`$ holds the slopes along the flight. With $`\hat{\mathbf a}`$ the horizontal
direction of the flight through the air and $`\hat{\mathbf r} = \hat{\mathbf z} \times
\hat{\mathbf a}`$ to its right, the air turns as

```math
\boldsymbol\Omega = p\,\hat{\mathbf a} - w'\,\hat{\mathbf r} + (\mathbf{g}' \cdot \hat{\mathbf r})\,\hat{\mathbf z}
\qquad\text{(WIND-21)}
```

The signs follow from asking that $`\boldsymbol\Omega \times \mathbf{r}`$ give the air's velocity
ahead of the aircraft: a point $`x`$ ahead meets $`w'x`$ more air from above and
$`(\mathbf{g}'\cdot\hat{\mathbf r})x`$ more from the left. A point at $`\mathbf{r}`$ from the center
of mass of an aircraft at the height $`h`$ then meets

```math
\mathbf{W}(\mathbf{r}) = \mathbf{W}(h - r_z) + \mathbf{g} + \boldsymbol\Omega \times \mathbf{r}
\qquad\text{(WIND-22)}
```

## Validity range

| | Range | Outside it |
|---|---|---|
| Height, for turbulence | 10 ft to 1000 ft (3 m to 305 m) | Below, the values at 10 ft. Above, the intensities at 1000 ft, because the specification's chart for higher altitudes was not available to check against. `in_range` is false |
| Airspeed, for turbulence | At least 1 m/s and $`3\sigma_u`$ | The filters run at 1 m/s or faster; `in_range` is false |
| Airspeed, above | Up to 100 m/s | The filters and gusts run at 100 m/s |
| Span | At least 0.1 m | `WindError` |
| Physics rate | At least 1000 Hz | `WindError` |
| Von Kármán's filters | $`\omega L/V`$ up to about 20 | Weaker than the spectrum, as below |
| Steady wind | Above the roughness length, up to 1000 ft | Zero below the roughness length; above 1000 ft the speed there |

**A hovering multirotor is outside the range.** The model gives it gusts of the right strength that
change at the rate an aircraft at 1 m/s would meet them, or at its airspeed in the steady wind if
that is higher. Published spectra for a point at rest in the air near the ground do not exist in
these specifications.

**Von Kármán's filters are short of high frequencies.** Their formulas are within 10 % of his spectra
up to $`\omega L/V = 20`$, and at 50 they have 69 % of the density along the flight and 79 %
across. They hold 97 % and 96 % of the variance. A small, fast aircraft high above the ground
responds to frequencies beyond that. For it, Dryden's spectrum has no such gap, though it falls
faster than measured turbulence does.

## Parameters

| Symbol | Meaning | Unit | Typical value | Source |
|---|---|---|---|---|
| $`z_0`$ | Roughness length | m | 0.046 (0.15 ft) near an airfield, 0.61 (2 ft) elsewhere | MIL-F-8785C |
| $`a`$ | Exponent of the power law | — | 1/7 over open ground | Common practice |
| $`W_{20}`$ | Wind at 20 ft | m/s | 7.7, 15.4, 23.2: light, moderate, severe | MIL-F-8785C |
| $`b`$ | Span | m | The aircraft's | Airframe file |
| $`d`$ | Length of a discrete gust | m | The worst case is tuned to the aircraft | Scenario |

## Implementation notes

- **Exact steps.** The noise is constant over a step, so each step is a linear equation with a
  constant input. The code sums 20 terms of its Taylor series, which leaves only rounding at the
  step sizes the limits above allow. No approximation of the filters by differences is involved.
- **Changing height and speed.** The state is in the time $`\theta`$, so it keeps its meaning while
  $`L`$ and $`V`$ change, and the variance stays right.
- **Dryden's filters carry a common factor** $`(1+p)`$ above and below, so that both spectra have
  states of the same size.
- **Random streams.** Each of the four noises has its own named stream of the run's seed
  ([determinism](../determinism.md)), so changing one part of the model leaves the others' draws alone.
- **The steady wind is evaluated at each point's own height**, not by a slope, so rotors near the
  ground meet the logarithmic law itself.
- **An aircraft without horizontal motion** through the air takes the direction against the wind as
  its $`\hat{\mathbf a}`$.

## Validation

The density and variance of 35 minutes of turbulence against the published spectra, generated by
`mjk validate turbulence`:

{{#include ../validation/turbulence.md}}

*Each cell is the mean over the band of the measured density divided by the published one, then the
largest difference from 1 that passes. Numbers in italics are beyond the range of von Kármán's
filters and are not judged. A test fails if this table no longer matches the code, and CI requires
the WebAssembly build to print it byte for byte.*

The density is Welch's estimate over 63 segments of 65.5 s, under a Hann window and overlapping by
half. The limit is four standard errors, which follow from the length of the record: the mean over
$`M`$ lines of $`K`$ segments has the variance $`\tfrac{19}{9}/KM`$, relative to its square, where
19/9 accounts for the window and the overlap. For the variance of a record of length $`T`$,

```math
\operatorname{var}\left(\hat\sigma^2\right) = \frac{2\pi}{T}\int_0^\infty \Phi(\omega)^2\,d\omega
\qquad\text{(WIND-23)}
```

Von Kármán's rows allow 10 % more in the bands and 4 % more in the variance, for his filters.

| Check | Criterion | Test |
|---|---|---|
| Each spectrum's integral is $`\sigma^2`$ | $`10^{-4}`$ | `every_spectrum_holds_its_whole_intensity` |
| The densities at values worked by hand | $`10^{-14}`$ | `the_spectra_match_values_worked_by_hand` |
| Every gust and slope against a second simulation of the published filters, in another form and stepped with RK4, from the same random draws | $`10^{-7}`$ | `dryden_turbulence_is_the_published_filters`, `von_karman_turbulence_is_the_published_filters` |
| The first state's covariance is the one that the filter keeps | $`10^{-12}`$ | `the_first_state_has_the_covariance_the_filter_keeps` |
| The variance over 20 000 seeds after 1 step and after 60 | 4 %, four standard errors | `the_turbulence_is_as_strong_at_the_start_as_later` |
| The scales at 200 ft and 1000 ft, and between 1000 ft and 2000 ft | $`10^{-9}`$ | `the_scales_follow_the_specification`, `the_scales_stop_at_ten_feet_and_go_straight_between_the_models` |
| The profiles, their direction and their limits | $`10^{-13}`$ | `the_logarithmic_wind_grows_equally_with_every_doubling` and others |
| The gusts' shape and progress | $`10^{-9}`$ | `a_gust_rises_as_one_minus_the_cosine` and others |
| The wind at a point ahead differs by the gusts' slopes | $`10^{-12}`$ | `the_field_turns_the_gusts_into_the_world` |

**Known limitations.** The spectra are checked against the specification, not against wind measured
in the field. The specification was written for piloted airplanes of tens of meters span; its
rolling, pitching and yawing gusts are untested here for aircraft of a few meters.

## References

- Department of Defense, *Military Specification: Flying Qualities of Piloted Airplanes*,
  MIL-F-8785C, 1980. Read as reproduced in the Aerospace Blockset documentation below, not in the
  original.
- Department of Defense, *Flying Qualities of Piloted Aircraft*, MIL-HDBK-1797, 1997. As above.
- The MathWorks, *Aerospace Blockset* documentation: Dryden Wind Turbulence Model (Continuous), Von
  Karman Wind Turbulence Model (Continuous), Discrete Wind Gust Model, Wind Shear Model.
- U.-L. Ly, Y. K. Chan, "Time-Domain Computation of Aircraft Gust Covariance Matrices," AIAA Paper
  80-1615, 1980: the rational approximations of von Kármán's spectra, as cited in the documentation
  above.
- P. D. Welch, "The use of fast Fourier transform for the estimation of power spectra," *IEEE
  Transactions on Audio and Electroacoustics* 15(2), 70–73, 1967.
