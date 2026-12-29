# Inertial sensors

- **Issue:** [#72](https://github.com/MatthewK84/MJKPhysics/issues/72)
- **Code:** `mjk_sensors::inertial::{Imu, Triad, Motion}`, `mjk_sensors::noise`,
  `mjk_sensors::allan`, `mjk_sim::flight::sensing`, `mjk_sim::validation::inertial_sensors`
- **Equation prefix:** `IMU`

## Summary

An accelerometer and a gyro of three axes each, with the errors of real ones: white noise, bias
instability, rate random walk, a bias drawn at each start, scale errors, axes that lean, a filter
ahead of the sampling, steps between readings and an end to the range.

`Imu::step` feels the vehicle's motion for one physics step, and `Imu::reading` is what the sensor
says until the next. In a [scenario](../scenarios.md) with `sensors = true` they run in flight, shaken
by propellers that are out of balance, with the numbers of the airframe's
[`[sensors]` table](../configuration.md#what-it-senses). The built-in controllers still fly by the true
state: the readings are for logs, and for the autopilots that come with
[#74](https://github.com/MatthewK84/MJKPhysics/issues/74) and
[#75](https://github.com/MatthewK84/MJKPhysics/issues/75).

## Assumptions

1. **The noise does not depend on the motion or the temperature.** Real sensors also warm up, and
   gyros feel acceleration a little.
2. **Each axis has its own noise**, unrelated to the others'.
3. **The errors drawn at the start are normally distributed** and stay as they are for the run.
4. **Scale errors and leaning axes are small**, at most 0.1 standard deviation, so Eq. (IMU-3) is
   linear in them.
5. **The sensor is bolted to a stiff body.** It feels the motion of the point where it is, and
   nothing of a mounting that gives.
6. **The propellers shake the sensors but not the vehicle.** So a flight is the same with and without
   sensors, and the shaking, a few micrometers, is left out of the vehicle's path.

## Equations

### What the sensors feel

An accelerometer measures *specific force*, what pushes the vehicle other than gravity for each
kilogram. In free fall it reads zero, and at rest it reads 1 g upward:

```math
\mathbf{f}^B = \mathbf{R}_{WB}^T\left(\dot{\mathbf{v}}^W - \mathbf{g}^W\right)
\qquad\text{(IMU-1)}
```

Away from the center of mass, at $`\mathbf{r}`$, it also feels the turning:

```math
\mathbf{f}_r^B = \mathbf{f}^B + \dot{\boldsymbol\omega}\times\mathbf{r}
+ \boldsymbol\omega\times(\boldsymbol\omega\times\mathbf{r})
\qquad\text{(IMU-2)}
```

The gyro feels the angular rate $`\boldsymbol\omega`$ in the body frame.

In flight the acceleration is what the step from $`t_k`$ to $`t_{k+1}`$ did to the velocity, so that
the ground, a rope and a launcher are felt like the rotors. The force turns with the vehicle, so
the specific force is the mean of what it is from the attitudes at both ends:

```math
\mathbf{f}^B = \tfrac12\left(\mathbf{R}_k + \mathbf{R}_{k+1}\right)^T
\left(\frac{\mathbf{v}_{k+1}-\mathbf{v}_k}{\Delta t} - \mathbf{g}^W\right)
\qquad\text{(IMU-13)}
```

The angular acceleration is likewise $`(\boldsymbol\omega_{k+1}-\boldsymbol\omega_k)/\Delta t`$, and the
rate is the one at the end.

### Vibration

A propeller whose center of mass is off its axis pulls outward, and its pull goes around with it. With
the imbalance $`U`$, mass times distance, the speed $`\Omega`$ and the angle $`\psi`$ of the heavy
side from $`\mathbf{e}_1`$, one of two directions across the axis,

```math
\mathbf{F} = U\Omega^2\left(\mathbf{e}_1\cos\psi + \mathbf{e}_2\sin\psi\right)
\qquad\text{(IMU-14)}
```

The sensors feel that of every rotor, at $`\mathbf{h}_i`$ from the center of mass, on top of the flight:

```math
\delta\mathbf{f} = \frac{1}{m}\sum_i\mathbf{F}_i,\qquad
\delta\dot{\boldsymbol\omega} = \mathbf{J}^{-1}\sum_i\mathbf{h}_i\times\mathbf{F}_i,\qquad
\delta\boldsymbol\omega = \mathbf{J}^{-1}\sum_i\mathbf{h}_i\times\int\mathbf{F}_i\,dt
\qquad\text{(IMU-15)}
```

The integral is $`U\Omega(\mathbf{e}_1\sin\psi - \mathbf{e}_2\cos\psi)`$ at a steady speed. The heavy
sides start where the run's seed puts them.

### Errors that stay

A sensor that should read $`\mathbf{u}`$ is given

```math
\mathbf{y} = \begin{bmatrix}
1 + s_x & m_{xy} & m_{xz} \\ m_{yx} & 1 + s_y & m_{yz} \\ m_{zx} & m_{zy} & 1 + s_z
\end{bmatrix}\mathbf{u} + \mathbf{b}_0 + \mathbf{n}(t)
\qquad\text{(IMU-3)}
```

with the scale errors $`s`$, the angles $`m`$ by which each axis leans to the others and the bias
$`\mathbf{b}_0`$, all drawn once for a run, and the noise $`\mathbf{n}`$.

### Noise

The noise of an axis has three parts. The first is white noise, the *angle random walk* of a gyro
or *velocity random walk* of an accelerometer. Sampled every $`\Delta t`$, with $`w_k`$ normally
distributed with variance 1,

```math
n_k = \frac{N}{\sqrt{\Delta t}}\,w_k
\qquad\text{(IMU-4)}
```

The second is the rate random walk:

```math
b_{k+1} = b_k + K\sqrt{\Delta t}\,w_k
\qquad\text{(IMU-5)}
```

The third is the bias instability, noise whose density falls as 1/f. No filter of finite order gives
that, but first-order Gauss–Markov processes that remember for ever longer times $`T_i`$ add up to
it. Each is stepped exactly:

```math
x_{i,k+1} = e^{-\Delta t/T_i}\,x_{i,k} + \sigma\sqrt{1 - e^{-2\Delta t/T_i}}\;w_k
\qquad\text{(IMU-6)}
```

A process's density is $`2\sigma^2T_i/(1 + \omega^2T_i^2)`$. With one process for each factor of
ten, their sum is close to the integral $`\pi\sigma^2/(\omega\ln 10)`$, which is the density
$`B^2/\omega`$ of a bias instability $`B`$ if

```math
\sigma = B\sqrt{\frac{\ln 10}{\pi}},\qquad T_i = 0.1,\ 1,\ 10,\ 100,\ 1000,\ 10\,000\ \text{s}
\qquad\text{(IMU-7)}
```

### Allan deviation

The Allan variance tells the parts apart. It is half the mean square of how much the means over
neighboring stretches of length $`\tau`$ differ:

```math
\sigma_A^2(\tau) = \frac{N^2}{\tau} + \frac{2\ln 2}{\pi}B^2 + \frac{K^2\tau}{3}
\qquad\text{(IMU-8)}
```

On logarithmic axes its root falls with the slope −½, is level, and rises with +½. A record of
samples $`y_j`$ with the sums $`S_k = \sum_{j<k} y_j`$ gives, from every pair of neighboring
stretches of $`m`$ samples, $`P`$ in all,

```math
\hat\sigma_A^2(m\Delta t) = \frac{1}{2m^2P}\sum_{k}\left(S_{k+2m} - 2S_{k+m} + S_k\right)^2
\qquad\text{(IMU-9)}
```

### Sampling

Ahead of the sampling, a second-order Butterworth low-pass keeps out what is too fast for it, with
half the power lost at $`f_c`$. With $`w = \tan(\pi f_c\Delta t)`$ and
$`d = 1 + \sqrt2\,w + w^2`$,

```math
z_k = \frac{w^2}{d}\left(y_k + 2y_{k-1} + y_{k-2}\right)
- \frac{2(w^2 - 1)}{d}z_{k-1} - \frac{1 - \sqrt2\,w + w^2}{d}z_{k-2}
\qquad\text{(IMU-10)}
```

The reading is the nearest multiple of the resolution $`q`$, within the range $`\pm R`$:

```math
r_k = \operatorname{clamp}\left(q\,\operatorname{round}(z_k/q),\,-R,\,R\right)
\qquad\text{(IMU-11)}
```

## Validity range

- **Averaging times from 1 s to 3000 s:** the bias instability's part of the Allan deviation is
  level within 3 %. Below 1 s it falls away, where the white noise rules in any real sensor, and
  beyond an hour it falls again.
- **The bandwidth** must be below half the physics rate. Vibration faster than half the physics
  rate does not exist in the simulation, so its aliases do not either.
- **Vibration** is that of the propellers' imbalance alone. Blades that pass the arms, bent blades and a
  frame that rings shake a real vehicle more, so a real accelerometer is noisier in flight.
- **At the end of its range** a sensor says so (`saturated`), and its reading is then the range.
- What the model does not hold for is refused with the name of the number: a coefficient below
  zero, a scale error or misalignment above 0.1, a bandwidth too high.

## Parameters

| Symbol | Meaning | Unit | Where datasheets have it |
|---|---|---|---|
| $`N`$ | Random walk | U/√Hz | Noise density divided by √2 if it counts positive frequencies only, as most do |
| $`B`$ | Bias instability | U | In-run bias stability; the level part of the Allan plot is at 0.664 $`B`$ |
| $`K`$ | Rate random walk | U/√s | Rarely printed; read off an Allan plot |
| | Turn-on bias, scale error, misalignment | U, –, rad | Standard deviations; many datasheets print the largest value, near three of them |
| $`R`$, $`q`$ | Range, resolution | U | Full scale, and its sensitivity |
| $`f_c`$ | Bandwidth | Hz | The chosen filter setting |
| $`U`$ | A propeller's imbalance | kg·m | Its mass times the 6.3 mm/s of ISO 21940's grade G 6.3, divided by its speed |

U is the unit of the reading, m/s² or rad/s.

## Implementation notes

- **Random streams.** Each axis has its own named stream of the run's seed
  ([determinism](../determinism.md)), and so do the errors drawn at the start, so a change to one
  axis leaves the others' draws alone.
- **The bias instability starts as if it had always been there**; the random walk starts at zero.
- **The filter starts at rest at its first input**, so a flight does not begin with a rise from
  zero.
- A step allocates nothing.

## Validation

An accelerometer and a gyro like those of a small autopilot, generated by
`mjk validate inertial-sensors`:

{{#include ../validation/inertial-sensors.md}}

*A test fails if this no longer matches the code, and CI requires the WebAssembly build to print it
byte for byte.*

The coefficients are a least-squares fit of Eq. (IMU-8) to the points, each weighted by the number
of stretches it averages. The limits are at least four times the scatter over 42 other seeds.

| Check | Criterion | Test |
|---|---|---|
| Every sample against a second simulation of Eqs. (IMU-4) to (IMU-7), from the same draws | $`10^{-14}`$ | `the_noise_is_the_sum_of_its_definitions` |
| The level part, from the exact Allan variance of its processes, Eq. (IMU-12) | 3 % from 1 s to 3000 s | `the_processes_add_up_to_a_level_allan_deviation` |
| The Allan variance of records worked by hand | exact | `the_allan_variance_of_records_worked_by_hand` |
| Zero in free fall, 1 g upward at rest with the nose up | $`10^{-14}`$ | `free_fall_reads_zero_and_rest_reads_one_g_up` |
| Bias, scale errors and leaning axes of 4000 sensors | 5 % | `each_start_draws_errors_of_the_configured_size` |
| The filter's response from 10 to 400 Hz against Butterworth's | $`10^{-4}`$ | `the_filter_has_butterworths_response` |
| Dead reckoning: the X500 rights itself from 20° in 2 s, the X8 flies a corner in 5 s, from the readings alone | 2 mm and 2 mm/s; 20 mm and 10 mm/s | `the_readings_alone_give_the_flight` |
| 1 g upward in hover and standing on the ground | $`10^{-3}`$ m/s² | `hover_and_standing_read_one_g_up` |
| The shaking of one propeller out of balance: force, moment, sense and phase | 1 to 3 % | `an_unbalanced_propeller_shakes_the_sensors_at_its_speed` |
| The same flight with and without sensors, and the readings of a seed | exact | `sensors_change_no_flight_and_follow_the_seed` |
| Six axes with the noise that the filter passes, and unrelated | 8 % | `the_six_axes_have_noises_of_their_own` |

```math
\sigma_{A,i}^2(\tau) = \frac{2\sigma^2T_i}{\tau}\left[1 - \frac{T_i}{2\tau}
\left(3 - 4e^{-\tau/T_i} + e^{-2\tau/T_i}\right)\right]
\qquad\text{(IMU-12)}
```

**Known limitations.** The study shows that the simulated noise has the coefficients it was given,
not that those are any real sensor's. No recording of a real sensor is compared.

## References

- ISO 21940-11:2016, *Mechanical vibration: Rotor balancing, Part 11*: the balance quality grades.
- IEEE Std 952-1997, *IEEE Standard Specification Format Guide and Test Procedure for Single-Axis
  Interferometric Fiber Optic Gyros*, Annex C: the coefficients and their Allan variances.
- N. El-Sheimy, H. Hou, X. Niu, "Analysis and Modeling of Inertial Sensors Using Allan Variance,"
  *IEEE Transactions on Instrumentation and Measurement* 57(1), 140–149, 2008.
