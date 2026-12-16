# Cascaded flight controller

- **Issue:** [#26](https://github.com/MatthewK84/MJKPhysics/issues/26)
- **Code:** `mjk_control::multirotor` (the loops), `mjk_sim::flight::vehicle::Flight` (the vehicle
  they fly)
- **Equation prefix:** `MRC`

## Summary

The controller flies a multirotor through a cascade of loops shaped like PX4's multicopter
controller. Each loop asks the next, faster one for what it needs:

1. **Position** (P) gives a velocity.
2. **Velocity** (PID) gives an acceleration, which becomes a thrust vector.
3. The **thrust vector** gives an attitude and a thrust.
4. **Attitude** (P, tilt first) gives body rates.
5. **Body rates** (PID) give an angular acceleration, which becomes a moment.
6. The [allocator](allocation.md) turns the thrust and moment into ESC commands.

Every loop works in acceleration units. The rate loop's output is an angular acceleration and the
velocity loop's an acceleration, and the airframe's inertia and mass turn them into a moment and a
thrust. So the gains are bandwidths, and gains tuned on one airframe are a fair start on another.

Five modes choose where the cascade starts:

| Mode | The pilot or the program gives | Loops that run |
|---|---|---|
| Acro | body rates and thrust | rate |
| Angle | roll, pitch, yaw rate and thrust | attitude, rate |
| Altitude hold | roll, pitch, yaw rate and climb rate | vertical velocity, attitude, rate |
| Position hold | a position and heading (or a velocity) | all |
| Mission | waypoints, flown in order | all |

The loops run at their own rates on the 1 kHz physics clock: rate 500 Hz, attitude 250 Hz,
velocity and position 50 Hz. Each reads the true state; sensors and estimators arrive in M7.

## Assumptions

1. **The controller knows the vehicle.** It reads the true state, mass and inertia, and the
   allocator's tier 0 rotor coefficients from the [hover calibration](rotor-tiers.md).
2. **A rotor's thrust follows its command.** The rate loop asks for a moment, not for a change of
   rotor speed, so the motors' lag is left to the feedback. It is the slowest part of the inner
   loop: about 76 ms at the example's hover.
3. **Small loop periods.** Each loop treats its period as short beside the dynamics it controls.
   Nothing is predicted across a period.
4. **Gains in acceleration units,** with the airframe's mass and inertia at their nominal values.

## Equations

### PID

Each axis of the rate and velocity loops is a PID on the error $`e = r - y`$ between the setpoint
$`r`$ and the measurement $`y`$:

```math
u_k = K_P\,e_k + I_k - K_D\,\hat{\dot y}_k + K_{FF}\,r_k,\qquad
\hat{\dot y}_k = \hat{\dot y}_{k-1} + \alpha\left(\frac{y_k - y_{k-1}}{\Delta t} - \hat{\dot y}_{k-1}\right),\qquad
\alpha = \frac{\Delta t}{\Delta t + 1/(2\pi f_c)}
\qquad\text{(MRC-1)}
```

The derivative acts on the measurement, so a setpoint step gives no kick, through a first-order
low-pass filter at $`f_c`$. The integral $`I_{k+1} = \operatorname{clamp}(I_k + K_I\,e_k\,\Delta t,\
\pm I_{\max})`$ is held in the units of the output. It stops while the loop's output is cut, by
the allocator, the thrust limits or the tilt limit, so it cannot wind up. The rest of the output
is not held.

### Rate loop

The body rates $`\boldsymbol\omega`$ follow their setpoint $`\boldsymbol\omega_r`$ through a PID
per axis giving an angular acceleration $`\boldsymbol\alpha`$, Eq. (MRC-1). The moment asked of
the allocator adds the gyroscopic term of [Euler's equation](rigid-body.md):

```math
\mathbf M = J\,\boldsymbol\alpha + \boldsymbol\omega \times J\boldsymbol\omega
\qquad\text{(MRC-2)}
```

### Attitude error

Let $`q`$ be the attitude and $`q_r`$ its setpoint, each the rotation from body to world axes.
The error $`q_e = q^{-1} \otimes q_r = (w, x, y, z)`$, taken with $`w \ge 0`$ so the turn is the
shorter one, is split into a tilt, which turns the thrust axis, followed by a turn about it
(Brescianini, Hehn and D'Andrea):

```math
q_e = q_{\text{tilt}} \otimes q_{\text{yaw}},\qquad
q_{\text{tilt}} = \left(n,\ \frac{xw - yz}{n},\ \frac{yw + xz}{n},\ 0\right),\qquad
q_{\text{yaw}} = \left(\frac{w}{n},\ 0,\ 0,\ \frac{z}{n}\right),\qquad
n = \sqrt{w^2 + z^2}
\qquad\text{(MRC-3)}
```

For a half-turn tilt, $`n = 0`$, the yaw part is taken as none.

### Attitude loop

Each part of the error gets its own gain, so a yaw error never slows the tilt that the position
depends on:

```math
\boldsymbol\omega_r = \left(2K_{\text{tilt}}\,q_{\text{tilt},x},\ 2K_{\text{tilt}}\,q_{\text{tilt},y},\
2K_{\text{yaw}}\,q_{\text{yaw},z} + \dot\psi_{FF}\right)
\qquad\text{(MRC-4)}
```

The roll and pitch rates are held to a largest magnitude together, and the yaw rate to its own.
For small errors $`2q_{\text{tilt}}`$ is the tilt angle about each axis, so $`K_{\text{tilt}}`$ is
a bandwidth.

### Velocity loop and thrust vector

A PID per world axis gives the acceleration $`\mathbf a`$ that drives the velocity to its
setpoint. The rotors must then give the specific force (thrust over mass) $`\mathbf f = \mathbf a
- \mathbf g`$, $`\mathbf g = (0, 0, g)`$ in north-east-down axes. Its upward part is held between
5 % of the most the rotors can give and the most, $`f_{\max} = T_{\max}/m`$; then its horizontal
part is held within the largest tilt and the thrust that is left:

```math
f_{\uparrow} = \operatorname{clamp}(g - a_z,\ 0.05 f_{\max},\ f_{\max}),\qquad
\lVert\mathbf f_{h}\rVert \le \min\left(f_{\uparrow}\tan\theta_{\max},\
\sqrt{f_{\max}^2 - f_{\uparrow}^2}\right)
\qquad\text{(MRC-5)}
```

Height comes first: a vehicle asked to go too fast sideways keeps its altitude. The horizontal
integrals hold while the tilt is cut, and the vertical one while the thrust is.

### Attitude from the thrust vector

The thrust points along body $`-z`$, so the body's $`z`$ axis is $`\mathbf z_b = -\mathbf f /
\lVert\mathbf f\rVert`$. The nose points as near the heading $`\psi`$ as that allows:

```math
\mathbf y_c = (-\sin\psi,\ \cos\psi,\ 0),\qquad
\mathbf x_b = \frac{\mathbf y_c \times \mathbf z_b}{\lVert\mathbf y_c \times \mathbf z_b\rVert},\qquad
\mathbf y_b = \mathbf z_b \times \mathbf x_b,\qquad
R_r = \begin{bmatrix}\mathbf x_b & \mathbf y_b & \mathbf z_b\end{bmatrix}
\qquad\text{(MRC-6)}
```

A thrust of zero, or one lying along $`\mathbf y_c`$, has no such attitude; the last setpoint is
kept.

### Position loop

```math
\mathbf v_r = \left(K_{P,xy}\,(\mathbf p_r - \mathbf p)_{xy},\ K_{P,z}\,(p_{r,z} - p_z)\right) +
\mathbf v_{FF}
\qquad\text{(MRC-7)}
```

The horizontal speed is held to its largest magnitude, and the vertical to the largest climb and
descent.

### Thrust along the body axis

Until the attitude reaches its setpoint, the body's thrust axis $`\mathbf u_b = R\,(0, 0,
-1)`$ is not along $`\mathbf f`$. The thrust asked for is the part of the specific force along it:

```math
T = \operatorname{clamp}\left(m\,\mathbf f \cdot \mathbf u_b,\ 0,\ T_{\max}\right)
\qquad\text{(MRC-8)}
```

A tilted body asks for less, so a large attitude error does not push the vehicle sideways. In
altitude hold the thrust is instead $`m(g - a_z)/\cos\theta`$, with $`\theta`$ the tilt, so that
its vertical part is what the loop asks for.

## Validity range

- **Tilts up to the largest tilt,** 35° by default. Beyond it, at a knock, the attitude loop
  recovers the tilt first.
- **Steps the actuators can follow.** The example's roll and pitch rate setpoints are held to
  3 rad/s; larger requests saturate the rotors for longer than the attitude loop allows for, and
  with the motors' lag it can then oscillate.
- **The airframe the gains were tuned on.** Acceleration units carry the gains across mass and
  inertia, not across motor lag or thrust-to-weight ratio.

## Parameters

The defaults meet the targets on the [example quadrotor](../airframes/example-quadrotor.md). An
airframe's `[controller]` table, kind `cascaded-pid`, sets any of them by name; a name the cascade
does not have is refused. See the [configuration](../configuration.md) page.

| Name | Meaning | Default | Unit |
|---|---|---:|---|
| `roll_rate_p`, `pitch_rate_p` | rate P: angular acceleration per rate error | 240 | 1/s |
| `roll_rate_i`, `pitch_rate_i` | rate I | 150 | 1/s² |
| `roll_rate_d`, `pitch_rate_d` | rate D | 4.8 | 1 |
| `yaw_rate_p`, `yaw_rate_i`, `yaw_rate_d` | yaw rate PID | 30, 20, 0 | 1/s, 1/s², 1 |
| `roll_rate_ff`, `pitch_rate_ff`, `yaw_rate_ff` | rate feedforward | 0 | 1/s |
| `rate_d_cutoff` | rate D filter cutoff, every axis | 30 | Hz |
| `attitude_p` | tilt P | 12 | 1/s |
| `yaw_p` | yaw P | 4 | 1/s |
| `max_tilt_rate`, `max_yaw_rate` | largest rate setpoints | 3, 2 | rad/s |
| `velocity_p`, `velocity_i`, `velocity_d` | horizontal velocity PID | 4, 0.5, 0 | 1/s, 1/s², 1 |
| `velocity_z_p`, `velocity_z_i`, `velocity_z_d` | vertical velocity PID | 5, 1, 0 | 1/s, 1/s², 1 |
| `position_p`, `position_z_p` | position P | 1.5, 1.5 | 1/s |
| `max_tilt` | largest tilt | 35 | ° |
| `max_speed`, `max_climb`, `max_descent` | largest speeds the position loop asks for | 12, 3, 1.5 | m/s |

The integral limits are 30 rad/s² for roll and pitch rate, 5 rad/s² for yaw rate and 3 m/s² for
velocity. The velocity loop's derivative filter is at 5 Hz.

## Implementation notes

- **One model for the world loop.** `Flight` holds the [vehicle plant](vehicle.md), the cascade,
  the allocator and the ESCs. Before each step it runs the loops that are due, reading the state
  at the step's start; the allocator turns the wrench into commands at the present bus voltage;
  the ESCs pass them through their delay and slew limit; the plant holds the duty cycles for the
  step.
- **What the allocator cuts reaches the loops.** If it scales the roll and pitch moments, the
  yaw moment or the thrust, the matching integrals hold on the next step.
- **Hover start.** `Flight::hover_at` finds the duty cycles that hold the weight at the bus
  voltage they draw, sets the rotor speeds and charges the battery's RC pair, so a run starts in
  steady hover.
- **Missions are in code** until scenario files arrive with
  [#28](https://github.com/MatthewK84/MJKPhysics/issues/28). A waypoint is reached within its
  acceptance distance; the last one is held.

## Validation

### Unit tests

- **PID:** the proportional term and the integral so far; the clamp and the hold; the derivative
  on the measurement with no setpoint kick; the filter's first-order weight; feedforward.
- **Rate loop:** $`J\boldsymbol\alpha`$ plus $`\boldsymbol\omega \times J\boldsymbol\omega`$, and
  each axis's hold.
- **Attitude:** the split recomposes tilt and yaw built apart, to $`10^{-15}`$; the rates
  correct each part with its own gain, the same from any attitude; the shorter way round; both
  limits. The attitude from a thrust vector points body $`-z`$ along it and keeps the nose in the
  heading's vertical plane.
- **Thrust vector:** acceleration less gravity, the climb and dive limits, the tilt limit and the
  thrust left over. **Position:** the speed limits. **Missions:** moving on within acceptance and
  holding the last point.
- **Gains:** every name sets one gain; unknown names and negative or non-finite values are
  refused, in code and in the airframe file, where each gain is read in its own unit.
- **The example in flight:** it holds its hover; knocked 10° in roll, it recovers at its own
  blade element tier as it does at tier 0; it flies a two-waypoint mission, climbs in altitude
  hold and turns in angle mode; a hard roll request is cut by the allocator and the roll integral
  holds; the battery's cutoff is seen; two runs hash the same.

### The study

`mjk validate flight-control` flies the [example quadrotor](../airframes/example-quadrotor.md),
hovering 50 m up with its rotors at tier 0, its DC motors, ESCs and battery, through the
simulation loop at 1 kHz with RKMK4. One setpoint per row steps from the hover. The targets were
set before tuning: a 10 % to 90 % rise within the time shown, an overshoot within the percentage
shown, and within 5 % of the step by the end. The windup test asks for a climb the rotors cannot
give, at full thrust, then for none. With the vertical integral held while the thrust is cut, the
vehicle does not sink after the climb stops; without the hold it sinks at 0.67 m/s.

{{#include ../validation/flight-control.md}}

*Generated by `mjk validate flight-control`. A test fails if this page no longer matches the code,
and CI requires the WebAssembly build to print the same bytes.*

The rate rows are the tightest. The motors' lag bounds how fast a rate can rise, and the
roll and pitch rows meet their 30 ms target by about 1 ms.

## Limitations

- **True state.** No sensors, noise or estimator until M7.
- **No rotor-speed or thrust feedback.** The motors' lag is left to the outer feedback, so the
  rate loop's bandwidth is near its limit on the example.
- **Tuned on one airframe.** Real airframes and their tuning arrive with
  [#29](https://github.com/MatthewK84/MJKPhysics/issues/29) and
  [#30](https://github.com/MatthewK84/MJKPhysics/issues/30); fixed-wing and VTOL controllers with
  [#27](https://github.com/MatthewK84/MJKPhysics/issues/27).
- **No wind, no ground.** A vehicle that reaches the ground keeps falling until contact arrives
  with [#55](https://github.com/MatthewK84/MJKPhysics/issues/55).

## References

- D. Brescianini, M. Hehn, R. D'Andrea, "Nonlinear quadrocopter attitude control," Technical
  Report, ETH Zurich, 2013.
- PX4 Autopilot documentation, "Controller Diagrams: Multicopter Control Architecture",
  https://docs.px4.io.
- R. Mahony, V. Kumar, P. Corke, "Multirotor aerial vehicles: modeling, estimation, and control
  of quadrotor," *IEEE Robotics & Automation Magazine*, vol. 19, no. 3, pp. 20–32, 2012.
