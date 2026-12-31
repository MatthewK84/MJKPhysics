# Multirotor flight controllers

Two controllers fly a multirotor: the [cascade](#summary), PX4's structure, and the
[geometric controller](#geometric-controller) on SE(3). They share the equation prefix `MRC`.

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
velocity and position 50 Hz. Each reads the true state, also when the
scenario has [sensors](inertial-sensors.md): the engine has no estimator. A flight on sensor readings
takes a real autopilot, [ArduPilot](../ardupilot.md) or [PX4](../px4.md).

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
| `roll_rate_p`, `pitch_rate_p` | rate P: angular acceleration per rate error | 140 | 1/s |
| `roll_rate_i`, `pitch_rate_i` | rate I | 150 | 1/s² |
| `roll_rate_d`, `pitch_rate_d` | rate D | 4.8 | 1 |
| `yaw_rate_p`, `yaw_rate_i`, `yaw_rate_d` | yaw rate PID | 30, 20, 0 | 1/s, 1/s², 1 |
| `roll_rate_ff`, `pitch_rate_ff`, `yaw_rate_ff` | rate feedforward | 0 | 1/s |
| `rate_d_cutoff` | rate D filter cutoff, every axis | 30 | Hz |
| `attitude_p` | tilt P | 11 | 1/s |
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
- **Two kinds of mission.** `Mode::Mission` flies waypoints as position setpoints: a waypoint is
  reached within its acceptance distance, and the last one is held. `Mode::Follow` flies a
  [minimum-snap trajectory](trajectory.md) planned before the flight;
  [scenario files](../scenarios.md) fly their missions this way.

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
  holds; the battery's cutoff is seen; two runs hash the same; after random large steps in
  each of three modes it settles, which it does not always do with higher gains.

### The study

`mjk validate flight-control` flies the [example quadrotor](../airframes/example-quadrotor.md),
hovering 50 m up with its rotors at tier 0, its DC motors, ESCs and battery, through the
simulation loop at 1 kHz with RKMK4. One setpoint per row steps from the hover. The targets were
set before tuning: a 10 % to 90 % rise within the time shown, an overshoot within the percentage
shown, and within 5 % of the step by the end. One was relaxed later: the rise of the roll and
pitch rates, from 30 ms to 65 ms, for the reason below the table. The windup test asks for a climb
the rotors cannot give, at full thrust, then for none. With the vertical integral held while the
thrust is cut, the vehicle does not sink after the climb stops; without the hold it sinks at 0.67 m/s.

{{#include ../validation/flight-control.md}}

*Generated by `mjk validate flight-control`. A test fails if this page no longer matches the code,
and CI requires the WebAssembly build to print the same bytes.*

These steps are small. A large one, such as a pilot's stick moved at once, can ask for more moment
than the rotors can give, and while they are at their limits their lag counts for more. With a roll
and pitch rate gain of 240 1/s and a tilt gain of 12 1/s the example's roll and pitch rates rose in
29 ms, but after random large steps in angle mode, altitude hold and velocity mode about half of
its flights never settled. They rocked at full thrust differences, and in altitude hold the rocking
could cost the lift to stay up. With 140 1/s and 11 1/s all of 360 such flights settled, the
figure-eight below is tracked as well to within 5 mm, and the roll and pitch rates rise in about
60 ms. Of the gains tried, none that kept 30 ms also always settled.

## Limitations

- **True state.** No sensors, noise or estimator.
- **No rotor-speed or thrust feedback.** The motors' lag is left to the outer feedback, so the
  rate loop must be slow enough to leave room for it, as the example shows.
- **Tuned on one airframe.** The [Crazyflie 2.x](../validation/crazyflie.md#gains) flies its
  firmware's gains, converted, and the [Holybro X500 V2](../validation/x500.md#gains) PX4's;
  neither was tuned here. Fixed-wing aircraft have
  [controllers of their own](fixed-wing-control.md).
- **Nothing is told of the wind or the ground.** The loops lean into a steady wind through their
  integrals, and land by flying down until they stand.

## A pilot at the sticks

- **Issue:** [#39](https://github.com/MatthewK84/MJKPhysics/issues/39)
- **Code:** `mjk_control::multirotor::{Pilot, PilotCommand, Sticks}`, flown by
  `mjk_sim::scenario::Session::command`

A pilot has four sticks, each from −1 to 1 and 0 when released. Roll and yaw to the right, pitch back
and throttle up are positive. A pilot takes over the cascade, whose outer loops read the sticks at
50 Hz and turn them into one of its setpoints:

| Mode | Roll and pitch | Yaw | Throttle |
|---|---|---|---|
| `acro` | body rates, given in rad/s | body rate, given in rad/s | thrust |
| `angle` | tilt | yaw rate | thrust |
| `altitude` | tilt | yaw rate | climb rate |
| `position` | speed over the ground, along the heading | yaw rate | climb rate |

- **A full stick is the airframe's limit:** its largest tilt, yaw rate, speed, climb or descent, from
  the [parameters](#parameters). Roll and pitch together ask for no more than either alone. Acro's rates
  have no such limit; more than 2000°/s is refused, what common rate gyroscopes measure.
- **A released throttle is hover.** Where the throttle is thrust, 0 gives the vehicle's weight, 1 the
  most thrust there is and −1 the 5 % that the controller keeps so that it can still turn. The weight is
  not divided by the cosine of the tilt, so a tilted vehicle sinks in acro and angle mode, as a real one
  does.
- **What is released stops, then holds.** In altitude and position mode the vehicle first brakes to
  0.3 m/s and then holds the height or place it has. Heading is held from the moment the yaw stick is
  released. Each is by itself: turning does not give up the place.
- **Changing modes in hover moves nothing.** With the sticks released every mode asks for the thrust and
  attitude of hover, and the loops' integrals carry over.

The geometric controller has no such modes, so an airframe that names it is refused a pilot.

The tests fly each mode on the three airframes: the tilt, rate, speed and climb that the sticks ask for,
the place, height and heading held after they are released, the sticks in a corner, the thrust at the
throttle's ends, and nine changes of mode in hover, over which no motor's command moves by more than half a
percent of its range.

**Limitations.** There is no arming, takeoff or landing on the ground, and no trim. A piloted flight ends
where it comes down.

## Geometric controller

- **Issue:** [#27](https://github.com/MatthewK84/MJKPhysics/issues/27)
- **Code:** `mjk_control::multirotor::{flat_state, Geometric, FigureEight}`, flown by
  `mjk_sim::flight::vehicle::Flight` when the airframe's controller is `geometric-se3` or the
  caller passes it

### Summary

The geometric controller of Lee, Leok and McClamroch tracks a trajectory on SE(3), the space of
positions and attitudes, in one loop at 500 Hz. It is selectable in place of the cascade. Where
the cascade feeds forward a trajectory's velocity and acceleration, the geometric controller also
feeds forward its jerk and snap. A multirotor is differentially flat in its position and heading
(Mellinger and Kumar): the attitude, body rates and angular acceleration that fly a trajectory
follow from them, and the controller asks for those rates and that angular acceleration directly.

Three changes from the 2010 paper let it recover from any attitude on a vehicle whose motors lag.
Within their limits the law is Lee's.

1. **A large-angle attitude error.** The paper's error, $`\tfrac12(R_d^\top R - R^\top
   R_d)^\vee`$, has the length $`\sin\theta`$ for an error of $`\theta`$, which shrinks past a
   quarter turn: started 178° from level, the example crept for half a second and was still not
   settled upright after 8 s.
   The error used here is the large-angle form of Lee (2012), whose length grows as
   $`2\sin(\theta/2)`$.
2. **A cap on the rate the attitude error asks for,** 4 rad/s, as the cascade caps its rate
   setpoint. Without it the example spun past 15 rad/s recovering from knocks of 90° to 150°,
   and its rotors, which lag by about 76 ms and only coast down, could not stop the spin before
   it overshot into a tumble.
3. **A cap on the commanded tilt,** 35°, as the cascade's. Without it a start far from the
   trajectory's position and velocity asks for large tilts: the example reached 79° in the
   figure-eight's first second.

The vehicle's own attitude is not capped, and it flies through inverted to recover.

It flies position hold, velocity, missions and trajectories. The pilot's modes (acro, angle and
altitude hold) are the cascade's, and asking the geometric controller for one is an error.

### Assumptions

1. **The controller knows the vehicle,** as for the cascade.
2. **The trajectory is smooth** to its fourth derivative and its heading to its second.
3. **The rotors' lag is not compensated.** The fed-forward angular acceleration arrives at the
   rotors about 76 ms late at the example's hover.
4. **No integral action.** Steady forces the model leaves out, such as the body's drag, leave a
   steady error; the cascade's velocity integrals remove it.

### Flat outputs

In north-east-down axes with $`\mathbf e_3 = (0, 0, 1)`$, the thrust $`c`$ per unit mass acts
along $`-\mathbf b_3`$, the body's $`-z`$ axis. For a trajectory with acceleration $`\mathbf a`$:

```math
c\,\mathbf b_3 = g\,\mathbf e_3 - \mathbf a
\qquad\text{(MRC-9)}
```

The heading $`\psi`$ sets the nose as near $`\mathbf b_{1c} = (\cos\psi, \sin\psi, 0)`$ as the
thrust axis allows:

```math
\mathbf b_2 = \frac{\mathbf b_3 \times \mathbf b_{1c}}{\lVert\mathbf b_3 \times \mathbf b_{1c}\rVert},\qquad
\mathbf b_1 = \mathbf b_2 \times \mathbf b_3,\qquad
R = \begin{bmatrix}\mathbf b_1 & \mathbf b_2 & \mathbf b_3\end{bmatrix}
\qquad\text{(MRC-10)}
```

Differentiating Eq. (MRC-9) with jerk $`\mathbf j`$, and using $`\dot{\mathbf b}_3 = R\,(\boldsymbol
\omega \times \mathbf e_3) = q\,\mathbf b_1 - p\,\mathbf b_2`$, gives the roll and pitch rates;
differentiating the heading's constraint $`\mathbf b_2 \cdot \mathbf b_{1c} = 0`$ gives the yaw
rate, with $`\mathbf b_{1c}^\perp = (-\sin\psi, \cos\psi, 0)`$:

```math
\dot c = -\mathbf j \cdot \mathbf b_3,\qquad
\dot{\mathbf b}_3 = \frac{-\mathbf j - \dot c\,\mathbf b_3}{c},\qquad
q = \dot{\mathbf b}_3 \cdot \mathbf b_1,\quad
p = -\dot{\mathbf b}_3 \cdot \mathbf b_2,\quad
r = \frac{p\,\mathbf b_3 \cdot \mathbf b_{1c} + \dot\psi\,\mathbf b_2 \cdot \mathbf b_{1c}^\perp}{\mathbf b_1 \cdot \mathbf b_{1c}}
\qquad\text{(MRC-11)}
```

Once more, with snap $`\mathbf s`$, and $`R^\top\ddot{\mathbf b}_3 = \dot{\boldsymbol\omega} \times
\mathbf e_3 + \boldsymbol\omega \times (\boldsymbol\omega \times \mathbf e_3)`$:

```math
\ddot c = -\mathbf s \cdot \mathbf b_3 + c\,\lVert\dot{\mathbf b}_3\rVert^2,\qquad
\ddot{\mathbf b}_3 = \frac{-\mathbf s - \ddot c\,\mathbf b_3 - 2\dot c\,\dot{\mathbf b}_3}{c},\qquad
(\dot q, -\dot p) = \left(R^\top\ddot{\mathbf b}_3 - \boldsymbol\omega \times (\boldsymbol\omega \times \mathbf e_3)\right)_{x,y}
```

```math
\dot r = \frac{\dot p\,\mathbf b_3 \cdot \mathbf b_{1c}
+ R\left(\boldsymbol\omega \times (\boldsymbol\omega \times \mathbf e_2)\right) \cdot \mathbf b_{1c}
+ 2\,\dot{\mathbf b}_2 \cdot \dot{\mathbf b}_{1c} + \mathbf b_2 \cdot \ddot{\mathbf b}_{1c}}{\mathbf b_1 \cdot \mathbf b_{1c}},\qquad
\dot{\mathbf b}_2 = p\,\mathbf b_3 - r\,\mathbf b_1
\qquad\text{(MRC-12)}
```

Only the parts of $`\dot{\mathbf b}_3`$ and $`\ddot{\mathbf b}_3`$ across $`\mathbf b_3`$ enter
the rates, so the code computes $`\dot{\mathbf b}_3 = -\mathbf j_\perp / c`$ and
$`\ddot{\mathbf b}_3 = (-\mathbf s_\perp - 2\dot c\,\dot{\mathbf b}_3) / c`$ and never needs
$`\ddot c`$; in $`\dot r`$ the terms along $`\mathbf b_2`$ drop out, as
$`\mathbf b_2 \perp \mathbf b_{1c}`$.

The map is undefined in free fall, $`c = 0`$, and with the nose straight up or down,
$`\mathbf b_1 \cdot \mathbf b_{1c} = 0`$; there nothing is fed forward.

### Figure-eight

The tracking test flies a level lemniscate of Gerono about a center $`\mathbf p_0`$, with
$`\Omega = 2\pi/T`$ for a lap of $`T`$:

```math
\mathbf p(t) = \mathbf p_0 + \left(A\sin\Omega t,\ B\sin 2\Omega t,\ 0\right)
\qquad\text{(MRC-13)}
```

Its derivatives to snap are closed-form. With $`A`$ = 5 m, $`B`$ = 2.5 m and $`T`$ = 8.4 s it
reaches 5.3 m/s and 5.6 m/s², about 30° of tilt, inside the cascade's 35° so that the test is
about tracking, not saturation.

### Control law

With position and velocity errors $`\mathbf e_x = \mathbf p - \mathbf p_d`$ and $`\mathbf e_v =
\mathbf v - \mathbf v_d`$, the thrust per unit mass, as a vector, that drives them to zero is:

```math
\mathbf w = k_x\,\mathbf e_x + k_v\,\mathbf e_v + g\,\mathbf e_3 - \mathbf a_d
\qquad\text{(MRC-14)}
```

The thrust is its part along the body's axis, and the commanded attitude is Eq. (MRC-10) for
$`\mathbf w`$ with its horizontal part $`\mathbf w_h`$ cut to the largest tilt:

```math
T = \operatorname{clamp}\left(m\,\mathbf w \cdot R\,\mathbf e_3,\ 0,\ T_{\max}\right),\qquad
\lVert\mathbf w_h\rVert \le w_z\tan\theta_{\max}
\qquad\text{(MRC-15)}
```

If $`\mathbf w`$ does not point down through the body ($`w_z \le 0`$), the commanded attitude is
level. The attitude and rate errors, the first in Lee's large-angle form scaled to one radian per
radian near the setpoint:

```math
\mathbf e_R = \frac{(R_d^\top R - R^\top R_d)^\vee}{\sqrt{1 + \operatorname{tr} R_d^\top R}},\qquad
\mathbf e_\Omega = \boldsymbol\omega - R^\top R_d\,\boldsymbol\omega_d
\qquad\text{(MRC-16)}
```

$`\lVert\mathbf e_R\rVert = 2\sin(\theta/2)`$; a half-turn away the error has no direction and is
taken as zero. With $`\boldsymbol\omega_d`$ and $`\dot{\boldsymbol\omega}_d`$ from Eqs. (MRC-11)
and (MRC-12) for the reference, and the rate that corrects the attitude error held to
$`\omega_{\max}`$, the moment is:

```math
\boldsymbol\omega_e = \operatorname{sat}_{\omega_{\max}}\!\left(-\frac{k_R}{k_\Omega}\,\mathbf e_R\right),\qquad
\mathbf M = J\left(-k_\Omega\left(\mathbf e_\Omega - \boldsymbol\omega_e\right)
- \boldsymbol\omega \times R^\top R_d\,\boldsymbol\omega_d + R^\top R_d\,\dot{\boldsymbol\omega}_d\right)
+ \boldsymbol\omega \times J\boldsymbol\omega
\qquad\text{(MRC-17)}
```

$`\operatorname{sat}`$ scales a vector down to the length given, keeping its direction. Below the
cap $`-k_\Omega(\mathbf e_\Omega - \boldsymbol\omega_e) = -k_R\,\mathbf e_R - k_\Omega\,\mathbf
e_\Omega`$, Lee's law.

Lee's gains $`k_x`$, $`k_v`$ (force) and $`k_R`$, $`k_\Omega`$ (moment) are written here per unit
mass and inertia, so they are bandwidths, as the cascade's are.

### Validity range

- **Trajectories within the thrust and tilt the vehicle has.** Beyond them the allocator cuts the
  wrench and there is no integral to wind up, but the tracking error grows.
- **Gains below the motors' lag.** On the example, a ratio $`k_R/k_\Omega`$ of 4 or less with
  $`k_\Omega`$ = 30 1/s to 40 1/s oscillates on the figure-eight. With $`k_\Omega`$ = 30 1/s,
  $`k_R`$ = 200 1/s² fails to right the example from some knocks past 130°, even at the default
  rate cap of 4 rad/s.
- **Any starting attitude but exactly inverted,** where $`\mathbf e_R = 0`$.

### Parameters

An airframe's `[controller]` table, kind `geometric-se3`, sets any of them by name; a name the
geometric controller does not have is refused.

| Name | Meaning | Default | Unit |
|---|---|---:|---|
| `position_k` | $`k_x/m`$: acceleration per position error | 6.25 | 1/s² |
| `velocity_k` | $`k_v/m`$: acceleration per velocity error | 4.5 | 1/s |
| `attitude_k` | $`J^{-1}k_R`$: angular acceleration per attitude error | 150 | 1/s² |
| `rate_k` | $`J^{-1}k_\Omega`$: angular acceleration per rate error | 30 | 1/s |
| `max_tilt` | largest commanded tilt | 35 | ° |
| `max_rate` | largest rate the attitude error asks for, $`\omega_{\max}`$ | 4 | rad/s |

The defaults put the position loop at 2.5 rad/s, damped at 0.9, and the attitude loop at
12.2 rad/s, damped at 1.2.

### Unit tests

- **Flat outputs:** on a level circle at constant speed, the tilt is
  $`\arctan(v^2/rg)`$, the body rates are the turn rate about the thrust axis and the angular
  acceleration is zero; on the figure-eight, the rates and angular acceleration match finite
  differences of the attitude and rates to $`10^{-6}`$; free fall and a nose straight up are
  refused.
- **Figure-eight:** each derivative matches the finite difference of the one before.
- **Controller:** at the reference, the wrench is the weight and the fed-forward moment; the
  attitude error is $`2\sin(\theta/2)`$ about the right axis, also past a quarter turn; the tilt
  and rate caps; gains by name, and refused names and values, in code and in the airframe file;
  the pilot's modes are refused.
- **The example in flight:** it holds its hover, flies a velocity and a mission, recovers from a
  120° knock about pitch, and is chosen by its airframe file's `kind`.

### The study

`mjk validate geometric-control` flies the [example quadrotor](../airframes/example-quadrotor.md)
as the cascade's study does, at tier 0 through the simulation loop at 1 kHz. Each controller flies
the figure-eight of Eq. (MRC-13) from a hover at its center; the path starts at once, at full
speed, and the error is measured over laps 2 and 3. The cascade is fed the path's velocity and
acceleration. The geometric controller must track it more closely. It must then recover from
knocks of 60° to 178° about roll, pitch and the axis between them, starting at rest with its
rotors at hover speed: upright within 10° by 3.5 s, and within 0.5 m of where it started by 6 s.
The issue's target, a near-inverted start, is the 178° rows. The cascade, for comparison, is
upright from those in about 3.1 s.

{{#include ../validation/geometric-control.md}}

*Generated by `mjk validate geometric-control`. A test fails if this page no longer matches the
code, and CI requires the WebAssembly build to print the same bytes.*

### Limitations

- **No integral action,** so steady disturbances leave a steady error.
- **No motor-lag compensation,** which bounds the attitude gains and the rate cap, and so how
  fast it can right itself: up to 2.8 s from 178° on the example, and up to 3.6 s from other
  knocks between those in the table.
- **The figure-eight is closed-form.** Missions flown as polynomial trajectories are on the
  [trajectories](trajectory.md) page.

## Slung loads

- **Issue:** [#59](https://github.com/MatthewK84/MJKPhysics/issues/59)
- **Code:** `mjk_control::multirotor::damp_swing`

Under either controller the swing of a [load on a rope](joints.md#a-slung-load) can be damped. The setpoint drifts after
the load, and the controller flies the drifting setpoint as it would any other.

A load on a rope of the length $`L`$ below a vehicle at $`\mathbf p`$ is off by $`\mathbf r`$, whose horizontal part
$`\mathbf r_h`$ obeys, for small angles:

```math
\ddot{\mathbf r}_h = -\frac{g}{L}\,\mathbf r_h - \ddot{\mathbf p}_h
\qquad\text{(MRC-18)}
```

A vehicle whose acceleration gains $`2\zeta\omega\,\dot{\mathbf r}_h`$, with $`\omega = \sqrt{g/L}`$, thus gives the
swing the damping ratio $`\zeta`$. An acceleration alone does not get far: the position and velocity loops work against
it. So the position and velocity that belong to it are added too. They follow from the load's own motion, since
$`\dot{\mathbf v}_{l,h} = -\omega^2\,\mathbf r_h`$ for its velocity $`\mathbf v_l`$. Counted from a load that follows the
setpoint without swinging, all three are:

```math
\Delta\mathbf p_d = \frac{2\zeta}{\omega}\left(\mathbf v_d - \mathbf v_l\right)_h,\quad
\Delta\mathbf v_d = 2\zeta\omega\left(\mathbf r + \frac{\mathbf a_d}{\omega^2}\right)_h,\quad
\Delta\mathbf a_d = 2\zeta\omega\left(\dot{\mathbf r} + \frac{\mathbf j_d}{\omega^2}\right)_h
\qquad\text{(MRC-19)}
```

A velocity setpoint takes $`2\zeta\omega\,\mathbf r_h`$ alone. While the rope pulls, the controllers also count the load's
mass as the vehicle's.

- **The ratio is an upper bound.** It is what a vehicle gives that follows its setpoint exactly. In a linear model of the
  X500 with the 0.5 kg load of the example scenario, whose tilt lags by a quarter of a second, a ratio of 0.3 raises the
  swing's damping ratio from 0.08 to 0.20. The position loop alone damps it a little, as the load drags the vehicle along.
- **The load's motion is known exactly,** as the vehicle's is. A real vehicle has to estimate it.
- **A pilot's angles and rates are flown as given,** and leave the load to swing.

`crates/mjk-control/tests/swing.rs`: a vehicle that follows its setpoint exactly gives the swing the ratio asked for, to a
thousandth, and a load that follows a track without swinging changes nothing.

## References

- D. Brescianini, M. Hehn, R. D'Andrea, "Nonlinear quadrocopter attitude control," Technical
  Report, ETH Zurich, 2013.
- PX4 Autopilot documentation, "Controller Diagrams: Multicopter Control Architecture",
  https://docs.px4.io.
- R. Mahony, V. Kumar, P. Corke, "Multirotor aerial vehicles: modeling, estimation, and control
  of quadrotor," *IEEE Robotics & Automation Magazine*, vol. 19, no. 3, pp. 20–32, 2012.
- T. Lee, M. Leok, N. H. McClamroch, "Geometric tracking control of a quadrotor UAV on SE(3),"
  *Proc. 49th IEEE Conference on Decision and Control*, pp. 5420–5425, 2010.
- T. Lee, "Exponential stability of an attitude tracking control system on SO(3) for large-angle
  rotational maneuvers," *Systems & Control Letters*, vol. 61, no. 1, pp. 231–237, 2012.
- D. Mellinger, V. Kumar, "Minimum snap trajectory generation and control for quadrotors,"
  *Proc. IEEE International Conference on Robotics and Automation*, pp. 2520–2525, 2011.
