# Control allocation

- **Issue:** [#25](https://github.com/MatthewK84/MJKPhysics/issues/25)
- **Code:** `mjk_control::allocation::{Effectiveness, RotorGeometry, Wrench}`,
  `mjk_sim::allocator::Allocator`, `mjk_aero::propulsion::DcMotor::duty_for_speed`
- **Equation prefix:** `ALLOC`

## Summary

A multirotor's controller asks for a wrench: a collective thrust and three moments about the
center of mass. Control allocation turns that request into a thrust for each rotor, then into an
ESC command for each rotor.

- **The effectiveness matrix** comes from each rotor's hub, thrust axis, spin and ratio of torque
  to thrust. Nothing is a hand-typed mixer table, so quad X, quad +, hexa and octo layouts all run
  the same code.
- **The pseudo-inverse** gives the least-squares thrusts that produce the request exactly.
- **Desaturation** applies when those thrusts do not fit between zero and each rotor's maximum.
  It keeps as much roll and pitch as fits, then as much yaw, then the collective thrust nearest
  the request. This is the priority order of PX4's airmode. Each step is a closed form, with no
  iteration.
- **Commands linear in thrust** come from inverting the steady motor and propeller curve at the
  measured bus voltage.
- **The current limit** of the motor and ESC bounds each rotor's thrust as the voltage does.
  Without that bound, commands near full thrust would change nothing: the limit, not the command,
  would set the speed, and the controller would lose roll and pitch.

## Assumptions

1. **The allocator knows the rotors as tier 0 does:** $`T = k_T\Omega^2`$ and
   $`Q = k_Q\Omega^2`$. The coefficients are written in the airframe file, or generated at the
   [hover calibration](rotor-tiers.md#calibration), whatever tier the simulation flies.
2. **Four components.** The wrench is thrust along body $`-z`$ and the three moments. Thrust axes
   may tilt, but in-plane forces are not allocated.
3. **Each rotor's thrust lies between zero and the most it can hold:** its thrust at full command
   at the present bus voltage, or at the current limit of its motor or ESC if that is less. There
   is no idle floor.
4. **Steady state.** A command is the duty cycle that holds the thrust's rotor speed once the
   motor has settled. The ESC's latency and slew, and the motor's time constant, are the
   controller's to handle.
5. **The collective raises every rotor:** one newton more of collective thrust raises every
   rotor's thrust. Layouts where it does not are refused.

## Equations

### Effectiveness

Rotor $`j`$ has its hub at $`\mathbf r_j`$ from the center of mass and unit thrust axis
$`\mathbf a_j`$, both in body axes. It spins with sign $`\sigma_j = -1`$ counterclockwise about
$`\mathbf a_j`$ and $`+1`$ clockwise, and has torque ratio $`\kappa_j = k_{Q,j}/k_{T,j}`$. Its thrust
$`T_j`$ contributes column $`j`$ of the $`4 \times n`$ effectiveness matrix:

```math
\mathbf b_j = \begin{bmatrix} -a_{j,z} \\ \mathbf r_j \times \mathbf a_j
  + \sigma_j\,\kappa_j\,\mathbf a_j \end{bmatrix},
\qquad
\mathbf w = \begin{bmatrix} T \\ \mathbf M \end{bmatrix} = B\,\mathbf t, \qquad
B = \begin{bmatrix} \mathbf b_1 & \cdots & \mathbf b_n \end{bmatrix}
\qquad\text{(ALLOC-1)}
```

The second term is the reaction to the rotor's torque, which turns the body against the spin, as
in [Eq. (BODY-7)](body-aero.md#rotor-loads-on-the-body). With $`B`$ of full rank 4, its
pseudo-inverse is the right inverse of least norm:

```math
B^{+} = B^{\mathsf T}\left(B B^{\mathsf T}\right)^{-1}, \qquad B\,B^{+} = I_4
\qquad\text{(ALLOC-2)}
```

$`B B^{\mathsf T}`$ is inverted by Gauss–Jordan elimination with partial pivoting. A pivot below
$`10^{-9}`$ of its largest diagonal entry means the layout cannot produce the four components
independently, and it is refused. For example, four rotors that all spin the same way cannot yaw.

### Unsaturated allocation

```math
\mathbf t = B^{+}\,\mathbf w
\qquad\text{(ALLOC-3)}
```

When every $`t_j`$ lies within $`[0, T_{\max,j}]`$, this is the answer, and $`B\,\mathbf t = \mathbf w`$
to rounding.

### Desaturation

Write $`\mathbf c = B^{+}\mathbf e_T`$ for the thrusts of one newton of collective, and
$`\mathbf p`$ and $`\mathbf y`$ for the thrusts of the requested roll and pitch moments and of the
requested yaw moment, each a combination of the columns of $`B^{+}`$. Shifting the collective by
$`c`$ moves the thrusts along $`\mathbf c`$ and changes no moment. Thrusts $`\mathbf v`$ can be
brought within the limits by some collective exactly when the interval

```math
c_{\mathrm{lo}} = \max_j \frac{-v_j}{c_j}, \qquad
c_{\mathrm{hi}} = \min_j \frac{T_{\max,j} - v_j}{c_j}
\qquad\text{(ALLOC-4)}
```

is not empty, $`c_{\mathrm{lo}} \le c_{\mathrm{hi}}`$. Every $`c_j > 0`$ by assumption 5. For a base
$`\mathbf v`$ that fits, the largest share $`k \in [0, 1]`$ of a further direction $`\mathbf d`$ that
still fits follows from every pair of rotors $`i`$, $`j`$:

```math
k \le \frac{\dfrac{T_{\max,i} - v_i}{c_i} + \dfrac{v_j}{c_j}}{\dfrac{d_i}{c_i} - \dfrac{d_j}{c_j}}
\quad\text{for every pair with}\ \frac{d_i}{c_i} > \frac{d_j}{c_j}
\qquad\text{(ALLOC-5)}
```

The allocation takes the three in priority order:

```math
k_{rp} = k(\mathbf 0,\ \mathbf p), \qquad
k_{y} = k(k_{rp}\,\mathbf p,\ \mathbf y), \qquad
\mathbf t = k_{rp}\,\mathbf p + k_y\,\mathbf y
  + \operatorname{clamp}\!\left(T,\ c_{\mathrm{lo}},\ c_{\mathrm{hi}}\right)\mathbf c
\qquad\text{(ALLOC-6)}
```

Roll and pitch are scaled together, so the moment keeps its direction. Yaw takes what room is
left. The collective is the requested thrust moved into the remaining interval. When the request
fits, $`k_{rp} = k_y = 1`$, the clamp changes nothing, and (ALLOC-6) is (ALLOC-3). At most 64
pairs are compared for eight rotors.

### Commands

The command that holds rotor speed $`\Omega = \sqrt{T/k_T}`$ in steady state comes from the
[DC motor model](motor.md), Eqs. (MOT-1) to (MOT-3), against the load $`k_Q\Omega^2`$ from a bus at
$`V`$. It is the inverse of Eq. (MOT-7):

```math
d = \frac{1}{V}\left(\frac{\Omega}{K_v} + R\left(I_0 + k_Q\,\Omega^2 K_v\right)\right)
\qquad\text{(ALLOC-7)}
```

For the lag tier, Eq. (MOT-8), $`d = S^{-1}(\Omega)`$, which is $`\Omega/\Omega_{\max}`$ for a
top speed alone, and its limit is at $`\Omega = S(1)`$. Each rotor's limit is its thrust at the
lower of two speeds, the one that full command holds, from Eq. (MOT-7) at $`d = 1`$, and the one
that the current limit holds:

```math
T_{\max} = k_T\,\min\!\left(\Omega_{\mathrm{ss}}(V),\ \Omega_I\right)^2
\qquad\text{(ALLOC-8)}
```

In steady state the current is $`I_0 + k_Q\,\Omega^2 K_v`$, the bracket of (ALLOC-7), so the current
limit $`I_{\max}`$, the lower of the motor's and the ESC's, holds

```math
\Omega_I = \sqrt{\frac{I_{\max} - I_0}{k_Q\,K_v}}
\qquad\text{(ALLOC-9)}
```

It is zero for a limit at or below $`I_0`$. There is no such bound without a limit, or for the lag
tier, which has no current.

Commands are therefore linear in thrust as the motor model sees it, and a sagging battery lowers
the limits rather than the thrust delivered per command.

## Validity range

- **One to eight rotors** with a layout of rank 4 whose collective raises every rotor. Hub, axis
  and torque ratio must be finite.
- **Limits** must be finite and not negative, one per rotor. The request must be finite.
- **The bus voltage** must be positive and finite. Below the voltage that turns a motor at all,
  its limit is zero.
- **Steady state:** commands are right once the motor has settled. During a fast change the
  thrust lags the command by the motor's time constant.

## Parameters

| Symbol | Meaning | Unit | Typical value | Source |
|---|---|---|---|---|
| $`\mathbf r_j`$, $`\mathbf a_j`$, $`\sigma_j`$ | Hub, thrust axis and spin | m, —, — | | `rotors[#]` in the airframe file |
| $`k_T`$, $`k_Q`$ | Tier 0 coefficients | N·s², N·m·s² | $`1.5\times10^{-5}`$, $`2.2\times10^{-7}`$ | Written, or generated at hover |
| $`K_v`$, $`R`$, $`I_0`$ | Motor constants | rad/(s·V), Ω, A | 96.3, 0.117, 0.4 | `motors` |
| $`I_{\max}`$ | Current limit | A | 15 | `max_current` in `motors` and `escs`, the lower |
| $`V`$ | Bus voltage | V | 9.9 to 12.6 for 3 cells | Measured, each call |

## Implementation notes

- **Fixed size, no allocation.** The matrix is $`4\times8`$ and the pseudo-inverse $`8\times4`$, with
  unused columns zero. An allocation and its commands allocate nothing. A test counts
  allocations over 1000 commands, many of them saturated.
- **Separate layers.** `mjk_control` holds the allocation and knows only geometry, thrusts and
  limits. `mjk_sim::allocator` reads the airframe file, the tier 0 coefficients and the motors,
  and turns thrusts into commands. The motor's inverse is `DcMotor::duty_for_speed`.
- **Flags.** Each allocation reports the shares of roll and pitch and of yaw that were kept, and
  whether anything was reduced. Each command reports whether its rotor's limit is set by the
  current or by the voltage.

## Validation

For quad X, quad +, hexa X and octo X layouts built from geometry:

- **The pseudo-inverse is a right inverse,** $`B\,B^{+} = I`$ to $`10^{-12}`$.
- **Hover** shares the thrust equally to $`10^{-12}`$.
- **Unsaturated requests are produced exactly.** Over 200 requests per layout, each made from
  thrusts within the limits, the achieved wrench matches the request to $`10^{-12}`$, and the
  thrusts are the pseudo-inverse's.
- **Too much yaw** is cut while roll and pitch are produced exactly. The yaw kept is the
  reported share, and some rotor sits at each limit, so no more yaw would fit.
- **Too much roll and pitch** keep their direction. Yaw takes what is left, and some rotor sits
  at each limit.
- **The collective gives way last.** Too much or too little thrust keeps every moment and moves
  the collective to the edge of its interval.
- **A cut moment is reported** even when the thrust is met exactly.
- **Every refusal** is named.

Five uneven, slightly tilted rotors, whose $`B\,B^{\mathsf T}`$ is full rather than diagonal,
also give a right inverse to $`10^{-12}`$. The rank test is relative: a quad with 1 km arms is
refused when its yaw weighs less than $`10^{-9}`$ of roll and pitch, and kept when it weighs more.

For the example quadrotor:

- Hover commands hold a quarter of the weight on each rotor. The motor model's steady speed at
  each command gives back the thrust to $`10^{-9}`$.
- The torque ratio and moment arms come from the coefficients and geometry, measured from a
  center of gravity moved off the rotors' center.
- Without a current limit, the largest thrust is full command's and follows the bus voltage.
- With a lowered current limit, a rotor at its largest thrust draws the limit to $`10^{-9}`$, and
  its command is below full. The current limit bounds the thrust only where it is reached before
  the voltage's bound.
- A lag-tier motor commands speed over its maximum, and a current limit changes nothing.

For the Holybro X500 V2, whose motors reach their 17 A limit before full command: asked for 20° of
roll with every rotor at its largest thrust, it holds the roll within 0.5° from 2 s on. With the
voltage's bound alone it swung between 17.5° and 22.6° for as long as it was flown.

The motor's inverse is tested against Eq. (MOT-7) to $`10^{-12}`$.

## Limitations

- **No in-plane forces:** tilted-rotor and fully actuated layouts need a 6-D allocation.
- **Steady-state commands:** no dynamic inversion of the motor's lag; the controller's loops
  ([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)) carry that.
- **Tier 0 knowledge:** the allocator does not see the climb, forward-flight or ground effects
  that tiers 1 to 3 and the [body aerodynamics](body-aero.md) add. Feedback corrects them.
- **No idle floor, no motor failure handling.**

## References

- T. A. Johansen, T. I. Fossen, "Control allocation — A survey," *Automatica*, vol. 49, no. 5,
  pp. 1087–1103, 2013.
- PX4 Autopilot documentation, "Control Allocation (Mixing)", https://docs.px4.io.
- R. Mahony, V. Kumar, P. Corke, "Multirotor aerial vehicles: modeling, estimation, and control
  of quadrotor," *IEEE Robotics & Automation Magazine*, vol. 19, no. 3, pp. 20–32, 2012.
