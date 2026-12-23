# Rotor in oblique flow

- **Issues:** [#22](https://github.com/MatthewK84/MJKPhysics/issues/22),
  [#109](https://github.com/MatthewK84/MJKPhysics/issues/109)
- **Code:** `mjk_aero::rotor::{Propeller::solve_oblique, FlapHinge, inflow_rate}`,
  `mjk_aero::rotor::{Propeller::solve_with_inflow, InflowProfile, InducedFlow}`,
  `mjk_sim::validation::{rotor_drag, dynamic_inflow}`
- **Equation prefix:** `ROTF`

## Summary

A multirotor in forward flight meets the air at an angle: besides the axial component of the
[propeller model](propeller.md), the hub moves through the air in the plane of rotation. The
blade going forward, the advancing blade, sees more airspeed than the retreating one, and the
difference leaves a force in the plane of the disk that opposes the edgewise motion, the
H-force. At low speed it is close to linear in the airspeed. Multirotor state estimators lean on
that rotor drag (Mahony, Kumar and Corke, 2012), and this page computes it from the blades.

The axial model is extended in three steps. Each annulus keeps one induced velocity, uniform
around the azimuth, from Glauert's momentum theory with the resultant velocity at the disk. The
blade elements are evaluated at 24 azimuths and averaged, which gives thrust, torque, the H-force
and a side force. Blades may flap about an equivalent spring hinge; the first harmonic of the
flapping tilts the thrust and loads the hub. Pitt and Peters' dynamic inflow gives the rate at
which the inflow follows a change of loading. With it the blades can also be solved in a given
induced flow, a state to integrate, so that the air lags the rotor by a few milliseconds.

## Assumptions

1. **Rotor axes.** $`z`$ is the thrust axis, $`x`$ the direction of the hub's edgewise motion, and
   $`y = z \times x`$. The azimuth $`\psi`$ is measured from the trailing position, $`-x`$, in the
   direction of rotation. Seen from the thrust side a counterclockwise rotor advances at
   $`\psi = 90°`$, on the $`-y`$ side; a clockwise rotor is its mirror image in $`y`$.
2. **One inflow per annulus,** uniform in azimuth. The fore-and-aft gradient of the skewed wake
   is left to the dynamic inflow model, (ROTF-12) to (ROTF-14).
3. **Glauert's momentum theory** with the resultant velocity at the disk, and Prandtl's losses
   of (BEMT-5) and (BEMT-6) at the mean inflow angle.
4. **Quasi-steady blade elements:** the airfoil polar of the axial model at every azimuth, with
   no unsteady aerodynamics, no radial flow and no reversed-flow correction; the polar covers
   every angle, so the retreating blade's root is evaluated, not excluded.
5. **Flapping is small and first harmonic.** A propeller has no hinge but its blades bend; each
   is modeled as a rigid blade on a spring hinge at the hub with the same Lock number and rotating
   flap frequency. Without these two numbers the blades are rigid.
6. **Small advance ratios,** $`\mu \le 0.3`$; above it the result is flagged.

## Equations

### Blade element at an azimuth

With the axial speed $`V_z`$ (positive in climb), the edgewise speed $`V_x \ge 0`$, the annulus's
induced velocity $`v`$ and the flap angle $`\beta(\psi)`$ of (ROTF-8), the velocities at the blade
element, its inflow angle, angle of attack and Reynolds number are

```math
U_T = \Omega r + V_x \sin\psi, \quad
U_P = V_z + v + r\Omega\,\frac{d\beta}{d\psi} + V_x\,\beta\cos\psi, \quad
\phi = \operatorname{atan2}(U_P, U_T), \quad \alpha = \theta - \phi, \quad
\mathrm{Re} = \frac{\rho W c}{\mu}
\qquad\text{(ROTF-1)}
```

with $`W^2 = U_P^2 + U_T^2`$. One blade element of width $`\Delta r`$ gives thrust and in-plane
drag

```math
\delta T = \tfrac12 \rho W^2 c\left(C_l\cos\phi - C_d\sin\phi\right)\Delta r, \qquad
\delta F = \tfrac12 \rho W^2 c\left(C_l\sin\phi + C_d\cos\phi\right)\Delta r
\qquad\text{(ROTF-2)}
```

### Momentum

Glauert's momentum theory for the annulus uses the resultant velocity at the disk:

```math
\Delta T_{\text{M}} = 4\pi\rho\, r F\,\sqrt{V_x^2 + (V_z + v)^2}\; v\,\Delta r
\qquad\text{(ROTF-3)}
```

with the loss $`F`$ of (BEMT-6) at $`\bar\phi = \operatorname{atan2}(V_z + v, \Omega r)`$. With
$`V_x = 0`$ it is (BEMT-4).

### Averaging over azimuth

The blade elements are evaluated at $`K = 24`$ azimuths $`\psi_k = 2\pi k / K`$, and the mean of
any quantity $`q`$ is $`\langle q \rangle = \frac1K\sum_k q(\psi_k)`$. Each annulus's induced
velocity solves

```math
R(v) = B\,\langle \delta T \rangle(v) - \Delta T_{\text{M}}(v) = 0
\qquad\text{(ROTF-4)}
```

in the bracket of (BEMT-14), by 60 halvings, with the flap angles held.

### In-plane forces

The H-force acts along $`-x`$, against the edgewise motion, and the side force along $`+y`$.
For a counterclockwise rotor, from the drag of each element and the tilt of its thrust,

```math
\Delta H = B\left\langle \delta F\sin\psi - \delta T\,\beta\cos\psi \right\rangle, \qquad
\Delta Y = B\left\langle \delta F\cos\psi + \delta T\,\beta\sin\psi \right\rangle
\qquad\text{(ROTF-5)}
```

### Totals

```math
T = \sum B\langle\delta T\rangle, \quad
Q = \sum B\langle\delta F\rangle\, r, \quad
H = \sum \Delta H, \quad Y = \sum \Delta Y, \quad
P = Q\Omega, \quad \mu = \frac{V_x}{\Omega R}
\qquad\text{(ROTF-6)}
```

For a clockwise rotor $`Y`$, the roll moment and $`\beta_{1s}`$ change sign and nothing else does.
With $`V_x = 0`$ the solver returns the axial solve's thrust, torque and power, to the bit.

### Flags

The advancing tip is the fastest point of the disk, and momentum theory fails in the vortex-ring
band:

```math
M_{\text{tip}} = \frac{\sqrt{(\Omega R + V_x)^2 + V_z^2}}{a} > 0.3, \qquad
\mu > 0.3, \qquad -2 \le \frac{V_z}{v_h} < 0
\qquad\text{(ROTF-7)}
```

with $`v_h`$ of (BEMT-16) from the present thrust. Each is flagged.

### Flapping

The flap angle, positive with the blade up, is its first harmonic in azimuth:

```math
\beta(\psi) = \beta_0 + \beta_{1c}\cos\psi + \beta_{1s}\sin\psi, \qquad
\frac{d\beta}{d\psi} = \beta_{1s}\cos\psi - \beta_{1c}\sin\psi
\qquad\text{(ROTF-8)}
```

The equivalent hinge is set by the Lock number $`\gamma`$ and the rotating flap frequency over
the rotor speed, $`\nu \ge 1`$. The Lock number, the ratio of aerodynamic to inertial flap
moments, fixes the blade's flap inertia about the hub; it is quoted at sea level with a lift
slope of $`2\pi`$:

```math
I_b = \frac{\rho_0\, a_0\, c_{0.75}\, R^4}{\gamma}, \qquad
\rho_0 = 1.225\ \text{kg/m}^3, \quad a_0 = 2\pi
\qquad\text{(ROTF-9)}
```

with $`c_{0.75}`$ the chord at $`0.75R`$. The flap equation
$`\beta'' + \nu^2\beta = M_\beta / (I_b\Omega^2)`$, with $`M_\beta = \sum \delta T\, r`$ one
blade's aerodynamic flap moment, balanced harmonic by harmonic, is

```math
\nu^2\beta_0 = \frac{\langle M_\beta\rangle}{I_b\Omega^2}, \qquad
(\nu^2 - 1)\,\beta_{1c} = \frac{2\langle M_\beta\cos\psi\rangle}{I_b\Omega^2}, \qquad
(\nu^2 - 1)\,\beta_{1s} = \frac{2\langle M_\beta\sin\psi\rangle}{I_b\Omega^2}
\qquad\text{(ROTF-10)}
```

The inflow and the flapping depend on each other. Four passes alternate between them: each
solves every annulus's inflow with the flap angles held, then the three equations of (ROTF-10)
with the inflow held, by six Newton steps with a forward-difference Jacobian, from the previous
angles. The loads are then computed once more at the final angles. If an angle still moved by
more than $`10^{-6}`$ rad in the last pass, the result is flagged `flapping_unconverged`. With
no edgewise speed the cyclic flap vanishes and $`\beta_0`$ follows from the axial solve's
annulus thrusts.

The spring carries $`I_b\Omega^2(\nu^2 - 1)\,\beta`$ to the hub for each blade. Summed over
$`B \ge 2`$ blades, the hub moments about $`x`$ (roll) and $`y`$ (pitch) are

```math
M_x = -\frac{B}{2}\, I_b\Omega^2(\nu^2 - 1)\,\beta_{1s}, \qquad
M_y = \frac{B}{2}\, I_b\Omega^2(\nu^2 - 1)\,\beta_{1c}
\qquad\text{(ROTF-11)}
```

An articulated blade, $`\nu = 1`$, passes no moment to the hub. In forward flight the disk tilts
back, $`\beta_{1c} < 0`$, and the pitch moment is nose up, $`M_y < 0`$.

### Dynamic inflow

Pitt and Peters' model has three states, the uniform inflow and its two first harmonics, in units
of the tip speed and positive down through the disk:

```math
\lambda(r,\psi) = \lambda_0 + \lambda_{1s}\frac{r}{R}\sin\psi + \lambda_{1c}\frac{r}{R}\cos\psi,
\qquad
\mathbf M\,\frac{d\boldsymbol\lambda}{d(\Omega t)} + \mathbf L^{-1}\boldsymbol\lambda = \mathbf C,
\qquad
\mathbf M = \operatorname{diag}\!\left(\frac{8}{3\pi}, \frac{16}{45\pi}, \frac{16}{45\pi}\right)
\qquad\text{(ROTF-12)}
```

with $`\boldsymbol\lambda = (\lambda_0, \lambda_{1s}, \lambda_{1c})`$ and the forcing
$`\mathbf C = (C_T, C_s, C_c)`$: the thrust coefficient over $`\rho\pi R^2(\Omega R)^2`$, and the
thrust's moments weighted by $`\sin\psi`$ and $`\cos\psi`$ over a further $`R`$, positive with more
thrust on the advancing side and at the trailing edge. In this sign convention the gain matrix of
Peters and HaQuang (1988), in the form of Chen (1989, Eq. 13), is

```math
\mathbf L =
\begin{bmatrix}
\dfrac{1}{2V_T} & 0 & -\dfrac{15\pi}{64 V_m}\tan\dfrac{\chi}{2} \\[1ex]
0 & \dfrac{4}{V_m(1+\cos\chi)} & 0 \\[1ex]
\dfrac{15\pi}{64 V_T}\tan\dfrac{\chi}{2} & 0 & \dfrac{4\cos\chi}{V_m(1+\cos\chi)}
\end{bmatrix}
\qquad\text{(ROTF-13)}
```

The total inflow $`\lambda = \lambda_c + \lambda_0`$, with $`\lambda_c = V_z/\Omega R`$, sets the
mass-flow parameters and the wake skew:

```math
V_T = \sqrt{\mu^2 + \lambda^2}, \qquad
V_m = \frac{\mu^2 + \lambda(\lambda + \lambda_0)}{V_T}, \qquad
\tan\frac{\chi}{2} = \frac{\mu}{V_T + \lambda}, \qquad
\cos\chi = \frac{\lambda}{V_T}
\qquad\text{(ROTF-14)}
```

In steady state with no moments, $`\lambda_0 = C_T/(2V_T)`$, Glauert's uniform inflow, and
$`\lambda_{1c} = \frac{15\pi}{32}\tan\frac{\chi}{2}\,\lambda_0`$, the skewed wake's fore-and-aft
gradient. In hover $`\mathbf L = \operatorname{diag}(1/2, 1, 1)/\lambda_0`$. The model needs the
air to pass down through the disk, $`\lambda > 0`$ and $`V_m > 0`$; otherwise `inflow_rate` is an
error.

### Loads in a given induced flow

To integrate the inflow with a vehicle, the states are velocities, in m/s:
$`\mathbf v = (v_0, v_s, v_c) = \Omega R\,\boldsymbol\lambda`$. The rotor speed then cancels out of
(ROTF-12), so the air keeps moving when the rotor's speed changes or it stops:

```math
\mathbf M R\,\dot{\mathbf v} =
\frac{1}{\rho\pi R^2}\begin{bmatrix} T \\ M_s/R \\ M_c/R \end{bmatrix}
- \bar{\mathbf L}^{-1}\mathbf v
\qquad\text{(ROTF-15)}
```

$`M_s`$ and $`M_c`$ are the thrust's moments weighted by $`\sin\psi`$ and $`\cos\psi`$, and
$`\bar{\mathbf L}`$ is (ROTF-13) with $`V_T`$ and $`V_m`$ in m/s, from $`V_x`$ and
$`V_z + v_0`$. The blade elements see

```math
v_i(r, \psi) = s(r)\,v_0 + \frac{r}{R}\left(v_s\sin\psi + v_c\cos\psi\right),
\qquad
s(r) = \frac{v_i^\text{hover}(r)}{v_h},
\qquad
v_h = \sqrt{\frac{T_\text{hover}}{2\rho\pi R^2}}
\qquad\text{(ROTF-16)}
```

in place of each annulus's solved induced velocity. Pitt and Peters take $`s = 1`$. A propeller's
inflow is far from uniform, and with $`s = 1`$ its hover thrust was 5 to 9 % above the
quasi-steady solve's; $`s`$ is therefore the quasi-steady solve's own spread at the hover
calibration, from which the two models agree there by construction.

Where the air does not pass down through the disk, as when a vehicle brakes into its own wake,
the model has no wake to work with. The flow that carries the wake away is then held at a small
downward one, and an upward induced velocity adds nothing to $`V_m`$:

```math
V_z + v_0 \;\to\; \max\left(V_z + v_0,\; 0.1\,v_h\right), \qquad
v_0 \to \max(v_0, 0) \text{ in } V_m
\qquad\text{(ROTF-17)}
```

The result is flagged `held`. Only the wake is held: the blades see the air as it is. This keeps a
flight going through a short braking; it is not a model of the vortex-ring state.

For a small change in hover, with $`T`$ falling as $`v_0`$ rises, (ROTF-15) is one exponential
whose time constant is

```math
\tau = \frac{\frac{8}{3\pi}R}{4 v_0 + \kappa}, \qquad
\kappa = -\frac{1}{\rho\pi R^2}\frac{\partial T}{\partial v_0}
\approx \frac{B\,\Omega}{2\pi R^2}\sum a\,c\,r\,s\,\Delta r
\qquad\text{(ROTF-18)}
```

with $`a`$ each section's lift slope. Without the blades' answer $`\kappa`$ the time constant is
$`(8/3\pi)/(4\lambda_0\Omega)`$; with it the air settles in little more than half that time.

## Validity range

- **Advance ratio up to 0.3,** flagged `advance_ratio_above_limit` above it.
- **Advancing-tip Mach number up to 0.3,** flagged `tip_mach_above_limit`.
- **Outside the vortex-ring band,** as in the axial model; flagged `vortex_ring_state`.
- **Reynolds numbers within the polar's rows;** an annulus counts once in
  `reynolds_out_of_range` if any of its azimuths is outside.
- **Small flapping that settles** within the four passes; otherwise `flapping_unconverged`.
- **The edgewise speed is finite and not negative;** otherwise it is an error. The hub's
  direction of motion defines $`x`$.
- **Dynamic inflow:** $`\mu \ge 0`$ and flow down through the disk. `solve_with_inflow` holds the
  wake's flow otherwise and returns `held`, (ROTF-17).

`ObliqueValidity::is_valid` is true only when nothing is flagged.

## Parameters

| Symbol | Meaning | Unit | Typical value | Source |
|---|---|---|---|---|
| Blade, polar | As in the [propeller model](propeller.md) | | | |
| $`\gamma`$ | Lock number of the equivalent hinge | — | 1 to 10 | Blade mass and stiffness, or identification |
| $`\nu`$ | Rotating flap frequency over rotor speed | — | 1 (articulated) to 1.5 (stiff) | Blade stiffness, or identification |
| $`K`$ | Azimuth stations | — | 24 | Model choice |
| $`s(r)`$ | Spread of the uniform inflow along the blade | — | 0.6 to 1.2 | The quasi-steady solve in hover |
| — | Least flow down through the disk over $`v_h`$ | — | 0.1 | Model choice |

## Implementation notes

- **Fixed work.** Each annulus costs at most 63 residual evaluations of 24 blade elements. A rigid
  rotor takes one inflow solve; a flapping rotor takes four passes, each an inflow solve and six
  Newton steps of four flap-moment evaluations, then one more inflow solve.
- **No allocation.** Every quantity lives in fixed-size arrays; a test counts allocations over
  40 flapping solves.
- **A given induced flow needs no root search.** `Propeller::solve_with_inflow` is one pass over
  the blade elements of a rigid rotor, against the quasi-steady solve's 63, and returns the loads
  with the inflow's rate, in about 65 µs against 4.2 ms where it was measured. `InducedFlow` is a
  vector space, so any of the engine's integrators steps it.
- **The axial path is the axial solve.** With no edgewise speed the solver calls
  `Propeller::solve` and copies its loads, so a hovering rotor gives the same bits through
  either entry point.
- **The dynamic inflow is a pure function** of the states and the loading,
  `inflow_rate(&InflowStates, &InflowLoading)`, with time in radians of rotor rotation. The
  inverse of $`\mathbf L`$ is applied in closed form; its 1–3 block has determinant
  $`2\cos\chi/(1+\cos\chi) + (15\pi/64)^2\tan^2(\chi/2) > 0`$ for every skew.

## Validation

### Against an independent reference

A test writes (ROTF-1) to (ROTF-5) out again, separately from the engine, with a linear polar
whose lift slope and drag change with Reynolds number, and finds each annulus's induced velocity
by a scan in 1 cm/s steps and 200 halvings. On the 10-inch geometry with both of Prandtl's
losses, in hover, climb and slow descent with edgewise speeds from 3 to 12 m/s, the engine's
thrust, torque, H-force and side force agree with the reference within $`10^{-9}`$ relative.
With flapping blades, two hinges, the reference takes the engine's flap angles, reproduces the
loads at them to the same tolerance, and checks that they satisfy (ROTF-10) with its own
aerodynamic moments, to $`10^{-7}`$ of the coning angle.

### Closed forms

- **Zero edgewise speed:** thrust, torque and power are the axial solve's to the bit, rigid and
  flapping, in climb, hover and descent, for both spins; the coning there matches the edgewise
  path's as the edgewise speed goes to zero.
- **A flat blade:** an untwisted blade of a symmetric airfoil with no losses lifts nothing at zero
  axial speed, so its loads are its drag alone,
  $`H = B\,\tfrac12\rho C_d \Omega V_x \sum c\, r\,\Delta r`$ and
  $`Q = B\,\tfrac12\rho C_d\sum c\, r\left(\Omega^2 r^2 + V_x^2/2\right)\Delta r`$, with no side
  force. The engine gives both within $`10^{-12}`$.
- **Hub moments** are (ROTF-11) with the inertia of (ROTF-9); an articulated blade passes none.
- **The other spin** mirrors the side force, the roll moment and the lateral flap, bit for bit.
- **Dynamic inflow:** the rate vanishes at Glauert's inflow with the skewed wake's gradient, for
  advance ratios from 0 to 0.3, and in hover at $`\lambda_{1s} = C_s/\lambda_0`$; it matches
  (ROTF-12) with $`\mathbf L`$ of (ROTF-13) built out and inverted as a full matrix, within
  $`10^{-12}`$; and perturbed states relax toward the steady state.
- **Loads in a given induced flow:** in the hover the profile was made at, thrust and torque are
  the axial solve's within $`10^{-12}`$ and the rate is zero, rigid and flapping; elsewhere the rate
  is `inflow_rate`'s for the thrust and hub moments returned with it.

### Rotor drag against airspeed

`mjk validate rotor-drag` turns the propeller study's APC Slow Flyer 10×4.7, from the UIUC
geometry and the E63 polars, at 5000 rpm in sea-level air with no axial speed, and moves it
edgewise from rest to 5 m/s. No flap data are published for it, so its blades are rigid and the
drag comes from the blade elements alone. The criterion, fixed before the comparison: the
H-force departs from its least-squares line through the origin by at most 5 % of its value at
5 m/s, and the rest point is the axial solve's to the bit. The last column is the drag per unit
rotor speed and airspeed, the coefficient of the linear rotor-drag model.

{{#include ../validation/rotor-drag.md}}

The drag is close to linear, as Mahony, Kumar and Corke (2012) describe, and slightly concave:
the drag per unit speed falls by about 11 % from 0.5 to 5 m/s as the thrust, and with it the
inflow, rises with edgewise speed. There are no measurements of this rotor in edgewise flow;
the [multirotor report](../validation/multirotor-report.md#rotor-drag) sets the model beside NASA's
measurements of another 10-inch rotor.

*Generated by `mjk validate rotor-drag`. A test fails if this table no longer matches the code,
and CI requires the WebAssembly build to print the same bytes.*

### Dynamic inflow against the quasi-steady solve and the theory

`mjk validate dynamic-inflow` steps the induced flow of two rotors, the example quadrotor's and the
Holybro X500 V2's, with the fourth-order Runge–Kutta method at the physics rate of 1000 Hz, in
sea-level air. Two criteria were fixed before the study was run:

- **In hover, from 70 to 130 % of the hover speed,** the settled thrust and torque are within 1 %
  of the quasi-steady solve's. This limit, and the choice to judge hover alone, came after a trial of
  the model, which showed that no fixed spread of the inflow holds 1 % in climb and forward flight.
- **The time constant** after a 1 % step in rotor speed is within 5 % of (ROTF-18).

{{#include ../validation/dynamic-inflow.md}}

At its hover speed each rotor agrees by construction; the agreement at the other speeds does
not come from the calibration. The H-force differs most, as it depends on the inflow's gradient
across the disk, which only the dynamic model has. In the braking case the first rotor's air
reverses: the wake is held and the flow settles.

*Generated by `mjk validate dynamic-inflow`. A test fails if this page no longer matches the code,
and CI requires the WebAssembly build to print the same bytes.*

## Limitations

- **Uniform inflow in azimuth** in the quasi-steady solve: the skewed wake's fore-and-aft
  gradient, which raises the lateral flap, is only in the dynamic inflow model.
- **No reversed-flow or unsteady aerodynamics,** no dynamic stall, no radial flow.
- **The equivalent hinge is a model of a flexible blade,** with no hinge offset and no lag or
  torsion; its two numbers must come from the blade or from identification.
- **The dynamic inflow is optional in the [vehicle loop](vehicle.md#induced-flow):** an airframe or a
  scenario must choose it. Without it the inflow follows the loads at once.
- **The dynamic inflow has one spread along the blade,** the hover's, and three states: it does not
  resolve how the spread changes in climb and forward flight, nor the vortex-ring state.
- **Rotor axes.** Forces are in rotor axes;
  the [body aerodynamics](body-aero.md) ([#24](https://github.com/MatthewK84/MJKPhysics/issues/24))
  place them on the body.
- **No measured edgewise data for a rotor modeled here.** Beside NASA's measurements of another
  10-inch rotor, the drag grows too slowly with rotor speed
  ([multirotor report](../validation/multirotor-report.md#known-gaps)).

## References

- H. Glauert, "A general theory of the autogyro," Aeronautical Research Committee, R&M 1111,
  1926.
- J. G. Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge University Press,
  2006. Momentum theory in forward flight (Ch. 2), blade flapping and the Lock number (Ch. 4),
  inflow models (Ch. 10).
- R. Mahony, V. Kumar, P. Corke, "Multirotor aerial vehicles: modeling, estimation, and control
  of quadrotor," *IEEE Robotics & Automation Magazine*, vol. 19, no. 3, pp. 20–32, 2012.
- D. M. Pitt, D. A. Peters, "Theoretical prediction of dynamic-inflow derivatives," *Vertica*,
  vol. 5, no. 1, pp. 21–34, 1981.
- D. A. Peters, N. HaQuang, "Dynamic inflow for practical applications," *Journal of the
  American Helicopter Society*, vol. 33, no. 4, pp. 64–68, 1988.
- R. T. N. Chen, "A survey of nonuniform inflow models for rotorcraft flight dynamics and
  control applications," NASA TM-102219, 1989.
