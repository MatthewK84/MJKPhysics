# Trajectories

- **Issue:** [#28](https://github.com/MatthewK84/MJKPhysics/issues/28)
- **Code:** `mjk_control::multirotor::trajectory` (the segments, the solver and the mission
  primitives), `mjk_control::multirotor::Mode::Follow` (the mode that flies one),
  `mjk_math::Cholesky` (the solver's factorization)
- **Equation prefix:** `TRAJ`

## Summary

A mission is a list of primitives: take off, fly to a waypoint, hold, orbit, land. Before the
flight, each mission becomes a trajectory in the flat outputs: north, east, down and heading,
with their derivatives up to snap. The [geometric controller](flight-control.md#geometric-controller)
then tracks it and feeds those derivatives forward.

The trajectory is a chain of seventh-degree polynomial segments. The vehicle comes to rest
wherever the mission stops. Between two stops it passes through its waypoints without slowing,
on the curve that minimizes the integral of squared snap (Mellinger and Kumar). That curve has a
closed form: one symmetric positive definite linear system per run between stops, solved by
Cholesky factorization (Richter, Bry and Roy).

| Primitive | What it adds |
|---|---|
| Takeoff to an altitude | A stop straight above or below the vehicle at that height above the ground |
| Waypoint | A point flown through, or stopped at, with a new heading or the same one |
| Hold for a time | A stop where the vehicle is, and a rest there for that long |
| Orbit a center | A stop at the nearest point of the circle, then a point every 30° or less, flown through at the center's height, keeping the heading |
| Land | A stop straight below the vehicle on the ground |

The mission always starts at rest and ends at rest. Sampling the trajectory evaluates one segment
and allocates nothing. Before the start it gives the start at rest, after the end the end at rest,
and at a NaN time NaN everywhere.

## Assumptions

1. **Each axis is planned alone.** North, east, down and heading are four independent
   minimum-snap problems that share their segment durations. The heading is planned as a number,
   unwrapped so that each turn takes the short way.
2. **Segment durations come from a rule, not optimization,** Eq. (TRAJ-10). The planner does not
   check the trajectory against the vehicle's thrust or tilt limits. From rest to rest the peak
   speed is the cruise speed; through points it stays near the cruise speed but is not bounded by
   it (up to 1.2 times on the tested orbit's final segments).
3. **Stops are at rest to jerk.** Velocity, acceleration and jerk are zero where the vehicle stops.
   Snap is not, and it may jump there.
4. **The ground is a plane.** Takeoff and land measure height from `z = 0`, or from the slope that the
   [scenario's ground](../scenarios.md#ground) has. Nothing stops a waypoint below it: the ground does that when
   the vehicle gets there ([Contact](contact.md)).
5. **Every run is solved dense.** A mission becomes at most 256 points, and an orbit flies at most
   10 turns, so each system has fewer than 800 unknowns.

## Equations

### One segment

A segment of duration $`T`$ is a seventh-degree polynomial in normalized time $`\tau = t/T`$:

```math
p(t) = \sum_{j=0}^{7} c_j\,\tau^{j},\qquad \tau = \frac{t}{T} \in [0, 1]
\qquad\text{(TRAJ-1)}
```

In normalized time its coefficients stay the size of the distances flown, whatever $`T`$ is. The
eight endpoint derivatives fix it: position, velocity, acceleration and jerk at each end, written
$`p^{(k)} = d^k p/dt^k`$ at the start (subscript 0) and the end (subscript 1). Taken in
$`\tau`$, the $`k`$-th derivative is $`T^k`$ times the derivative in seconds, and the
coefficients are a fixed matrix times those derivatives:

```math
\mathbf c = H\,\mathbf e,\qquad
\mathbf e = \left(p_0^{(0)},\ T p_0^{(1)},\ T^2 p_0^{(2)},\ T^3 p_0^{(3)},\
p_1^{(0)},\ T p_1^{(1)},\ T^2 p_1^{(2)},\ T^3 p_1^{(3)}\right)
\qquad\text{(TRAJ-2)}
```

$`H`$ is the inverse of the map from coefficients to endpoint derivatives. Its entries are exact
rationals: integers, halves, thirds and sixths. The derivatives at any time are

```math
\frac{d^k p}{dt^k} = T^{-k}\sum_{j=k}^{7} \frac{j!}{(j-k)!}\,c_j\,\tau^{\,j-k},\qquad k = 0,\dots,4
\qquad\text{(TRAJ-3)}
```

evaluated by Horner's rule. The snap cost of a segment is a quadratic form in its endpoint
derivatives:

```math
J = \int_0^T \left(\frac{d^4 p}{dt^4}\right)^2 dt = T^{-7}\,\mathbf e^{\mathsf T} R\,\mathbf e,\qquad
R = H^{\mathsf T} Q\,H
\qquad\text{(TRAJ-4)}
```

where $`Q_{ij} = \frac{i!}{(i-4)!}\,\frac{j!}{(j-4)!}\,\frac{1}{i+j-7}`$ for
$`i, j \ge 4`$ and zero otherwise is the snap cost of the coefficients. $`R`$ has integer entries,
from 4 to 100 800. From rest to rest over a distance $`L`$ the segment is the septic smoothstep,
whose cost is $`100\,800\,L^2/T^7`$ and whose speed peaks halfway:

```math
p(\tau) = L\left(35\tau^4 - 84\tau^5 + 70\tau^6 - 20\tau^7\right),\qquad
\dot p_{\max} = \frac{35}{16}\,\frac{L}{T}
\qquad\text{(TRAJ-5)}
```

### A run between stops

A run of $`n`$ segments with durations $`T_1,\dots,T_n`$ joins $`n + 1`$ knots. Its two ends
have every derivative fixed. At each knot between them the position is fixed and the velocity,
acceleration and jerk are free, shared by the two segments that meet there. Gather the fixed
derivatives in $`\mathbf d_F`$ and the free ones, three per inner knot, in $`\mathbf d_P`$. The
run's cost is the sum of its segments':

```math
J = \sum_{i=1}^{n} T_i^{-7}\,\mathbf e_i^{\mathsf T} R\,\mathbf e_i
= \begin{pmatrix}\mathbf d_F\\ \mathbf d_P\end{pmatrix}^{\mathsf T}
\begin{pmatrix}M_{FF} & M_{FP}\\ M_{PF} & M_{PP}\end{pmatrix}
\begin{pmatrix}\mathbf d_F\\ \mathbf d_P\end{pmatrix}
\qquad\text{(TRAJ-6)}
```

Each $`\mathbf e_i`$ is the segment's endpoint derivatives scaled by powers of $`T_i`$, as in
Eq. (TRAJ-2), so each segment adds a scaled copy of $`R`$ to the rows and columns of its knots.
Setting the gradient in $`\mathbf d_P`$ to zero gives the free derivatives:

```math
M_{PP}\,\mathbf d_P^{\star} = -M_{PF}\,\mathbf d_F
\qquad\text{(TRAJ-7)}
```

$`M_{PP}`$ is symmetric positive definite for positive durations, so Cholesky factorization
solves it. It has $`3(n-1)`$ unknowns.

Before solving, time is measured in units of the run's mean duration
$`\bar T = \frac1n\sum_i T_i`$. Each duration becomes $`T_i/\bar T`$, and each $`k`$-th
derivative is multiplied by $`\bar T^{k}`$ going in and by $`\bar T^{-k}`$ coming out:

```math
\tilde T_i = \frac{T_i}{\bar T},\qquad
\tilde d^{(k)} = \bar T^{\,k}\, d^{(k)}
\qquad\text{(TRAJ-8)}
```

The answer does not depend on the unit. The unit enters the system as a diagonal scaling, and
Cholesky's accuracy is insensitive to diagonal scaling. Measuring time in the mean duration
keeps the entries near 1, so that durations far from a second neither overflow nor underflow
$`T^{-7}`$. At the optimum, snap is continuous at every inner knot, since otherwise moving that
knot's jerk would lower the cost.

### Missions

The primitives become knots, in order, from the start. The start is a stop. Takeoff, hold, land,
an orbit's entry and a waypoint marked `stop` add stops. A hold adds its duration as a rest at its stop, and the
last knot is always a stop. Each run between consecutive stops is solved by Eq. (TRAJ-7), one
axis at a time. A knot keeps the previous heading unless its primitive asks for one, which is
moved by whole turns to within half a turn of the previous heading:

```math
\psi_k = \psi_{k-1} + \delta - 2\pi\operatorname{round}\!\left(\frac{\delta}{2\pi}\right),\qquad
\delta = \psi_k^{\text{asked}} - \psi_{k-1}
\qquad\text{(TRAJ-9)}
```

Each segment lasts long enough to fly its distance $`L`$ at the cruise speed $`v`$ and turn its
heading by $`\Delta\psi`$ at $`\dot\psi_{\max} = \pi/4`$ rad/s, and at least
$`T_{\min} = 0.5`$ s. With $`s`$ of its two ends stops, it is stretched by $`35/16`$ when both
are, so its peak speed is the cruise speed by Eq. (TRAJ-5), and by half as much when one is:

```math
T = \max\left(T_{\min},\ \left(1 + \frac{19}{16}\,\frac{s}{2}\right)
\max\left(\frac{L}{v},\ \frac{\lvert\Delta\psi\rvert}{\dot\psi_{\max}}\right)\right)
\qquad\text{(TRAJ-10)}
```

An orbit of $`N_t`$ turns, radius $`r`$, about a center $`\mathbf c`$ enters its circle at the
point nearest the vehicle, at angle $`\theta_0`$ seen from the center, and stops there. It then
passes the points $`k = 1, \dots, K`$, an equal step apart: the fewest steps of at most
$`\pi/6`$.

```math
\mathbf p_k = \mathbf c + r\,(\cos\theta_k,\ \sin\theta_k,\ 0),\qquad
\theta_k = \theta_0 + \frac{2\pi N_t}{K}\,k,\qquad
K = \left\lceil 12\,\lvert N_t\rvert \right\rceil
\qquad\text{(TRAJ-11)}
```

Positive turns go clockwise seen from above, from north toward east. A vehicle at the center
enters at the north. The stop at the entry keeps the approach from cutting across the circle, and
lets a vehicle already on the circle start from rest: it pauses there for the shortest segment,
where a segment to a point it is already at would have to leave at the orbit's speed.

## Validity range

- **Durations:** each segment lasts at least 0.5 s. The solver accepts any positive, finite
  durations; scaled by $`10^{\pm3}`$, a run keeps its shape (tested).
- **Size:** at most 256 points per mission and 10 turns per orbit. A larger mission is refused,
  not truncated.
- **Feasibility is not checked.** A cruise speed beyond the vehicle's reach gives a trajectory it
  cannot track; the geometric controller then caps its tilt and falls behind.
- **Orbits are polygons made smooth.** On a 10 m circle the path stays within $`2\times10^{-7}`$
  m of the circle away from its ends. Within about a quarter turn of a stop, where it starts from
  or comes to rest, it strays by up to 0.18 m.

## Parameters

| Symbol | Meaning | Unit | Value | Source |
|---|---|---|---|---|
| $`v`$ | Cruise speed | m/s | from the scenario | mission |
| $`T_{\min}`$ | Shortest segment | s | 0.5 | `MIN_SEGMENT_S` |
| $`\dot\psi_{\max}`$ | Heading rate segments allow for | rad/s | $`\pi/4`$ | `YAW_RATE_RAD_S` |
| $`35/16`$ | Peak over mean speed, rest to rest | – | 2.1875 | `STOP_FACTOR`, Eq. (TRAJ-5) |
| $`\Delta\theta`$ | Largest orbit step | rad | $`\pi/6`$ | `ORBIT_STEP_RAD` |
| – | Most points per mission | – | 256 | `MAX_POINTS` |
| – | Most turns per orbit | – | 10 | `MAX_TURNS` |

## Implementation notes

- **Exact matrices.** $`H`$ and $`R`$ are tabled as exact values (`HERMITE`, `SNAP_COST`),
  computed with rational arithmetic. Tests rebuild both from their definitions.
- **Assembly.** Each segment adds its scaled $`R`$, Eq. (TRAJ-6), to the free–free block and its
  free–fixed products to the gradient. Fixed rows are skipped.
- **Cholesky** (`mjk_math::Cholesky`) reads only the lower triangle and refuses a pivot that is
  not positive, or NaN, naming the column. For positive durations that cannot happen, so the
  error is reported as a bug.
- **Loops are bounded.** Orbit points come from a `for` loop over at most 130 steps, and each
  primitive is checked against the 256-point cap as it is added.
- **Sampling.** `Trajectory::sample` finds the piece by binary search over start times and
  evaluates four polynomials. It allocates nothing (`trajectory_allocations`).
- **Follow mode.** `Mode::Follow { trajectory, start_s }` gives
  `Setpoint::Track(trajectory.sample(t − start_s))`. The geometric controller and the cascade fly
  it like any track setpoint; the cascade uses the position, velocity and acceleration.

## Validation

The tests in `crates/mjk-control/tests/minimum_snap.rs` and `trajectory.rs` check:

- **The matrices.** $`H`$ inverts the endpoint map to $`10^{-12}`$, and $`R = H^{\mathsf T}QH`$
  matches the table to $`10^{-12}`$, relative. $`R`$ is symmetric to the bit.
- **The closed form.** From rest to rest, the coefficients are $`L(35, -84, 70, -20)`$ to the bit,
  the peak speed is $`35L/16T`$ and the cost $`100\,800\,L^2/T^7`$, Eq. (TRAJ-5).
- **A segment** meets its endpoint derivatives to $`10^{-12}`$, and each derivative matches the
  central difference of the one below it to $`10^{-6}`$.
- **A run through four points** with uneven durations, moving at both ends, meets its ends and
  points. It is continuous through snap at every inner knot to $`10^{-9}`$, relative. Moving any
  free derivative by $`\pm10^{-3}`$ raises the cost, so the solution is the minimum. Scaling every
  duration by $`10^{\pm3}`$ keeps its shape to $`10^{-10}`$.
- **Missions.** Takeoff climbs straight up and peaks at the cruise speed to $`10^{-9}`$ m/s. A
  landing ends on the ground. A hold rests in place for its duration. A waypoint flown through is
  passed at speed. A turn in place takes the short way, timed by the heading rate. A segment that
  goes nowhere lasts 0.5 s.
- **Continuity.** Across a mission with every kind of primitive, velocity, acceleration and jerk
  match the central differences of position, velocity and acceleration to $`10^{-4}`$ at 4000
  times.
- **Orbits.** One turn flies 12 segments on its circle, at its height and heading to
  $`10^{-9}`$, and stays within 0.2 m of the circle. A 10-turn orbit stays within $`10^{-6}`$ m
  over its middle 60%. Positive turns go clockwise, negative turns counterclockwise. From a point
  already on the circle it rests for 0.5 s, then flies with no more than 1.2 m/s² of
  acceleration.
- **Refusals.** Every unusable start, cruise speed and primitive is refused with its step and
  reason. The edges (a zero hold, a 1 mm orbit of ±10 turns) are accepted, and a mission over 256
  points is refused.
- **NaN.** A NaN point passes through to the segments; a NaN time samples NaN.

### Limitations

- **No time optimization.** Durations come from Eq. (TRAJ-10). Optimizing them for the least snap
  plus time (Richter, Bry and Roy) is not done.
- **No feasibility check** against thrust, tilt or rotor limits.
- **Snap jumps at stops,** which the geometric controller's feedforward sees as a step in angular
  acceleration.
- **Dense solve.** Each run's system is dense, so the size caps above apply; the system is banded
  and could be solved in linear time if larger missions are needed.

## References

- D. Mellinger, V. Kumar, "Minimum snap trajectory generation and control for quadrotors,"
  *Proc. IEEE International Conference on Robotics and Automation*, pp. 2520–2525, 2011.
- C. Richter, A. Bry, N. Roy, "Polynomial trajectory planning for aggressive quadrotor flight in
  dense indoor environments," *Robotics Research: The 16th International Symposium ISRR*,
  Springer Tracts in Advanced Robotics, vol. 114, pp. 649–666, 2016.
- G. H. Golub, C. F. Van Loan, *Matrix Computations*, 4th ed., Johns Hopkins University Press,
  2013, §4.2 (Cholesky factorization).
