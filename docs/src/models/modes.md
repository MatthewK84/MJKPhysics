# Linear models and natural motions

- **Issue:** [#48](https://github.com/MatthewK84/MJKPhysics/issues/48)
- **Code:** `mjk_math::eigenvalues`,
  `mjk_sim::analysis::{linearize, LinearModel, modes, Modes, locus_points}`, `mjk modes`
- **Equation prefix:** `LIN`

## Summary

How a [fixed-wing aircraft](fixed-wing-plant.md) answers small disturbances of a
[steady flight](trim.md): its linear model, split into motion within the plane of symmetry and out of
it, and the eigenvalues of each, named as the classical motions of an airplane with their frequency,
damping and time to half or double amplitude.

## Assumptions

1. **Small disturbances.** The error of a linear model grows as the square of the disturbance.
2. **The surfaces follow their commands at once.** Servos are left out, as in the literature; the
   propeller's speed is a state where the plant has it as one.
3. **Height and heading do not matter.** The air's density is fixed and gravity points down
   everywhere, so neither changes the other rates.

## Equations

With the state $`\mathbf x = (u, v, w, p, q, r, \phi, \theta, \Omega)`$, the controls
$`\mathbf u = (\delta_e, \delta_a, \delta_r, \delta_t)`$ and the rates $`\mathbf f`$ of (TRIM-1), about a
trim marked $`*`$:

```math
\delta\dot{\mathbf x} = \mathbf A\,\delta\mathbf x + \mathbf B\,\delta\mathbf u,
\qquad \mathbf A = \left.\frac{\partial\mathbf f}{\partial\mathbf x}\right|_*,
\quad \mathbf B = \left.\frac{\partial\mathbf f}{\partial\mathbf u}\right|_*
\qquad\text{(LIN-1)}
```

by the central differences of (TRIM-6). The two parts are the blocks of $`\mathbf A`$ and $`\mathbf B`$
that belong to

```math
\mathbf x_{\text{lon}} = (u, w, q, \theta, \Omega),\ \mathbf u_{\text{lon}} = (\delta_e, \delta_t);
\qquad
\mathbf x_{\text{lat}} = (v, p, r, \phi),\ \mathbf u_{\text{lat}} = (\delta_a, \delta_r)
\qquad\text{(LIN-2)}
```

What that leaves out is judged by the largest entry between the parts beside the largest within one:

```math
\kappa = \frac{\max\left|\mathbf A_{\text{between}}\right|}{\max\left|\mathbf A_{\text{within}}\right|}
\qquad\text{(LIN-3)}
```

An eigenvalue $`\lambda`$ of a part is a motion that goes as $`e^{\lambda t}`$. Its natural frequency and
damping ratio are

```math
\omega_n = |\lambda|, \qquad \zeta = -\frac{\operatorname{Re}\lambda}{|\lambda|}
\qquad\text{(LIN-4)}
```

and its amplitude halves, or, where this is negative, doubles in

```math
t_{1/2} = -\frac{\ln 2}{\operatorname{Re}\lambda}
\qquad\text{(LIN-5)}
```

The motions are named by their order in $`|\lambda|`$:

```math
\begin{aligned}
\text{lon:}\quad & \text{pairs: short period} > \text{phugoid}; && \text{the quickest real one: propeller} \\
\text{lat:}\quad & \text{the pair: Dutch roll}; && \text{real ones: roll} > \text{spiral}
\end{aligned}
\qquad\text{(LIN-6)}
```

A single longitudinal pair is the phugoid if nothing is slower, else the short period. Where the
pattern does not hold, such as a roll and spiral joined into one oscillation, the motions left over
are called *other* rather than given a name that does not fit.

### Eigenvalues

A matrix is scaled by powers of two until its rows and columns are alike in size, reduced to
Hessenberg form by reflections, and reduced to blocks of one or two rows by Francis's double-shift QR
steps. The steps stay in real numbers, so pairs are conjugate exactly. Each eigenvalue may take 30
steps; every tenth one without success uses unusual shifts, which leaves the cycles that plain shifts
can fall into. Past the bound, the result is `EngineError::Convergence`.

## Validity range

- **Straight flight**, for the two parts. In a turn $`\kappa`$ grows; use the whole model there.
- **Below the stall**, where the lift is smooth on the scale of the disturbance.

## Parameters

There are none but the step of [ADR 0008](../adr/0008-derivatives.md).

## Implementation notes

- **On the command line,** `mjk modes <airframe.toml> <m/s>` prints the table for level flight in
  sea-level air, and with a second airspeed the points of a root locus as CSV: airspeed, motion, and
  the real and imaginary parts of its eigenvalue, at 21 airspeeds.
- **The eigenvalue solver is for small matrices** set up before or after a run. It allocates, so it is
  never called inside a physics step.

## Validation

- **Eigenvalues against LAPACK.** `tools/eigen_reference.py` stores the eigenvalues NumPy's LAPACK
  finds for 13 matrices: Grcar's, Frank's, Rosser's, a companion, cyclic shifts, random ones up to
  25 × 25 and a badly scaled one. All agree to $`10^{-13}`$ of the largest, but for Frank's, whose
  small eigenvalues magnify rounding by up to 2800; there both are off by the same $`10^{-11}`$ from the
  reciprocal pairs its eigenvalues must form.
- **The linear model against the aircraft.** Both aircraft, straight and in a turn, are disturbed in
  every velocity, rate and the throttle, and flown for half a second. The linear model's error falls
  as the square of the disturbance.
- **Derivatives in closed form:** the elevator's pitching acceleration is
  $`\bar q S c\,C_{m\delta_e}/J_y`$.

The Skywalker X8. The spiral dies out slowly, as it does for the source's own model:

Level flight at 18 m/s in sea-level air: angle of attack 7.47°, sideslip 0.89°, roll −0.67°, elevator −1.81°, aileron −2.35°, rudder 0.00°, throttle 0.547.

| Mode | Eigenvalue (1/s) | Natural frequency (rad/s) | Damping ratio | Period (s) | To half or double (s) |
|---|---:|---:|---:|---:|---:|
| propeller | −48.152 | 48.152 | 1.000 | — | 0.01 to half |
| short period | −6.312 ± 7.772i | 10.012 | 0.630 | 0.81 | 0.11 to half |
| phugoid | −0.283 ± 0.708i | 0.763 | 0.371 | 8.87 | 2.45 to half |
| roll | −17.773 | 17.773 | 1.000 | — | 0.04 to half |
| Dutch roll | −1.291 ± 4.726i | 4.899 | 0.263 | 1.33 | 0.54 to half |
| spiral | −0.199 | 0.199 | 1.000 | — | 3.49 to half |

The Aerosonde. Its spiral grows slowly, which a pilot or autopilot corrects without noticing:

Level flight at 25 m/s in sea-level air: angle of attack 3.03°, sideslip 0.00°, roll −0.03°, elevator −7.62°, aileron 0.34°, rudder −0.05°, throttle 0.774.

| Mode | Eigenvalue (1/s) | Natural frequency (rad/s) | Damping ratio | Period (s) | To half or double (s) |
|---|---:|---:|---:|---:|---:|
| short period | −4.728 ± 9.704i | 10.795 | 0.438 | 0.65 | 0.15 to half |
| phugoid | −0.138 ± 0.481i | 0.500 | 0.276 | 13.07 | 5.02 to half |
| roll | −21.662 | 21.662 | 1.000 | — | 0.03 to half |
| Dutch roll | −1.111 ± 4.581i | 4.714 | 0.236 | 1.37 | 0.62 to half |
| spiral | 0.090 | 0.090 | −1.000 | — | 7.68 to double |

The comparison with each source's published linear models is in issues
[#50](https://github.com/MatthewK84/MJKPhysics/issues/50) and
[#51](https://github.com/MatthewK84/MJKPhysics/issues/51).

## Limitations

- **No servos** in the linear model. The X8's elevons add a motion near their own natural frequency.
- **No eigenvectors,** so a motion is known by its place among the others, not by its shape.

## References

- G. H. Golub, C. F. Van Loan, *Matrix Computations*, 4th ed., Johns Hopkins University Press, 2013,
  ch. 7.
- J. G. F. Francis, "The QR transformation," parts 1 and 2, *The Computer Journal*, vol. 4, 1961–1962.
- R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University
  Press, 2012, ch. 5.
