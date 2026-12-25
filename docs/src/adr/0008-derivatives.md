# ADR 0008: Central differences for trim and linearization

- **Status:** Accepted
- **Date:** 2026-12-25
- **Issues:** [#47](https://github.com/MatthewK84/MJKPhysics/issues/47),
  [#48](https://github.com/MatthewK84/MJKPhysics/issues/48)

## Context

Finding a steady flight and linearizing about it both need the derivatives of the whole aircraft's
rates by its state and controls. There are three usual ways to get them from code:

- **Central differences** evaluate the function a step to either side. Truncation falls with the
  square of the step and rounding grows as the step shrinks, so the result has about ten correct
  digits at best.
- **The complex step** evaluates the function once at a point with a tiny imaginary part. Nothing is
  subtracted, so it is as accurate as the function (Martins, Sturdza and Alonso, 2003).
- **Dual numbers** carry a derivative beside every value, and are exact to rounding.

The last two need every operation on the way to accept another number type. The engine's vectors,
matrices and rotations hold `f64` ([ADR 0001](0001-hand-written-math.md)), and the plant's rates pass
through the rigid body, the aerodynamics, the propulsion and every rotor tier, with their own
iterations. Its functions come from `libm`, which has no complex or dual versions. The complex step also needs
functions that are analytic: the model has absolute values, limits and `atan2`, each of which needs a
special version.

Trim needs derivatives only to choose its next step. Its answer is judged by the rates that are left,
so an error in a derivative costs iterations, not accuracy. Linear models are compared with published
values of three or four digits.

## Decision

Derivatives of the plant are central differences, by one function, `mjk_sim::analysis::jacobian`.

The step is $`10^{-5}`$ of each unknown's scale: 1 rad, 1 m/s and 1 rad/s, a full throttle, and
1000 rad/s for a propeller. The largest error among the derivatives of the accelerations by the
velocity and body rates, at 22 m/s, against values extrapolated from three larger steps:

| Step | Aerosonde, $`\alpha`$ = 0.08 | Aerosonde, stalling at 0.47 | X8, $`\alpha`$ = 0.08 | X8, stalling at 0.26 |
|---|---:|---:|---:|---:|
| $`10^{-2}`$ | $`1.4\times10^{-7}`$ | $`4.2\times10^{-5}`$ | $`1.5\times10^{-7}`$ | $`2.1\times10^{-7}`$ |
| $`10^{-3}`$ | $`1.4\times10^{-9}`$ | $`4.2\times10^{-7}`$ | $`1.5\times10^{-9}`$ | $`2.1\times10^{-9}`$ |
| $`10^{-4}`$ | $`1.3\times10^{-11}`$ | $`4.2\times10^{-9}`$ | $`1.6\times10^{-11}`$ | $`8.9\times10^{-11}`$ |
| $`10^{-5}`$ | $`1.7\times10^{-10}`$ | $`1.5\times10^{-9}`$ | $`2.1\times10^{-10}`$ | $`7.3\times10^{-10}`$ |
| $`10^{-6}`$ | $`6.0\times10^{-10}`$ | $`9.6\times10^{-9}`$ | $`1.7\times10^{-9}`$ | $`8.0\times10^{-9}`$ |
| $`10^{-8}`$ | $`2.3\times10^{-7}`$ | $`1.5\times10^{-6}`$ | $`2.2\times10^{-7}`$ | $`1.1\times10^{-6}`$ |
| $`10^{-10}`$ | $`1.2\times10^{-5}`$ | $`1.3\times10^{-4}`$ | $`1.1\times10^{-5}`$ | $`5.0\times10^{-5}`$ |

A step of $`10^{-4}`$ is better in smooth flight and worse where the wing stalls. An angle's step of
$`10^{-4}`$ rad also moves the flow by 22 times as much as the velocity's step in this study, so the
smaller one is the safer choice for both.

## Consequences

- One function serves every model the plant has, now and later, with no change to them.
- Derivatives have eight or more correct digits. A use that needs more, such as an optimizer that
  trusts tiny differences, needs a new decision.
- A derivative across a corner, such as a surface at its stop or a servo's deadband, is the mean of
  its two sides. Trim keeps its unknowns within their limits, and a linear model says where it was
  taken.
- The study runs as a test, so a model that makes the step a bad one is noticed.

## Alternatives considered

- **Complex step.** Five or six more correct digits than anything here needs, for a complex version of
  every vector type and function on the way, and special cases wherever the model has a corner.
- **Dual numbers.** Exact, but every struct from the vectors up would become generic over its number,
  which slows compiling, complicates the public interface, and touches the code that the determinism
  checks pin bit by bit.
- **Hand-written derivatives** for the fixed-wing equations. Exact and fast, but a second copy of
  every model to keep correct, and none for the rotor tiers.
- **Forward differences.** Half the evaluations, with errors of $`10^{-8}`$ at the best step.
