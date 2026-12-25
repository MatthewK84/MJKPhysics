# MJKPhysics

MJKPhysics is a six-degree-of-freedom flight dynamics engine for small unmanned aircraft, written
in Rust and rendered in the browser. This book is its engineering record. For every physical model
it gives the equations, the assumptions behind them, the range where they hold, the sources of
every parameter, and how the implementation was checked.

> **Status: pre-alpha.** Milestone M0, the foundations, is complete: the workspace and its
> layering, CI with the [engineering standards](engineering-standards.md) enforced, this book, and
> the error and configuration model. Milestone M1, the math and rigid-body core, is complete:
> [frame-typed math](math-types.md), the [SO(3) maps](so3.md),
> [rigid-body dynamics](models/rigid-body.md), the [integrators](models/integrators.md)
> including the Lie-group method, the [world loop](architecture.md#one-simulation-step),
> [determinism and replay](determinism.md), [gravity and the standard
> atmosphere](models/atmosphere.md), the [analytic validation
> suite](validation/README.md#analytic-checks) and the [command-line tool](cli.md). Milestone M2,
> the multirotor, is under way: the [airframe format](configuration.md#the-airframe-format), the
> [motor and ESC](models/motor.md) and [battery](models/battery.md) models, the
> [rotor tiers](models/rotor-tiers.md), [control allocation](models/allocation.md), the
> [flight controllers](models/flight-control.md), [scenario files](scenarios.md), the first
> two real airframes, the [Crazyflie 2.x](airframes/crazyflie-2.md) and the
> [Holybro X500 V2](airframes/holybro-x500-v2.md), and the [multirotor validation
> report](validation/multirotor-report.md) are done. Milestone M3, the renderer, is complete: the
> [browser bindings](bindings.md) and the [viewer](viewer.md). Milestone M4, fixed-wing, adds
> the [format for wings](configuration.md#fixed-wing-aircraft), their
> [aerodynamics](models/fixed-wing-aero.md), [control surfaces](models/actuators.md),
> [propulsion](models/fixed-wing-plant.md), [trim](models/trim.md), [natural motions](models/modes.md),
> [control loops](models/fixed-wing-control.md) and [routes](models/fixed-wing-routes.md), the checks of
> the [Aerosonde](validation/aerosonde-report.md) and the
> [Skywalker X8](validation/skywalker-x8-report.md), and both [drawn in the
> viewer](airframe-shapes.md). The book grows with the
> [roadmap](https://github.com/MatthewK84/MJKPhysics/issues/1); pages for models that don't exist
> yet are listed with the issue that will add them.

## How the book is organized

- **Foundations.** [Conventions and notation](conventions.md) fixes frames, rotation conventions,
  signs, units and symbols; everything else uses them. [Architecture](architecture.md) describes
  the crates, their layering and the rules the engine follows.
- **Physics.** [Models](models/README.md) has one page per physical model.
  [Validation](validation/README.md) collects the evidence that each model is implemented
  correctly. [Airframes](airframes/README.md) documents the modeled aircraft and the source of
  every parameter.
- **Project.** [Decision records](adr/README.md) explain significant design choices and the
  alternatives that were rejected. [Engineering standards](engineering-standards.md) gives the
  rules the code follows, how CI enforces each one, and how the tests themselves are tested.
  [Writing documentation](writing-docs.md) covers the house style for pages, equations and
  citations.

## Equations and citations

Display equations carry stable IDs such as (CONV-3), and each one has an anchor: this book links
to it as `conventions.html#eq-CONV-3`. Code cites equations in comments as `// Eq. (CONV-3)`, and
`cargo xtask equations` fails if a citation points to an equation that doesn't exist, or if two
equations share an ID.

## Building the book locally

```bash
cargo install mdbook --version 0.5.4 --locked
```

```bash
mdbook serve docs --open
```
