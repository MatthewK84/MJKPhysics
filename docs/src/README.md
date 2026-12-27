# MJKPhysics

MJKPhysics is a six-degree-of-freedom flight dynamics engine for small unmanned aircraft, written
in Rust and rendered in the browser. This book is its engineering record. For every physical model
it gives the equations, the assumptions behind them, the range where they hold, the sources of
every parameter, and how the implementation was checked.

**[Open the live demo](demo/)** to fly the engine in the browser, with nothing to install.

> **Status: alpha.** The flight physics planned for the first release is built and checked. File formats and
> interfaces may still change without notice. What there is:
>
> - **Foundations:** [frame-typed math](math-types.md), the [SO(3) maps](so3.md),
>   [rigid-body dynamics](models/rigid-body.md), the [integrators](models/integrators.md), the
>   [world loop](architecture.md#one-simulation-step), [determinism and replay](determinism.md),
>   [gravity and the standard atmosphere](models/atmosphere.md), and the
>   [command-line tool](cli.md).
> - **Multirotors:** the [motor and ESC](models/motor.md), [battery](models/battery.md),
>   [rotor tiers](models/rotor-tiers.md), [control allocation](models/allocation.md) and
>   [flight controllers](models/flight-control.md), with the
>   [Crazyflie 2.x](airframes/crazyflie-2.md) and the
>   [Holybro X500 V2](airframes/holybro-x500-v2.md), checked in the
>   [multirotor validation report](validation/multirotor-report.md).
> - **Fixed-wing aircraft:** [aerodynamics](models/fixed-wing-aero.md),
>   [control surfaces](models/actuators.md), [propulsion](models/fixed-wing-plant.md),
>   [trim](models/trim.md), [natural motions](models/modes.md),
>   [control loops](models/fixed-wing-control.md) and [routes](models/fixed-wing-routes.md), with the
>   [Aerosonde](validation/aerosonde-report.md) and the
>   [Skywalker X8](validation/skywalker-x8-report.md).
> - **Surroundings:** [wind and turbulence](models/wind.md), the [ground and the contact solver](models/contact.md),
>   [launches](models/launch.md), [loads on ropes](models/joints.md) and [crashes](models/crash.md), checked in the
>   [contact report](validation/contact-report.md).
> - **In the browser:** the [bindings](bindings.md) and the [viewer](viewer.md).
>
> The book grows with the [roadmap](https://github.com/MatthewK84/MJKPhysics/issues/1); pages for
> models that don't exist yet are listed with the issue that will add them.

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
