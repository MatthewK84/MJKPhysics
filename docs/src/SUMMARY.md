# Summary

[Introduction](README.md)

# Foundations

- [Conventions and notation](conventions.md)
- [Math types](math-types.md)
- [SO(3) maps](so3.md)
- [Architecture](architecture.md)
- [Determinism and replay](determinism.md)
- [Configuration files](configuration.md)
- [Scenario files](scenarios.md)
- [Command-line tool](cli.md)
- [Browser bindings](bindings.md)
- [Viewer](viewer.md)
  - [Daylight](daylight.md)
  - [Airframe shapes](airframe-shapes.md)
  - [Rotor appearance](rotor-appearance.md)

# Physics

- [Models](models/README.md)
  - [Rigid-body dynamics](models/rigid-body.md)
  - [Integrators](models/integrators.md)
  - [Atmosphere and gravity](models/atmosphere.md)
  - [Motor and ESC](models/motor.md)
  - [Battery](models/battery.md)
  - [Propeller (BEMT)](models/propeller.md)
  - [Rotor in oblique flow](models/rotor-oblique.md)
  - [Rotor fidelity tiers](models/rotor-tiers.md)
  - [Body aerodynamics and ground effect](models/body-aero.md)
  - [Vehicle plant](models/vehicle.md)
  - [Control allocation](models/allocation.md)
  - [Multirotor flight controllers](models/flight-control.md)
  - [Trajectories](models/trajectory.md)
- [Validation](validation/README.md)
  - [Crazyflie 2.x](validation/crazyflie.md)
  - [Holybro X500 V2](validation/x500.md)
  - [Multirotor report](validation/multirotor-report.md)
- [Airframes](airframes/README.md)
  - [Bitcraze Crazyflie 2.x](airframes/crazyflie-2.md)
  - [Holybro X500 V2](airframes/holybro-x500-v2.md)
  - [Example quadrotor](airframes/example-quadrotor.md)

# Project

- [Decision records](adr/README.md)
  - [0001 Hand-written math](adr/0001-hand-written-math.md)
  - [0002 Integrator design](adr/0002-integrator-design.md)
  - [0003 Contact solver](adr/0003-contact-solver.md)
  - [0004 Renderer stack](adr/0004-renderer-stack.md)
  - [0005 Documentation math](adr/0005-documentation-math.md)
  - [0006 Errors and configuration](adr/0006-errors-and-configuration.md)
  - [0007 Interface standard](adr/0007-interface-standard.md)
- [Engineering standards](engineering-standards.md)
- [Writing documentation](writing-docs.md)
  - [Model page template](templates/model-page.md)
  - [Decision record template](templates/decision-record.md)
