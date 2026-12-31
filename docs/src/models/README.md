# Models

Each physical model gets one page that follows the [model page template](../templates/model-page.md):
equations with IDs, assumptions, validity range, parameters, implementation notes, validation and
references.

Equation IDs use a prefix unique to their page. The registry below keeps
them apart. `cargo xtask links` fails if a public module of the crates with the models is on no page.

| Model | Equation prefix | Issue |
|---|---|---|
| Conventions and notation | `CONV` | [#5](https://github.com/MatthewK84/MJKPhysics/issues/5), [page](../conventions.md) |
| SO(3) maps | `SO3` | [#9](https://github.com/MatthewK84/MJKPhysics/issues/9), [page](../so3.md) |
| Analytic validation | `VAL` | [#16](https://github.com/MatthewK84/MJKPhysics/issues/16), [page](../validation/README.md#analytic-checks) |
| Determinism and replay | `DET` | [#14](https://github.com/MatthewK84/MJKPhysics/issues/14), [page](../determinism.md) |
| Rigid-body dynamics | `RB` | [#10](https://github.com/MatthewK84/MJKPhysics/issues/10), [page](rigid-body.md) |
| Integrators, including the Lie-group method | `INT` | [#11](https://github.com/MatthewK84/MJKPhysics/issues/11), [#12](https://github.com/MatthewK84/MJKPhysics/issues/12), [page](integrators.md) |
| Atmosphere and gravity | `ATM` | [#15](https://github.com/MatthewK84/MJKPhysics/issues/15), [page](atmosphere.md) |
| Brushless motor and ESC | `MOT` | [#19](https://github.com/MatthewK84/MJKPhysics/issues/19), [page](motor.md) |
| Battery | `BAT` | [#20](https://github.com/MatthewK84/MJKPhysics/issues/20), [page](battery.md) |
| Blade element momentum theory | `BEMT` | [#21](https://github.com/MatthewK84/MJKPhysics/issues/21), [page](propeller.md) |
| Rotor in edgewise and oblique flow | `ROTF` | [#22](https://github.com/MatthewK84/MJKPhysics/issues/22), [page](rotor-oblique.md) |
| Rotor fidelity tiers | `ROTT` | [#23](https://github.com/MatthewK84/MJKPhysics/issues/23), [page](rotor-tiers.md) |
| Multirotor body aerodynamics and ground effect | `BODY` | [#24](https://github.com/MatthewK84/MJKPhysics/issues/24), [page](body-aero.md) |
| Vehicle plant | `VEH` | [#114](https://github.com/MatthewK84/MJKPhysics/issues/114), [page](vehicle.md) |
| Control allocation | `ALLOC` | [#25](https://github.com/MatthewK84/MJKPhysics/issues/25), [page](allocation.md) |
| Multirotor controllers | `MRC` | [#26](https://github.com/MatthewK84/MJKPhysics/issues/26), [#27](https://github.com/MatthewK84/MJKPhysics/issues/27), [#59](https://github.com/MatthewK84/MJKPhysics/issues/59), [page](flight-control.md) |
| Crazyflie 2.x identification | `CF` | [#29](https://github.com/MatthewK84/MJKPhysics/issues/29), [page](../validation/crazyflie.md) |
| Holybro X500 V2 | `XV` | [#30](https://github.com/MatthewK84/MJKPhysics/issues/30), [page](../validation/x500.md) |
| Multirotor validation report | `MR` | [#31](https://github.com/MatthewK84/MJKPhysics/issues/31), [page](../validation/multirotor-report.md) |
| Trajectories | `TRAJ` | [#28](https://github.com/MatthewK84/MJKPhysics/issues/28), [page](trajectory.md) |
| The viewer's daylight | `LIGHT` | [#35](https://github.com/MatthewK84/MJKPhysics/issues/35), [page](../daylight.md) |
| Fixed-wing aerodynamics | `FWA` | [#44](https://github.com/MatthewK84/MJKPhysics/issues/44), [page](fixed-wing-aero.md) |
| Control-surface actuators | `ACT` | [#45](https://github.com/MatthewK84/MJKPhysics/issues/45), [page](actuators.md) |
| Fixed-wing propulsion | `FWP` | [#46](https://github.com/MatthewK84/MJKPhysics/issues/46), [page](fixed-wing-plant.md) |
| Trim | `TRIM` | [#47](https://github.com/MatthewK84/MJKPhysics/issues/47), [page](trim.md) |
| Linearization and modes | `LIN` | [#48](https://github.com/MatthewK84/MJKPhysics/issues/48), [page](modes.md) |
| Fixed-wing autopilot | `FWC` | [#49](https://github.com/MatthewK84/MJKPhysics/issues/49), [control loops](fixed-wing-control.md), [routes](fixed-wing-routes.md) |
| Wind and turbulence | `WIND` | [#53](https://github.com/MatthewK84/MJKPhysics/issues/53), [page](wind.md) |
| Collision detection | `COL` | [#55](https://github.com/MatthewK84/MJKPhysics/issues/55), [page](collision.md) |
| Contact solver | `CON` | [#57](https://github.com/MatthewK84/MJKPhysics/issues/57), [page](contact.md) |
| Fixed-wing launches | `LCH` | [#58](https://github.com/MatthewK84/MJKPhysics/issues/58), [page](launch.md) |
| Joints and slung payloads | `JNT` | [#59](https://github.com/MatthewK84/MJKPhysics/issues/59), [page](joints.md) |
| Crashes | `CRA` | [#60](https://github.com/MatthewK84/MJKPhysics/issues/60), [page](crash.md) |
| Faults | `FLT` | [#76](https://github.com/MatthewK84/MJKPhysics/issues/76), [page](faults.md) |
| Batches | `MC` | [#77](https://github.com/MatthewK84/MJKPhysics/issues/77), [page](batch.md) |
| Where rotors and wings carry their load | `LOAD` | [#68](https://github.com/MatthewK84/MJKPhysics/issues/68), [page](loading.md) |
| Inertial sensors | `IMU` | [#72](https://github.com/MatthewK84/MJKPhysics/issues/72), [page](inertial-sensors.md) |
| Navigation sensors: satellites, air, magnetic field and range | `SNS` | [#73](https://github.com/MatthewK84/MJKPhysics/issues/73), [page](navigation-sensors.md) |

A new model reserves its prefix here in the same pull request that adds its page.
