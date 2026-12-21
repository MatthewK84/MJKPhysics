# Airframes

Four aircraft are planned, chosen for the quality of their public data; the Crazyflie and the
X500 are modeled. Each airframe file gives every parameter a unit, a source and, where known, an
uncertainty ([format](../configuration.md#the-airframe-format)). Each airframe's page is generated
from its file by `mjk airframe`, and a test fails if the two disagree, so the book can never
disagree with what the simulator loads
([#18](https://github.com/MatthewK84/MJKPhysics/issues/18)).

The [example quadrotor](example-quadrotor.md) shows the format and its generated page. Its values
are illustrative, and its only source says so.

The [Bitcraze Crazyflie 2.x](crazyflie-2.md) is real. Its
[validation page](../validation/crazyflie.md) compares it with the published identification and
lists the spread of values between sources.

The [Holybro X500 V2](holybro-x500-v2.md) is PX4's reference quadrotor. Its
[validation page](../validation/x500.md) compares it with Holybro's bench test and with PX4's
Gazebo model.

| Airframe | Class | Primary sources | Issue |
|---|---|---|---|
| [Bitcraze Crazyflie 2.x](crazyflie-2.md) | Nano quadrotor | Förster (2015); Eschmann, Albani & Loianno (2024); Bitcraze's firmware | [#29](https://github.com/MatthewK84/MJKPhysics/issues/29) |
| [Holybro X500 V2](holybro-x500-v2.md) | 500 mm quadrotor | Holybro's bench test; PX4 Gazebo `x500` model; PX4's gains; UIUC blade geometry | [#30](https://github.com/MatthewK84/MJKPhysics/issues/30) |
| Aerosonde | Small fixed-wing | Beard & McLain (2012); BYU `mavsim_public` | [#50](https://github.com/MatthewK84/MJKPhysics/issues/50) |
| Skywalker X8 | Flying wing | Gryte et al. (2018); Reinhardt et al. (2022); Løw-Hansen et al. (2025) | [#51](https://github.com/MatthewK84/MJKPhysics/issues/51) |

Where sources disagree, the airframe's validation page lists every value with its source, and
states which one the simulator uses and why.
