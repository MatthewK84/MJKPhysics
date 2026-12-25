# Airframes

Four aircraft, chosen for the quality of their public data. The Crazyflie and the X500 fly; the
Aerosonde and the Skywalker X8 have their files, and will fly once the fixed-wing models are in. Each airframe file gives every parameter a unit, a source and, where known, an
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

The [Aerosonde](aerosonde.md) is the small unmanned aircraft of Beard and McLain's textbook, with
the parameters of the code that goes with it.

The [Skywalker X8](skywalker-x8.md) is a flying wing identified from flights in 2023. A
[second file](skywalker-x8-2018.md) has the aerodynamics measured in a wind tunnel in 2018, on the
same airframe, for comparison. Both papers give what the aircraft does, not what it looks like, so
the shapes of these two aircraft are estimates, used only to draw them; their pages mark each one.

| Airframe | Class | Primary sources | Issue |
|---|---|---|---|
| [Bitcraze Crazyflie 2.x](crazyflie-2.md) | Nano quadrotor | Förster (2015); Eschmann, Albani & Loianno (2024); Bitcraze's firmware | [#29](https://github.com/MatthewK84/MJKPhysics/issues/29) |
| [Holybro X500 V2](holybro-x500-v2.md) | 500 mm quadrotor | Holybro's bench test; PX4 Gazebo `x500` model; PX4's gains; UIUC blade geometry | [#30](https://github.com/MatthewK84/MJKPhysics/issues/30) |
| [Aerosonde](aerosonde.md) | Small fixed-wing | Beard & McLain (2012); BYU `mavsim_public` | [#50](https://github.com/MatthewK84/MJKPhysics/issues/50) |
| [Skywalker X8](skywalker-x8.md) | Flying wing | Gryte et al. (2018); Reinhardt et al. (2022); Løw-Hansen et al. (2025) | [#51](https://github.com/MatthewK84/MJKPhysics/issues/51) |

Where sources disagree, the airframe's validation page lists every value with its source, and
states which one the simulator uses and why.
