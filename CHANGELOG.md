# Changelog

What changed in each version, newest first. What a version number promises is in the book:
[Versions](https://matthewk84.github.io/MJKPhysics/versions.html).

## Unreleased

- The propeller study compares a second propeller, UIUC's DA4002, whose airfoil is published. It shows that the solver is right
  where the airfoil data are, and that XFOIL's data cause that propeller's early loss of thrust
  ([#102](https://github.com/MatthewK84/MJKPhysics/issues/102)).

## 0.1.0 (2026-12-31)

The first release.

**The program.** `mjk` flies scenarios, checks what they ask for, and records flights that replay to the last bit. It also flies
batches with varied numbers, finds steady flight and natural motions, exports to MCAP and CSV, and validates the engine.

**The aircraft.** Bitcraze Crazyflie 2.x, Holybro X500 V2, Aerosonde and Skywalker X8. Each is a file in which every number has
a unit and a source.

**The physics.**

- Rigid-body motion with four integrators, one of which steps on the rotations themselves.
- Rotors at four levels of detail, from a coefficient to blade elements with flapping and dynamic inflow. Motors, speed
  controllers and a battery that sags.
- Fixed-wing aerodynamics through the stall.
- Wind, turbulence and gusts, on every rotor and across the wing.
- Ground, slopes, landing gear, obstacles, ropes, launches and crashes.
- Two multirotor controllers and a fixed-wing autopilot.
- An accelerometer, gyro, magnetometer, barometer, airspeed sensor, rangefinder and satellite receiver, with real errors. Faults
  in all of them, and in motors, propellers and the battery.

**Around it.** A [viewer in the browser](https://matthewk84.github.io/MJKPhysics/demo/), a
[Python package](https://matthewk84.github.io/MJKPhysics/python.html) to build from source, and links to
[ArduPilot](https://matthewk84.github.io/MJKPhysics/ardupilot.html) and [PX4](https://matthewk84.github.io/MJKPhysics/px4.html).

**How it was checked.** All 21 studies of the
[validation report](https://matthewk84.github.io/MJKPhysics/validation/full-report.html) pass.

**Known limitations.**

- At speed, the propeller that was checked loses its thrust sooner than it did in the wind tunnel
  ([#102](https://github.com/MatthewK84/MJKPhysics/issues/102)).
- No flight of a real aircraft was compared.
- The programs are not signed, so macOS and Windows warn the first time.
- Nothing is on crates.io, npm or PyPI.
