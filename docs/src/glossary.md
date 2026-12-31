# Glossary

Words this book uses, each in a sentence or two. Symbols and signs are in
[Conventions and notation](conventions.md#9-symbol-table).

## Aircraft

| Term | Meaning |
|---|---|
| **Airframe** | An aircraft as its [file](configuration.md#the-airframe-format) describes it: mass, rotors, wings, motors, battery and gains. |
| **Angle of attack, sideslip** | How far the air comes from below, and from the right, of where the nose points ([frames](conventions.md#23-stability-and-wind-axes)). |
| **Body axes, FRD** | Axes fixed to the aircraft: forward, right, down. |
| **NED** | Axes fixed to the ground: north, east, down. Height is therefore negative. |
| **Center of pressure** | The point where the body's drag acts. |
| **Hub** | The middle of a rotor, where its thrust acts. |
| **Trim** | Steady flight in which all forces and moments cancel, and the controls that hold it ([Steady flight](models/trim.md)). |

## Rotors and power

| Term | Meaning |
|---|---|
| **Advance ratio** | How far a propeller moves forward per turn, in diameters: 0 when standing. |
| **BEMT** | Blade element momentum theory: the lift of each strip of blade and the momentum of the air must agree ([Propeller](models/propeller.md)). |
| **Disk loading** | Thrust over the area that the blades sweep. |
| **Duty cycle** | The share of the time that the speed controller connects the motor, from 0 to 1: the throttle of one motor. |
| **Dynamic inflow** | The air through a rotor follows its thrust with a lag instead of at once. |
| **ESC** | Electronic speed controller: it turns a command into the motor's voltage ([Motor and ESC](models/motor.md)). |
| **Flapping** | Blades rising and falling once a turn in sideways air, which tilts the thrust. |
| **Ground effect** | A rotor near the ground carries more at the same speed. |
| **Induced velocity, inflow** | The air's speed that a rotor's own thrust causes. |
| **Kv** | A motor's speed for each volt, without load. |
| **OCV** | Open-circuit voltage: a battery's voltage when nothing is drawn. |
| **Polar** | A table of an airfoil's lift and drag against the angle of attack. |
| **Sag** | The voltage a battery loses while current is drawn. |
| **Tier** | One of the levels of detail that a rotor or a motor can be computed at ([Rotor fidelity tiers](models/rotor-tiers.md)). |
| **Vortex ring, windmill brake** | What a rotor does as it descends into its own wake, and faster than it. |

## Control

| Term | Meaning |
|---|---|
| **Allocation, mixing** | Finding the rotor thrusts or surface angles that give the force and moments asked for ([Control allocation](models/allocation.md)). |
| **Cascade** | Loops in a row, each of which asks the next, faster one for what it needs ([flight controllers](models/flight-control.md)). |
| **Feedforward** | Command that comes from the plan, not from the error. |
| **L1 guidance** | Steering toward a point ahead on the path ([Routes](models/fixed-wing-routes.md)). |
| **Minimum snap** | A path whose fourth derivative is as small as can be, so the motors have an easy time ([Trajectories](models/trajectory.md)). |
| **SE(3)** | Positions and attitudes together: the space that the geometric controller works in. |
| **TECS** | Total energy control: throttle sets the sum of height and speed, pitch the balance between them. |
| **Windup** | An integral that grows while the command cannot be met, and overshoots afterward. |

## Motion and mathematics

| Term | Meaning |
|---|---|
| **Modes** | An aircraft's natural motions about steady flight: short period, phugoid, roll, Dutch roll and spiral ([Modes](models/modes.md)). |
| **Quaternion** | Four numbers that say how the body is turned, without a direction where they fail ([Rotations](conventions.md#3-rotations-and-quaternions)). |
| **RK4, RKMK4** | Fourth-order methods that carry a motion over a step. The second one steps on the rotations themselves ([Integrators](models/integrators.md)). |
| **SO(3)** | All rotations in space; its exponential map turns a rotation vector into a rotation ([SO(3) maps](so3.md)). |
| **Wrench** | A force and a moment together. |

## Ground, wind and sensors

| Term | Meaning |
|---|---|
| **Allan deviation** | How much averages over a given time differ from one to the next, which separates a sensor's kinds of noise ([Inertial sensors](models/inertial-sensors.md)). |
| **Bias, turn-on bias** | An error that stays, and the part of it that is drawn anew at each start. |
| **Dryden, von Kármán** | Two standard descriptions of turbulence by its spectrum ([Wind and turbulence](models/wind.md)). |
| **GJK, EPA** | Methods that find how far apart two shapes are, and how deep they overlap ([Collision detection](models/collision.md)). |
| **GNSS** | Satellite navigation, such as GPS. |
| **IMU** | Inertial measurement unit: accelerometer and gyro. |
| **Manifold** | The points where two bodies touch, at most four. |
| **Warm start** | Beginning a solution with the last step's result. |

## The program

| Term | Meaning |
|---|---|
| **Assertion** | Something that must hold in a [scenario](scenarios.md#assertions), such as staying within 10 cm. |
| **Batch** | The same flight many times with its numbers varied ([Batches](models/batch.md)). |
| **Fingerprint** | A number made from every bit of the state. Two runs with the same one are the same run ([Determinism](determinism.md)). |
| **Run log** | A file with a flight's inputs and the text of its files, enough to fly it again exactly. |
| **Scenario, route** | A file that says what a multirotor, or a fixed-wing aircraft, flies. |
| **Seed** | The number that every random draw of a run follows from. |
| **SITL** | Software in the loop: a real autopilot's program flying the simulated aircraft ([ArduPilot](ardupilot.md), [PX4](px4.md)). |
| **Snapshot** | The state that the viewer gets to draw. |
| **Study** | One comparison of the engine with a reference, run by `mjk validate` ([Validation](validation/README.md)). |
| **Tick, step** | One advance of the physics, 1 ms by default. |
