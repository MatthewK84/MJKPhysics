# Debug overlays

The [viewer](viewer.md) can draw the engine's forces, axes and paths over the vehicle, to show why it
flies as it does.

![The example quadrotor with the overlays of this page on](images/overlays-all.png)

**Overlays** in the bar, or the key O, opens a list. A click on a name turns that overlay on or off.
Each line also says which color it has, the value at the moment shown, and how much one meter of arrow
stands for.

| Overlay | In the address | Shows |
|---|---|---|
| Body axes | `body` | x forward, y right and z down, from the center of mass |
| World axes | `world` | north, east and down, from the same place |
| Rotor forces | `thrust` | the whole force of each rotor on the body, at its hub |
| Airframe drag | `drag` | the airframe's drag, at the center of pressure |
| Force of the air | `force` | the force of the air in all: the rotors' and the drag |
| Moment of the air | `moment` | its moment about the center of mass. The vehicle is turned about the arrow, right-handed, so it has two heads |
| Velocity | `velocity` | the vehicle's velocity over the ground |
| Control surfaces, ° | `surfaces` | for an aircraft with wings, an arrow from the hinge of each control surface back along it, at the angle its actuator has reached. The list has the angles, trailing edge down positive |
| Centers | `centers` | the center of mass (CG) and the center of pressure (CP) |
| Trails | `trails` | where the vehicle has been, and, dashed, where it was told to be |

Four more show what each part of the rotors and the wing carries: they are on the page about the
[engineering view](engineering-view.md).

`?overlays=thrust,trails` at the end of the address begins with those two, and `?overlays=all` with
every one. Without it, none is on.

## Reading them

- **Every number is the engine's own,** from its [telemetry](bindings.md#the-telemetry) and its
  [state](bindings.md#the-state). The page adds nothing up: if the parts of a force did not make up its
  sum, the arrows would show it.
- **The scales are fixed for a vehicle.** They are round numbers, chosen from its mass and size so that
  the usual arrows are about as long as it is wide. An arrow twice as long is twice the force, at any
  moment. Drag has a scale of its own, because it is much smaller than the thrust.
- **Overlays lie over everything else,** so the vehicle does not hide them. Those of the engineering view are the
  exception. They have no light or shadow,
  and their colors are those of the list and of the [plots](instruments.md#plots), at any time of day.
- **The moment of the air** has the air's torque on the turning rotors in it. It does not have the
  reaction to speeding them up, nor their gyroscopic moment, which are not the air's. So a hover that
  begins to turn left or right may show less here than the vehicle feels.
- **Velocity's scale** is chosen for 2.5 m/s, or for 20 m/s if the vehicle has wings.
- **The arrows on the control surfaces** are all of one length, a fifth of the vehicle's width, because an angle
  has none. They are worked out apart from the surfaces drawn under them, so the two agree only if both are right.
- **A dash** means that the flight has no such number. Only the example quadrotor's file gives an airframe
  drag and a center of pressure. An aircraft on wings has its drag in the force of the air.
- **A gap in the dashed trail** means that no position was asked for, as when a pilot flies by angles or
  rates.
- **An arrow shorter than a hundredth of the vehicle's width** is left out: it would be a dot that points
  nowhere. The list still has its value.

## What they cost

The list's heading shows how much time the overlays take of each picture before it is drawn, on average
over the last second. That and handing them to the graphics interface took about 0.6 ms on average for all of these overlays,
and 1.2 ms for the four of the [engineering view](engineering-view.md), on the development container, a virtual machine with
four processors and no graphics card. The limits are 1 ms and 2 ms. With none on, they take nothing.

## What CI checks

| Property | Check |
|---|---|
| The arrows are the engine's numbers | `viewer/tests/browser/overlays.spec.ts` draws a made-up moment whose forces do not add up, and finds each arrow in the picture by its color: it must end where its own numbers put it, within a few points, through an ordinary lens and a fisheye |
| The colors are those of the list | the same file, and `viewer/tests/unit/overlays.test.ts` for each color in three kinds of daylight |
| These overlays take less than 1 ms of a picture, on average | the same browser test times 580 pictures of a real flight, with the overlays and without |
| What a vehicle does not have is a dash | the same browser test, with the Crazyflie |
| The arrows on the control surfaces are at the simulated angles and end on the edges drawn | `viewer/tests/surfaces.test.ts`, and `viewer/tests/unit/wing.test.ts` |
| Scales, trails, gaps and dashes, also after going back | `viewer/tests/unit/overlays.test.ts` |
| The rotors' forces and the drag make up the force and moment of the air | `crates/mjk-sim/tests/telemetry.rs`, in the engine |

## Limitations

- **There is no wind arrow.** The [grass](plants.md) shows which way the wind goes.
- **Labels can overlap** where arrows are close together. Turn off what you don't need.
- **The trail joins every fourth row,** 32 ms, by a straight line: 6 cm at 2 m/s.
