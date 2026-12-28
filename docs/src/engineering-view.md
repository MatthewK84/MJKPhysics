# Engineering view

Four of the [overlays](overlays.md) show what each part of the rotors and the wing carries, and how the air goes
past them ([#68](https://github.com/MatthewK84/MJKPhysics/issues/68)):

![The X500's disks in the color of their thrust, and the air on its way through them](images/loads-hover.png)

| Overlay                | In the address | Shows                                                                       | Its color                                    |
| ---------------------- | -------------- | --------------------------------------------------------------------------- | -------------------------------------------- |
| Thrust over the disks  | `disks`        | each rotor's disk, in 8 rings of 24 sectors                                 | thrust over area, Pa                         |
| Air through the rotors | `flow`         | the way of the air through each disk, from 1.8 radii before it to 3 behind  | the air's speed past the rotor, m/s          |
| Lift along the wing    | `lift`         | a line over the wing, as high as the lift per meter of span there           | that of a force                              |
| Angle of attack        | `tufts`        | threads on the wing that go with the air, as tufts of wool do on a real one | the angle at which the air meets the wing, ° |

![The X8 in a turn: lift along its wing, and the air through its propeller](images/loads-wing.png)

The list has the scale of each, and the highest number now: for **Air through the rotors** that is the velocity
that the rotors add in their disks. Scales are round numbers and stay the same for an aircraft. What is past the end
of a scale has its last color, and a propeller that brakes the first.

Light blue is much and dark blue little. Angles are blue below zero, gray at zero and orange above it, and the scale
ends at 15° to both sides, about where these wings stall.

## Where the numbers come from

The pressures, the induced velocities, the lift and the angles are the engine's own, from its
[loading](models/loading.md): [`mjk run --loading`](cli.md#the-loading-log) logs the same ones. The page asks for them only
while one of the four is shown, because working them out takes up to a millisecond each time. It shows those that
belong to the moment drawn, and none if there are none.

The engine knows the air in a disk, and not before or behind it. The ways of the air are the simplest wake that fits
what it knows: a tube of vortices, as thin as a sheet, that goes straight down from the tips. On the axis of such a tube the
air has half of its last speed when it is in the disk. At the distance $`s`$ behind it, in radii, with the axial
wind $`V_z`$ and the induced velocity $`v`$ where the line passes the disk, it goes at

```math
U(s) = V_z + v \left(1 + \frac{s}{\sqrt{1 + s^2}}\right)
\qquad\text{(FLOW-1)}
```

far before the disk $`V_z`$, and far behind it $`V_z + 2v`$, as in momentum theory. A streamtube carries as much air
everywhere, so a line that passes the disk at the radius $`r(0)`$ is later at

```math
r(s) = r(0) \sqrt{\frac{U(0)}{U(s)}}
\qquad\text{(FLOW-2)}
```

The wind across the disk moves all of it sideways, for as long as the air takes.

What this leaves out:

- **The rotors do not know of each other,** nor of the ground, the wing or the fuselage. The lines go through them, and
  the [dust](dust.md) shows what happens at the ground.
- **The wake does not turn** and does not break up. A real one does within a few radii.
- **In a fast descent there are no lines.** Where the air goes down through the disk and up below it, the rotor flies in
  its own wake, and there is no tube.
- **A line is where air goes now.** In a gust or a hard turn no air has yet gone all the way.

## What CI checks

| Property                                                                                                        | Check                                                                                                                               |
| --------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------- |
| The numbers in the list are those of the engine's log                                                           | `viewer/tests/browser/overlays.spec.ts`: the highest lift and angle on the Aerosonde's wing after 12 s, against `mjk run --loading` |
| The page gets every sector and strip as the engine logs it, to the bit                                          | `viewer/tests/loading.test.ts`                                                                                                      |
| Each sector has its place, and the color of its thrust                                                          | `viewer/tests/unit/loading-view.test.ts`                                                                                            |
| A streamtube carries as much air everywhere; the air far below a hovering rotor is twice as fast as in its disk | the same file, within 1e-9 of the flow                                                                                              |
| Lift points up and threads go with the air                                                                      | the same file                                                                                                                       |
| The four together take less than 2 ms of a picture, on average                                                  | `viewer/tests/browser/overlays.spec.ts`                                                                                             |
