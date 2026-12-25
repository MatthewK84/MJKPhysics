# Airframe shapes

The [viewer](viewer.md) draws each vehicle from the airframe file that flies it, at its real size.
The rotors' places and directions, the propellers' diameters and the blades' chord and twist are the
numbers the physics uses. Only the parts no model needs, such as the body and the landing gear, have
fields of their own: the [`[visual]` table](configuration.md#drag-controller-and-visual-hints).

![The Holybro X500 V2 in its hover scenario](images/airframe-x500.png)

![The Bitcraze Crazyflie 2.x in its hover scenario](images/airframe-crazyflie.png)

![The Skywalker X8 on its route](images/airframe-x8.png)

![The Aerosonde on its route](images/airframe-aerosonde.png)

Move a rotor in the file and three things move by the same distance: the thrust, the motor and the
propeller drawn at it. The arm follows.

## From the file to the screen

`crates/mjk-sim/src/drawing.rs` turns the airframe into sizes in meters, measured from the center of
mass, as the vehicle's loads are. The [bindings](bindings.md#an-airframes-shape) hand them to the
viewer, which builds the surfaces in `viewer/src/airframe/`. The viewer never reads the airframe file
itself, so units and checks exist once.

| Part | Where its shape comes from |
|---|---|
| Propeller | `position`, `axis` and `spin` of each rotor; `diameter` and `blades` of its propeller |
| Blade | the airfoil's outline at each station of `blade`, at its chord, turned by its twist about the quarter chord |
| Body | `body_size` and `body_position`; a carbon-fiber body is two plates, each 1/16 of its height thick, with a housing between them |
| Arm | from the body's center to the rotor's axis, `arm_width` wide; a round tube if the frame is carbon fiber, otherwise a flat bar no thicker than the body |
| Motor | `motor_diameter` and `motor_height`, down from the hub; on a mount if it ends above the arm |
| Battery | `battery_size` and `battery_position` |
| Landing gear | `landing_gear` and `landing_gear_height`: a foot under each motor, or two rails, each on a leg |

### Aircraft with wings

An aircraft on [wings](configuration.md#fixed-wing-aircraft) has these in place of the body and the arms.

| Part | Where its shape comes from |
|---|---|
| Wing, tail or fin | the wing's `airfoil` at each panel's ends, at its chord, sweep, dihedral and twist, and straight in between |
| Control surface | the wing behind `1 - chord_fraction` of its chord, from `inner` to `outer`; it turns about a straight hinge halfway through the wing's thickness, by the angle its servo has reached |
| Motor | `motor_diameter` and `motor_height`, from the hub toward the center of mass, so a pushing propeller has it in front |
| Fuselage, pod or boom | the elliptical cross-sections of a [`[visual.fuselages]`](configuration.md#drag-controller-and-visual-hints) entry |

A four-digit NACA airfoil comes from its equations in NACA Report 460, with the usual last coefficient,
−0.1036, that closes the trailing edge. A wing is cut into strips where a panel or a control surface ends,
so no strip has more than one surface. A control surface's front is round about its hinge, so no gap opens
when it turns. These aircraft fly without landing gear, so none is drawn, even if the file has some.

**The angle drawn is the one simulated.** It is the angle that the servo has reached, after its lag, rate limit,
deadband and backlash, and not the one it was told. The [overlay](overlays.md) of the control surfaces draws the
engine's angle as an arrow on each hinge, over the surface, to check one against the other by eye.

Yellow bands mark the arms in front. They are not part of any real airframe.

Propellers turn with the rotors' speed. [Rotor appearance](rotor-appearance.md) describes when a camera
sees their blades and when a blur. The pictures here have a short shutter, to show the blades.

## What stands in for a missing field

| Field left out | Drawn instead |
|---|---|
| `body_size` | 0.5 × 0.5 × 0.12 of the distance from the body's center to the farthest hub |
| `body_position` | the reference point |
| `arm_width` | 0.07 of the same distance |
| `motor_diameter`, `motor_height` | 0.11 of the propeller's diameter |
| `frame_material` | plastic |
| `color` | the material's own |
| battery or landing gear | nothing |
| `blade` | a generic blade, twisted like a screw of the propeller's pitch, or of half its diameter if there is no pitch |

The Crazyflie's file has thrust and torque coefficients but no blade shape, so its blades are the
generic ones at the right diameter. The X500's are the ones its blade element model flies.

A blade's airfoil is the one its file names. Generic blades have the E63's outline too, the only
airfoil built in.

## Materials

| `frame_material` | Look |
|---|---|
| `carbon-fiber` | a 2 × 2 twill of 2 mm tows under clear resin, each tow brightest across its fibers |
| `aluminum` | brushed and anodized; the motors have it too |
| `circuit-board` | solder mask with outlines of parts printed on it |
| `foam` | matte, with 4 mm beads |
| `plastic` | plain |
| `composite` | painted fiberglass under clear lacquer |

The patterns are computed, not photographed, and laid out in meters, so a tow is 2 mm wide on every
part. A pattern finer than the screen's points fades to its average instead of flickering. There are
no manufacturers' logos.

## A model instead

An airframe can name a 3D model in glTF format, which takes the place of the body, arms, motors,
battery and landing gear:

```toml
[visual]
model = "my-quadrotor.glb"
```

The control surfaces of an aircraft with wings are still drawn and still turn, so its model must leave them
out. The propellers are still the ones the file describes, at the rotors, so they show where the thrust acts
whatever the model looks like. The camera keeps its distance by them.

The model is a file in `airframes/models/`, and only there: the field takes a file name, never a folder
or a web address. The page fetches it, and the code that reads it, only when a flight needs them.

| A model must | Otherwise |
|---|---|
| be one binary glTF 2.0 file, `.glb`, with its pictures and buffers inside | it is refused, and nothing outside it is fetched |
| not be compressed with Draco or Meshopt, nor have KTX2 pictures | it is refused |
| be in meters, with its front toward +Z and its top toward +Y, as glTF defines them | it is drawn at the wrong size or angle |
| have its origin at the airframe's reference point, from which the file gives every position | it is drawn off center |
| take at most 10 draw calls with the propellers, which take up to four for each kind: hubs, blades for each spin, and blur. That leaves 6 with one kind, and one fewer for each control surface | it is refused |
| leave out the propellers and control surfaces | they are drawn twice |

A part takes a draw call for each material it has, so parts that share a material should be merged.
Lamps and cameras in a model are left out. Its animations don't play.

No airframe here uses a model yet. Add one's maker and license to the table in
`airframes/models/README.md`.

## What is not drawn to size

- **Estimates.** The X500's motors and battery, and the Crazyflie's board, arms and feet, have no
  published size that we found. Their airframe files mark them as estimates.
- **Small parts.** Proportions the table above doesn't list, such as a motor's collar, are the same for
  every airframe.
- **Shadows on the vehicle itself.** The shadow maps are too coarse to show one part of a Crazyflie
  shading another.

## What CI checks

| Property | Check |
|---|---|
| Every rotor is drawn where its thrust acts | `crates/mjk-sim/tests/drawing.rs`, for all three airframes, to the bit |
| Moving a rotor in the file moves both | the same file, and through WebAssembly in `viewer/tests/engine.test.ts` |
| The motor and propeller drawn follow the rotor | `viewer/tests/unit/airframe.test.ts` |
| Blades have each station's chord and twist, and lead with the rounded edge in both spins | the same file |
| Wing sections have the published ordinates, and a wing worked out by hand has its corners there | `crates/mjk-sim/tests/drawing_wings.rs` |
| A positive angle turns every trailing edge down, or left on a fin | the same file, for the three aircraft |
| The surface angles handed over are the simulated ones | `crates/mjk-sim/tests/route_session.rs` |
| A drawn control surface is at its actuator's angle, within 0.00001 rad, and so is the overlay's arrow | `viewer/tests/surfaces.test.ts`, every second of the first minute of both example routes, measured from the corners drawn |
| Wings, control surfaces and fuselages are closed, face outward and have the volume of their sections | `viewer/tests/unit/wing.test.ts` |
| An airframe takes at most 10 draw calls, and 40 with its three shadow maps | `viewer/tests/browser/light.spec.ts` counts them in Chromium, with blades and blurs at once: at most 9 and 36 |
| A model has its front ahead and its origin at the reference point, and one that breaks a rule is refused | `viewer/tests/unit/model.test.ts`, and `light.spec.ts` for its pictures |

The hubs of one kind of propeller take one call, however many there are, and so do the blades that turn
the same way and all the blurs.
