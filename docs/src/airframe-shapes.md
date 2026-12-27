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
| Body | `body_size` and `body_position`; [what kind](#three-kinds-of-frame) depends on `frame_material` |
| Arm | from the body's center to the rotor's axis, `arm_width` wide; a round tube if the frame is carbon fiber, otherwise a flat bar no thicker than the body |
| Motor | `motor_diameter` and `motor_height`, down from the hub; on a post if it ends above the arm |
| Battery | `battery_size` and `battery_position` |
| Landing gear | `landing_gear` and `landing_gear_height`: a foot under each motor, or two rails, each on a leg |

### Three kinds of frame

What a frame is made of decides what is drawn on it. None of this changes how the vehicle flies: its mass, inertia
and drag are numbers of their own in the airframe file.

| `frame_material` | Drawn as | Where the sizes come from |
|---|---|---|
| `carbon-fiber` | two plates with the arms clamped between them, a power board, an autopilot, a radio, a GPS receiver on a mast, and rails with a hanger for the battery | [Holybro's CAD file](https://docs.holybro.com/drone-development-kit/px4-development-kit-x500v2) of the X500 V2, in proportion to the length of the body |
| `circuit-board`, with four rotors in a square X | one board with four arms, its chips, rows of pins, a holder over the battery, and a clip around each motor | the board's outline and pins from the drawing in [Bitcraze's datasheet](https://www.bitcraze.io/documentation/hardware/crazyflie_2_1/crazyflie_2_1-datasheet.pdf) of the Crazyflie 2.1, in proportion to the distance between the motors |
| any other | a molded shell with a lid, a camera, and arms that narrow toward the motors | made up, as the example quadrotor is |

A brushless motor has its bell, its copper windings and its base. The motor of a circuit-board frame is a plain can.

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

Its skin carries small parts too. No maker publishes their sizes, so they are estimates, placed over the length
of the fuselage and the span and chord of the wing. None of them changes how the aircraft flies.

| Part | Where it is |
|---|---|
| Seams | around the hatch on top, where the fuselage's pieces meet, where the wing's panels meet, and along each hinge |
| Servo, horn and rod | under the wing, ahead of each control surface |
| Lamps | red on the left tip, green on the right |
| Airspeed tube | ahead of the largest panel of the right wing |
| Antennas | on top, behind the hatch, with a satellite receiver ahead of it |
| Motor | with a `foam` frame, an electric motor on its plate; with any other, a piston engine with two cylinders and an exhaust |
| Camera | with a `foam` frame, in the nose; with any other, in a ball under it |

The servos' arms and rods stay still when a surface turns.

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
| `aluminum` | brushed and anodized |
| `circuit-board` | solder mask with outlines of parts printed on it |
| `foam` | matte, with 4 mm beads |
| `plastic` | plain |
| `composite` | painted fiberglass under clear lacquer |

Everything smaller, from a motor's windings to a wire, has a color, a roughness and a share of metal at each corner of
its surface, so all of a vehicle's small parts take one draw call. Lamps shine with 60,000 cd/m², about twice as bright
as white paper in the sun, so they show by day.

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

- **Estimates.** The X500's battery, and the Crazyflie's motor clips, battery holder and lamps, have no published
  size that we found. The makers don't give the colors of the parts either: those are ours.
- **Places of the electronics.** Holybro's file has the frame, but not the autopilot, radio and receiver that its kit
  comes with. They have about their real sizes and stand where there is room for them.
- **The X500's hubs and rails.** Its airframe file has the hubs 60 mm above the body's center, as the Gazebo model does,
  and the rails 333 mm apart, an estimate. In Holybro's file the motors' shafts end at 47 mm, and the rails are 240 mm apart.
  The drawing follows the airframe file, because that is what flies: hence the posts under its motors.
- **Shadows on the vehicle itself.** The shadow maps are too coarse to show one part of a Crazyflie
  shading another.

## What CI checks

| Property | Check |
|---|---|
| Every rotor is drawn where its thrust acts | `crates/mjk-sim/tests/drawing.rs`, for all three airframes, to the bit |
| Moving a rotor in the file moves both | the same file, and through WebAssembly in `viewer/tests/engine.test.ts` |
| The motor and propeller drawn follow the rotor | `viewer/tests/unit/airframe.test.ts` |
| Plates have the area of their outline without their holes, small parts face outward, and each lies where it was put | `viewer/tests/unit/detail.test.ts` |
| The Crazyflie's board has the datasheet's size at any scale, and a board whose rotors are elsewhere gets arms | the same file |
| The parts that don't turn take fewer than 40,000 triangles, whatever the frame | the same file |
| Blades have each station's chord and twist, and lead with the rounded edge in both spins | `viewer/tests/unit/airframe.test.ts` |
| Wing sections have the published ordinates, and a wing worked out by hand has its corners there | `crates/mjk-sim/tests/drawing_wings.rs` |
| A positive angle turns every trailing edge down, or left on a fin | the same file, for the three aircraft |
| The surface angles handed over are the simulated ones | `crates/mjk-sim/tests/route_session.rs` |
| A drawn control surface is at its actuator's angle, within 0.00001 rad, and so is the overlay's arrow | `viewer/tests/surfaces.test.ts`, every second of the first minute of both example routes, measured from the corners drawn |
| Small parts sit on the skin, the lamps at the tips and the airspeed tube on the wing | `viewer/tests/unit/skin.test.ts` |
| Wings, control surfaces and fuselages are closed, face outward and have the volume of their sections | `viewer/tests/unit/wing.test.ts` |
| An airframe takes at most 10 draw calls, and 40 with its three shadow maps | `viewer/tests/browser/light.spec.ts` counts them in Chromium, with blades and blurs at once: at most 7 and 28 |
| A model has its front ahead and its origin at the reference point, and one that breaks a rule is refused | `viewer/tests/unit/model.test.ts`, and `light.spec.ts` for its pictures |

The hubs of one kind of propeller take one call, however many there are, and so do the blades that turn
the same way and all the blurs.
