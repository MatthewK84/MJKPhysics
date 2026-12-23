# Airframe shapes

The [viewer](viewer.md) draws each vehicle from the airframe file that flies it, at its real size.
The rotors' places and directions, the propellers' diameters and the blades' chord and twist are the
numbers the physics uses. Only the parts no model needs, such as the body and the landing gear, have
fields of their own: the [`[visual]` table](configuration.md#drag-controller-and-visual-hints).

![The Holybro X500 V2 in its hover scenario](images/airframe-x500.png)

![The Bitcraze Crazyflie 2.x in its hover scenario](images/airframe-crazyflie.png)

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

Yellow bands mark the arms in front. They are not part of any real airframe.

The blades stand still for now, whatever the rotor speed. Turning blades and their blur come with
[#37](https://github.com/MatthewK84/MJKPhysics/issues/37).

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

The patterns are computed, not photographed, and laid out in meters, so a tow is 2 mm wide on every
part. A pattern finer than the screen's points fades to its average instead of flickering. There are
no manufacturers' logos.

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
| An airframe takes at most 10 draw calls, and 40 with its three shadow maps | `viewer/tests/browser/light.spec.ts` counts them in Chromium: 7 and 28 for each of the three |

Propellers that turn the same way are drawn in one call, however many there are.
