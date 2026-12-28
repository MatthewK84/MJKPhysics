# Cameras

Six cameras watch a flight. The menu at the top right and the keys 1 to 6 change between them, also
while the vehicle flies or stands still, and `?camera=` in the address chooses the first.

| Key | `?camera=` | Where it is | What moves it |
|---|---|---|---|
| 1 | `chase` | behind the vehicle, to its left and above, turning with its heading | nothing |
| 2 | `orbit` | around the vehicle, at a direction and distance you choose | drag, wheel |
| 3 | `fpv` | on the vehicle's nose, turning with it | nothing |
| 4 | `observer` | 8 m southwest of the start, at 1.7 m, looking at the vehicle and zooming in on it | nothing |
| 5 | `free` | anywhere; it starts from the view on the screen | drag, W A S D, E up, Q down |
| 6 | `path` | on [the path](film.md#a-cameras-path) that you lay for it; until then, where `orbit` begins | nothing |

![An X500 seen from ahead by the orbiting camera](images/camera-orbit.png)

![The same moment seen by a person on the ground](images/camera-observer.png)

![The same moment seen from the vehicle's nose](images/camera-fpv.png)

Cameras read the state that is drawn, blended between two states of the engine
([Viewer](viewer.md#from-the-engine-to-the-screen)). They send nothing to the engine, so a flight's
fingerprint is the same whatever watched it.

While you [fly by hand](pilot-input.md) with the free camera, W A S D move the camera and not the
vehicle.

Distances grow with the vehicle, by the distance between its farthest blade tips, so a Crazyflie and
an X500 look equally big. The observer stands still and zooms instead, until the picture is five
vehicles high, but never closer than 2° from top to bottom.

## The spring

The chase camera, the observer's aim and the free camera follow on a critically damped spring: the
quickest one that doesn't swing past its goal. With $`g(t)`$ the goal and $`\omega`$ the spring's rate:

```math
\ddot x = \omega^2\,(g - x) - 2\,\omega\,\dot x
\qquad\text{(CAM-1)}
```

From one picture to the next the goal goes steadily, at speed $`p`$, from $`g_0`$ to $`g_1`$. Then the
equation has an exact solution. With $`l = 2p/\omega`$, $`a = x_0 - g_0 + l`$ and
$`b = \dot x_0 - p + \omega a`$, after the time $`h`$:

```math
x_1 = g_1 - l + (a + b\,h)\,e^{-\omega h},\qquad
\dot x_1 = p + (\dot x_0 - p - \omega\,b\,h)\,e^{-\omega h}
\qquad\text{(CAM-2)}
```

The viewer takes that solution, so a camera moves the same way at 30 and at 144 pictures a second. The
usual shortcut, going a fixed share of the way in each picture, follows more closely the faster the
computer draws.

Behind a goal that moves steadily, the spring trails by $`l`$. The chase camera has
$`\omega = 10\ \text{s}^{-1}`$, so at 5 m/s it falls back by 1 m. It always looks straight at the
vehicle.

## From one camera to the next

At a switch, the viewer takes the difference between the view on the screen and the new camera's view:
the place, the turn, the angle seen and the lens. It also takes how fast each difference changes. A spring with
$`\omega = 8\ \text{s}^{-1}`$ then brings the difference to zero, and the view on the screen is always
the new camera's view with what is left of it.

So at the switch the view stays where it was and keeps its speed, even when both cameras move or an
earlier switch is not over. After a second, 0.3% of the difference is left.

If your system is set to reduce motion, the view changes at once instead.

## The camera on the vehicle

No airframe file says yet where a camera is mounted. The viewer puts it on the upper edge of the
body's front, or on the tip of an aircraft's nose, tilted up by 10°. `?tilt=25` tilts it by 25°, from -90 to 90. It sees 90° from left to
right.

## The fisheye

`?lens=fisheye` gives the camera on the vehicle a lens that sees 120° from left to right, as the small
cameras on racing drones do. An ordinary lens keeps straight lines straight, but stretches things more
the farther out they are. A fisheye bends the lines instead.

![The same moment through the fisheye](images/camera-fisheye.png)

An ordinary lens of focal length $`f`$ puts a thing at the angle $`\theta`$ from the middle at the
radius $`f\tan\theta`$, an ideal (equidistant) fisheye at $`f\,\theta`$. One formula has both ends, at
$`k = 1`$ and $`k \to 0`$:

```math
r = \frac{\tan(k\,\theta)}{k}\,f
\qquad\text{(CAM-3)}
```

So a change to another camera straightens the picture little by little, as it moves the view.

A lens also darkens the picture toward its edge. Light that comes in at an angle meets a narrower
opening, by $`\cos\theta`$, and spreads over the area that the lens gives it:

```math
E = \cos\theta\;\frac{f^2 \sin\theta}{r}\;\frac{\mathrm{d}\theta}{\mathrm{d}r}
\qquad\text{(CAM-4)}
```

For $`k = 1`$ that is the known $`\cos^4\theta`$ law, for a fisheye $`\cos\theta\sin\theta/\theta`$. With
`?lens=fisheye` the viewer applies it. The other cameras have an ordinary lens and no darkening.

The viewer draws the scene straight first, large enough to hold the corners, and then looks up each
point of the bent picture in it. The straight picture has 1.5 times as many points each way, because
the bending enlarges its middle. Without a bend the viewer draws in one step, as before.

## What is left out

- **A blend can pass through things.** Between two cameras the view goes the straight way, through the
  vehicle or a cone if one is there. The cameras themselves stay above the ground.
- **The mounted camera is fixed to the body.** It has no vibration and no stabilization.
- **The fisheye's middle is a little soft**, since it is an enlarged part of the straight picture. In a
  window much higher than wide the fisheye sees less than 120°.
- **Darkening by the lens barrel is left out.** Real lenses often darken more than (CAM-4) at the edge.
- **A rolling shutter goes by the rows of the straight picture**, not of the bent one.
- **A glTF model can hide the view**, if it reaches further forward than the body in the file.

## What CI checks

| Property | Check |
|---|---|
| The spring is the solution of (CAM-1), whatever the length of its steps | `viewer/tests/unit/cameras.test.ts`, against 200,000 small steps |
| No switch jumps, for all 30 pairs of cameras around a moving vehicle, also when switched back in the middle | the same file: with half the time between two pictures, a jump would double the greatest speed, and a jump in speed the greatest acceleration |
| Each camera is where the table says, and points where it should | the same file |
| The lens formulas agree with the ordinary lens, the fisheye and the area of a ring of the picture | the same file |
| The lens puts things where (CAM-3) says and darkens as (CAM-4) says | `viewer/tests/browser/lens.spec.ts`: small balls at 25 places, within 0.25 points; an even sky, within 2% |
| Nothing is seen of the change from drawing in one step to two | the same file: fewer than 0.2% of the color values differ by more than 1 of 255 |
| Cameras change nothing about a flight | `viewer/tests/browser/viewer.spec.ts` goes through all five in Chromium, dragging in each; the flight must end with the fingerprint of `mjk run` |
| A blend ends exactly at the new camera's view | the same file: the picture must be the one that `?camera=observer` draws |
