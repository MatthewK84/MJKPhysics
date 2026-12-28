# Saved flights and film

The button **Film** in the bar of the [viewer](viewer.md), or the key F, opens a flight from its file and lays a camera's path
through a flight ([#70](https://github.com/MatthewK84/MJKPhysics/issues/70)).

## Opening a flight

**Open flight…** takes a [run log](cli.md#run-logs): the file that **Save flight** gave you after you [flew by hand](pilot-input.md),
or one that `mjk run` wrote:

```bash
mjk run scenarios/figure-eight.toml --log flight.json
```

The page takes the scenario, the airframe, the seed and the pilot's commands from the log and flies them again. It does not play
the numbers in the log. Before the first picture it has flown all of it once and compared the
fingerprint at the end with the log's; if the two differ, it says so and shows nothing. So what you see is the flight that
was saved, to the last bit, and all of it is there at once: move the slider anywhere.

**Take control** at any moment goes on from there by hand, as in a flight that was not saved.

The log stays in the browser: nothing is sent anywhere. The page keeps the part that it flies for as long as the tab is open, so
another [quality](quality.md) or a reload shows the same flight, at the address `?flight=opened`.

## A camera's path

A path is a list of keys. Each is a view at a moment of the flight:

1. Go to a moment, and look at the vehicle with any [camera](cameras.md).
2. Press K, or **Add key**. The key has the camera's place, its direction and its lens. A key within 50 ms of another takes its place.
3. After two keys or more, choose the camera **6 Path**.

**Go** goes to a key's moment. To change a key, add it again there. **Save path** and **Open path…** keep a path as a file.

Between two keys at $`t_0`$ and $`t_1`$, everything goes along a cubic with the values $`a, b`$ and the rates $`\dot a, \dot b`$ at the keys:

```math
\begin{aligned}
x(u) ={}& (1 + 2u)(1 - u)^2\, a + u(1 - u)^2\,(t_1 - t_0)\,\dot a \\
&+ u^2(3 - 2u)\, b + u^2(u - 1)\,(t_1 - t_0)\,\dot b,
\qquad u = \frac{t - t_0}{t_1 - t_0}
\end{aligned}
\qquad\text{(FILM-1)}
```

The rate at a key is that of the parabola through it and its two neighbors, and zero at the first and the last key, so the
camera sets off and comes to rest smoothly and never jerks at a key.

What goes along the cubic is not the camera's direction but how far it is turned away from the vehicle. A
vehicle in the middle of the picture at two keys stays there all the way between them, whatever it does.

**Fixed to** says what the camera's places belong to:

| Fixed to | The camera |
|---|---|
| The ground | goes from place to place over the ground, as a camera on a crane does |
| The vehicle | keeps its places around the vehicle, as a second aircraft that flies along does |

Either way the view is worked out from the flight's time and nothing else. A path looks the same each time, at any speed and
from any slower or faster computer.

### The file

| Field | Unit | Meaning |
|---|---|---|
| `format_version` | – | 1 |
| `anchor` | – | `ground` or `vehicle` |
| `keys[].time_s` | s | the moment of the flight |
| `keys[].position_m` | m | the camera's place: east, up and south of the start |
| `keys[].vehicle_m` | m | the vehicle's place then, on the same axes |
| `keys[].attitude` | – | the camera's attitude on those axes as a quaternion, scalar last; it looks along its −z |
| `keys[].fov_deg` | ° | the angle it sees from bottom to top |
| `keys[].bend` | – | 0 for an ordinary lens, 1 for a [fisheye](cameras.md#the-fisheye) |

## What CI checks

| Property | Check |
|---|---|
| A flight flown by hand ends as it did, from the part of its log that the page keeps | `viewer/tests/replay.test.ts`, with a seed of 64 bits and commands at odd ticks |
| A log that `mjk run` wrote over the foothills ends as it did there | the same file |
| The page saves a flight, opens it, shows its last moments first, and ends with its fingerprint | `viewer/tests/browser/film.spec.ts` |
| A file that is no run log or no path is refused, and why | `viewer/tests/unit/replay.test.ts` |
| A path goes through its keys, does not jerk at them, and keeps the vehicle in the middle | the same file |
| Keys can be laid, followed, saved, opened and removed | `viewer/tests/browser/film.spec.ts` |

## Limitations

- **A log is flown by this version of the engine.** One from a version with another model ends otherwise and is refused, as
  `mjk replay` refuses it.
- **Terrain has to be built into the page.** A log has only the name of its terrain file.
- **A path goes through things.** The camera stays above the ground, but not out of trees and obstacles.
