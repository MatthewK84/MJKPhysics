# Saved flights and film

The button **Film** in the bar of the [viewer](viewer.md), or the key F, opens a flight from its file lays a camera's path
through it, and films it ([#70](https://github.com/MatthewK84/MJKPhysics/issues/70)).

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

| Fixed to    | The camera                                                                      |
| ----------- | ------------------------------------------------------------------------------- |
| The ground  | goes from place to place over the ground, as a camera on a crane does           |
| The vehicle | keeps its places around the vehicle, as a second aircraft that flies along does |

Either way the view is worked out from the flight's time and nothing else. A path looks the same each time, at any speed and
from any slower or faster computer.

### The file

| Field               | Unit | Meaning                                                                                 |
| ------------------- | ---- | --------------------------------------------------------------------------------------- |
| `format_version`    | –    | 1                                                                                       |
| `anchor`            | –    | `ground` or `vehicle`                                                                   |
| `keys[].time_s`     | s    | the moment of the flight                                                                |
| `keys[].position_m` | m    | the camera's place: east, up and south of the start                                     |
| `keys[].vehicle_m`  | m    | the vehicle's place then, on the same axes                                              |
| `keys[].attitude`   | –    | the camera's attitude on those axes as a quaternion, scalar last; it looks along its −z |
| `keys[].fov_deg`    | °    | the angle it sees from bottom to top                                                    |
| `keys[].bend`       | –    | 0 for an ordinary lens, 1 for a [fisheye](cameras.md#the-fisheye)                       |

## Filming

**Export video** films all of the flight through the camera that is chosen, and downloads it as a WebM file. What is on the scene, such
as [overlays](overlays.md), is in the film; the instruments and plots beside it are not, and there is no sound.

A film does not record the screen. The page first flies what is left of the flight, and then draws one picture after the other, each of
the exact moment it will be shown at: picture $`n`$ of a film with $`f`$ pictures a second is of the time $`n / f`$. It waits for each to be
drawn and encoded before the next. So:

- **No picture is missing,** however slow the computer is. If the encoder left one out, the page would say so and give no file.
- **The film ends where the flight does,** or less than one picture before.
- **It can be drawn at `ultra`,** at 3840 × 2160 and 60 pictures a second, on a computer that could never show that live. It then takes
  longer than the flight.

The menu has the usual sizes, and the one that `?size=` in the address asks for. The browser's own encoder writes VP9, or VP8 where it has no
VP9, at 0.12 bits for each point of each picture: 7.5 Mbit/s at 1920 × 1080 and 30 pictures a second.

The file's tags have the scenario, the seed and the fingerprint that the flight ends with, so a film can be matched to its
[run log](cli.md#run-logs):

```bash
ffprobe -show_entries format_tags flight.webm
```

## What CI checks

| Property                                                                                                        | Check                                                                                                                                                 |
| --------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------- |
| A flight flown by hand ends as it did, from the part of its log that the page keeps                             | `viewer/tests/replay.test.ts`, with a seed of 64 bits and commands at odd ticks                                                                       |
| A log that `mjk run` wrote over the foothills ends as it did there                                              | the same file                                                                                                                                         |
| The page saves a flight, opens it, shows its last moments first, and ends with its fingerprint                  | `viewer/tests/browser/film.spec.ts`                                                                                                                   |
| A file that is no run log or no path is refused, and why                                                        | `viewer/tests/unit/replay.test.ts`                                                                                                                    |
| A path goes through its keys, does not jerk at them, and keeps the vehicle in the middle                        | the same file                                                                                                                                         |
| Keys can be laid, followed, saved, opened and removed                                                           | `viewer/tests/browser/film.spec.ts`                                                                                                                   |
| A film has a picture of every moment, is of the size and length asked for, and carries the flight's fingerprint | `viewer/tests/browser/export.spec.ts`, which films 0.8 s and plays the film in Chromium                                                               |
| A film does not hang on how fast it is made                                                                     | the same file films it twice, which must give the same file to the last byte; `viewer/tests/unit/export.test.ts` has pictures that take unevenly long |
| The file is built as WebM asks                                                                                  | `viewer/tests/unit/export.test.ts` reads it back element by element                                                                                   |

## Limitations

- **A log is flown by this version of the engine.** One from a version with another model ends otherwise and is refused, as
  `mjk replay` refuses it.
- **Terrain has to be built into the page.** A log has only the name of its terrain file.
- **A path goes through things.** The camera stays above the ground, but not out of trees and obstacles.
- **Filming needs WebCodecs,** which Chrome, Edge and Safari have, and Firefox on desktops. Without it the page says so.
- **The film stays in memory until it is done.** Ten minutes at 3840 × 2160 and 60 pictures a second would be over 4 GB: more than a page can hold.
- **The tab must stay in front.** Browsers don't let a hidden page draw, so the film waits until it is seen again.

## References

- S. Lhomme, D. Rice, M. Bunkus, _Extensible Binary Meta Language_, RFC 8794, 2020.
- S. Lhomme, M. Bunkus, D. Rice, _Matroska Media Container Format Specification_, RFC 9559, 2024.
