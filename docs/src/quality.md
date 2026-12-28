# Drawing quality

The viewer has four levels of quality, so that a small laptop and a large graphics card can each draw as much as
they manage ([#71](https://github.com/MatthewK84/MJKPhysics/issues/71)). Choose one with **Quality** in the list that
**Picture** opens, or with `?quality=` in the address. Another level opens the page again and flies the same flight.
No level changes a flight: the fingerprint is the same in all of them.

| Level | Smooth edges | Shade between things | Glare | Motion blur | Focus | Points for each point of the page | Shadow maps | Shadows reach | Every height of the ground drawn up to |
|---|---|---|---|---|---|---|---|---|---|
| `low` | no | no | no | no | no | 1 | one of 1024 × 1024 | 12 m | 800 m |
| `medium` | from 4 samples | no | yes | no | no | 1 | two of 1024 × 1024 | 60 m | 1.3 km |
| `high`, the usual one | from the pictures before | 16 samples | yes | 12 samples | 32 samples | up to 2 | three of 2048 × 2048 | 300 m | 1.9 km |
| `ultra` | from the pictures before | 24 samples | yes | 24 samples | 64 samples | up to 2 | three of 4096 × 4096 | 300 m | 3.0 km |

[The picture](picture.md) says what the middle columns are, and [Hills](hills.md) the last one. *Points for each
point of the page* matters on screens with fine points, such as most laptops': at 2, the viewer draws four times as
many points as at 1. `viewer/src/quality/tiers.ts` has the levels. The pages about [plants](plants.md) and [clouds](clouds.md) say how
many of them each level draws.

## What a picture takes

`?timing=on` lists over the scene what each picture takes, averaged over a second:

| Row | What it is |
|---|---|
| Scene, Shadows, Outline and so on | the graphics card's time for each part of the picture |
| Graphics card | all of those together |
| Processor | the page's own work: moving the vehicle, the instruments, and telling the graphics card what to draw |

The graphics card and the processor work side by side. To draw 60 pictures a second, each has to finish within
16.7 ms.

The graphics card times itself, and three.js passes the times on. A browser that keeps them back shows *not known*.
With WebGL2, only one time can be taken at once, so the shadows are counted with the scene. Browsers round these
times to 0.1 ms, which the average evens out.

WebGPU takes as many pictures as it is given, so a page that draws faster than the graphics card does would show
the flight later and later. The viewer never has more than three pictures waiting: while the card catches up it
draws nothing, and the frame rate shown is the card's.

A flight that stands still is drawn until it looks its best, which takes 5 pictures, or 40 at the levels that smooth
edges from the pictures before. Then the graphics card rests until something changes: the moment, the camera, the size
of the page, the overlays or what has been loaded. With `?timing=on` it goes on, so that there is something to measure.

`?size=1920x1080` draws a picture of that size, whatever the screen, and fits it into the page.

## The benchmark

**[Run the benchmark](demo/benchmark.html)** on your own computer: it draws every level at 1920 × 1080 in three
views, a quadrotor, a fixed wing and a fisheye, which takes about two minutes. **Copy results** then puts a table
into the clipboard, with the names of the graphics card and the browser. Nothing is sent anywhere.

Add `?graphics=webgl2` to its address to measure WebGL2 instead of WebGPU.

- **Keep the page in front.** Browsers slow down a page that is hidden.
- **Frames/s** can't be higher than the screen's own rate. The columns with milliseconds show how much
  is left.
- **Plug a laptop in.** Many draw more slowly on the battery.

## What CI checks

| Property | Check |
|---|---|
| WebGPU draws the picture that WebGL2 does | `viewer/tests/browser/graphics.spec.ts` draws one scene with both in software, and compares the light of 640 squares of the two pictures: the worst is 3.4% off, 8% is allowed |
| The viewer flies with WebGPU | the same file, which also reads the times of the picture's parts |
| Another level shows the same flight | the same file, and `viewer/tests/unit/address.test.ts` |
| The benchmark measures | the same file runs its first step |
| Levels ask for more from one to the next, and times are added up correctly | `viewer/tests/unit/quality.test.ts` |
| No more than three pictures wait for the graphics card | `viewer/tests/unit/quality.test.ts` |
| A flight that stands still is drawn a few times, and again when something changes | the same file |

CI has no graphics card, so it can't say how fast any level is.
